"""
swarm_window.py - the Swarm screen: several drones from one GCS.

Opened from the header's Swarm tab. Layout:

    links bar   - one or more MAVLink links (UDP listen / TCP / Serial)
    left        - fleet: one card per drone, with a live heartbeat light, link
                  state (LIVE / STALE / LOST / CONFLICT) and its telemetry
    centre      - map with every drone in its own colour, plus fleet alarms
    right       - swarm control: group commands for the selected drones,
                  RTL ALL / LAND ALL, staggered altitudes, safety limits,
                  the swarm readiness check, live alarms
    bottom      - event log (link, vehicle STATUSTEXT, command results)

All MAVLink work is in GCS/swarm_engine.py, on worker threads owned by
SwarmThread; this module only displays snapshots and queues commands.
The window keeps running when hidden, so the fleet stays supervised.
"""

import concurrent.futures
import os
import html
import ipaddress
import json
import re
import queue
import sys
import time

from PyQt6.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt6.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QDoubleSpinBox, QFrame,
    QGridLayout, QHBoxLayout, QHeaderView, QInputDialog, QLabel, QLineEdit, QMainWindow,
    QMessageBox, QPlainTextEdit, QPushButton, QScrollArea, QSizePolicy,
    QSplitter, QStackedWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)
from PyQt6.QtWebEngineWidgets import QWebEngineView

import csv
from datetime import datetime

import backend_link  # noqa: F401  (puts GCS/ on sys.path)
from mavlink_bridge import LOG_DIR
from mcast_link import (MCAST_DEFAULT_GROUP, MCAST_DEFAULT_IFACE, MCAST_DEFAULT_PORT,
                        MCAST_DEFAULT_RADIOS, mcast_connection)

# UDP addresses the link bar starts with, and shows as "default".
#   listen:  this PC waits for the mesh / bridge / forward to send to it.
#            0.0.0.0 = on every network adapter of this PC.
#   send to: this PC sends to one mesh node or bridge, which answers back.
#            192.168.2.1 is the address of a DroneBridge ESP32's own Wi-Fi.
UDP_LISTEN_DEFAULT = ("0.0.0.0", 14550)
UDP_SEND_DEFAULT = ("192.168.2.1", 14550)
_HOSTNAME = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9.-]{0,251}[A-Za-z0-9])?$")


def short_link_name(conn):
    """'udpout:192.168.2.1:14550' -> 'to 192.168.2.1:14550',
    'udpin:0.0.0.0:14550' -> 'listen :14550' (every adapter)."""
    if conn.startswith("udpout:"):
        return "to " + conn[len("udpout:"):]
    if conn.startswith("mcast:"):
        return "multicast " + conn[len("mcast:"):].split("?")[0]
    if conn.startswith("udpin:"):
        addr = conn[len("udpin:"):]
        return "listen " + (addr[len("0.0.0.0"):] if addr.startswith("0.0.0.0:") else addr)
    return conn


def udp_connection(mode, host, port):
    """The link string for a UDP link: 'udpin:IP:PORT' to listen on this PC,
    'udpout:IP:PORT' to send to a mesh node or bridge. Raises ValueError
    with a reason the operator can act on."""
    host = (host or "").strip()
    if not host:
        raise ValueError("enter an IP address")
    try:
        p = int(str(port).strip())
    except ValueError:
        raise ValueError("the port must be a number") from None
    if not 1 <= p <= 65535:
        raise ValueError("the port must be between 1 and 65535")
    if mode == "listen":
        try:
            ipaddress.IPv4Address(host)
        except ValueError:
            raise ValueError(f"'{host}' is not an IPv4 address. Listen on 0.0.0.0 (every "
                             "network adapter) or on one of this PC's own addresses") from None
        return f"udpin:{host}:{p}"
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        if not _HOSTNAME.match(host):
            raise ValueError(f"'{host}' is not an IP address or host name") from None
        ip = None
    if ip is not None and (ip.is_unspecified or ip.version != 4):
        raise ValueError(f"cannot send to {host}: enter the IPv4 address of the mesh node or bridge")
    return f"udpout:{host}:{p}"
from drone_art import art_uri
from swarm_engine import (ACTION_LABELS, ACTIONS, FAMILY_NAMES, INTERFACE_NAMES,
                          BATT_CRT_CELL_V, BATT_LOW_CELL_V, CELL_CRITICAL_BELOW_V,
                          SwarmEngine, battery_failsafe_plan, cell_count, cell_volts,
                          not_in_swarm, fleet_alarms, haversine_m, prearm_warnings, stagger)
import swarm_formation as formation_geo
import swarm_spacing as spacing_geo
# HOVER_TEST: TEMPORARY test feature (take off, hover, RTL) - remove in the
# next build: delete swarm_hover_test.py and every line marked HOVER_TEST.
HOVER_TEST = True                                   # HOVER_TEST
if HOVER_TEST:                                      # HOVER_TEST
    from swarm_hover_test import HoverTest          # HOVER_TEST

# Low-battery alarm per cell (0.2 V lower is CRITICAL); the cell count is
# worked out from the highest voltage seen. Fixed defaults, not settings: the
# operator should not have to tune them.
LOW_CELL_V = 3.5
# A swarm flight log is saved automatically from the first arm until no
# drone has been armed for this long (then the next arm starts a new file).
FLIGHT_LOG_IDLE_S = 60.0

# One colour per drone, assigned in join order and kept for the session.
DRONE_COLORS = ["#4FA3D8", "#E8892B", "#4FBF72", "#C77DDB", "#E2463F",
                "#5ED1C6", "#F07FB0", "#B9C24A"]
STATE_STYLE = {"ok": ("LIVE", "#4FBF72"), "stale": ("STALE", "#E8892B"),
               "lost": ("LOST", "#E2463F"), "conflict": ("ID CONFLICT", "#E2463F")}
POLL_MS = 200
ALARM_HOLD_S = 3.0          # an alarm clears only after this long clear
# Side panels: a share of the window width, within these limits (logical
# px). The map takes everything else, and grows when the window does.
SIDE_SHARE, SIDE_MIN, SIDE_MAX = 0.2, 250, 330
LOG_HEIGHT = 130           # the event log's starting height (under the map); drag to resize
BTN_H, FIELD_H = 24, 22    # compact controls: more of the panel fits without scrolling


def _r(x, nd=1):
    return None if x is None else round(x, nd)


class SwarmThread(QThread):
    """Owns the engine. Emits a fleet snapshot 5x a second, engine events,
    and the result of every queued job; runs jobs on a small worker pool so
    a slow acknowledgement from one drone never stalls the others."""
    fleet = pyqtSignal(dict)
    event = pyqtSignal(dict)
    result = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.engine = SwarmEngine()
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=8)
        self._done = queue.Queue()
        self._seq = 0
        self.running = True
        self.lost_after = 5.0
        # Keep distance / traffic settings, set by the window each update
        # (the window's widgets are not touched from this thread).
        self.spacing_cfg = {"enabled": True, "min_h": 10.0, "min_v": 3.0, "spacing": 15.0,
                            "traffic": True}

    def submit(self, job, sysid, label, fn, *args):
        fut = self.pool.submit(fn, *args)

        def done(f, job=job, sysid=sysid, label=label):
            try:
                r = f.result()
                # Engine commands answer {"accepted", "result"}; anything
                # else (a readiness dict, a link ID) is a successful value.
                if not (isinstance(r, dict) and "accepted" in r):
                    r = {"accepted": True, "result": r}
            except Exception as e:
                r = {"accepted": False, "result": str(e)}
            r.update(job=job, sysid=sysid, label=label)
            self._done.put(r)
        fut.add_done_callback(done)

    def run(self):
        while self.running:
            try:
                self._spacing()
                self.fleet.emit(self.engine.snapshot(self.lost_after))
                for e in self.engine.events_since(self._seq):
                    self._seq = e["seq"]
                    self.event.emit(e)
                while True:
                    self.result.emit(self._done.get_nowait())
            except queue.Empty:
                pass
            self.msleep(POLL_MS)

    def _spacing(self):
        c = dict(self.spacing_cfg)
        try:
            self.engine.spacing_tick(c["enabled"], c["min_h"], c["min_v"], c["spacing"], self.lost_after)
        except Exception as e:           # never let it stop the fleet updates
            self.engine._event(None, "error", f"Keep distance: internal error {e!r}")
        try:
            self.engine.traffic_tick(c["traffic"], self.lost_after)
        except Exception as e:
            self.engine._event(None, "error", f"Traffic: internal error {e!r}")

    def stop(self):
        self.running = False
        self.wait(2000)
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.engine.shutdown()


class SafeSpin(QDoubleSpinBox):
    """A number box the mouse wheel cannot change by accident.

    Scrolling the control panel with the wheel used to change whatever
    limit happened to pass under the pointer (seen on a real screen:
    separation 10 -> 82 m, RTL height 30 -> 139 m). The wheel now changes a
    value only after the operator has clicked into that box; otherwise it
    scrolls the panel as expected."""

    def __init__(self):
        super().__init__()
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event):
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()              # let the panel scroll instead


class SafeCombo(QComboBox):
    """A drop-down the mouse wheel cannot change unless it has focus."""

    def __init__(self):
        super().__init__()
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event):
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()


class DroneCard(QFrame):
    """One drone in the fleet list."""
    clicked = pyqtSignal(int)

    FIELDS = [("Alt", "alt"), ("VS", "vs"), ("GS", "gs"), ("Home", "home"),
              ("Batt", "batt"), ("Volts", "volts"), ("GPS", "gps"), ("HDOP", "hdop"),
              ("EKF", "ekf"), ("Thr", "thr")]

    def __init__(self, g, sysid, color):
        super().__init__()
        self.g, self.sysid, self.color = g, sysid, color
        self.focused = False
        self.alarm = False
        self._hb = -1
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 6, 8, 6)
        lay.setSpacing(3)

        top = QHBoxLayout()
        top.setSpacing(6)
        self.check = QCheckBox()
        self.check.setChecked(True)
        self.check.setToolTip("Include in group commands")
        top.addWidget(self.check)
        sw = QLabel()
        sw.setFixedSize(12, 12)
        sw.setStyleSheet(f"background:{color}; border-radius:6px; border:none;")
        top.addWidget(sw)
        self.title = QLabel(f"Drone {sysid}")
        self.title.setStyleSheet(f"color:{g.TEXT}; font-size:14px; font-weight:bold; border:none;")
        top.addWidget(self.title)
        self.kind = QLabel("")
        self.kind.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px; border:none;")
        top.addWidget(self.kind)
        top.addStretch()
        self.state = QLabel("")
        top.addWidget(self.state)
        lay.addLayout(top)

        hb = QHBoxLayout()
        hb.setSpacing(6)
        self.beat = QLabel("♥")
        self.beat.setFixedWidth(14)
        hb.addWidget(self.beat)
        self.hbtext = QLabel("")
        self.hbtext.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px; border:none;")
        hb.addWidget(self.hbtext, stretch=1)
        lay.addLayout(hb)

        mode = QHBoxLayout()
        self.mode = QLabel("--")
        self.mode.setStyleSheet(f"color:{g.HIT_GOLD}; font-size:13px; font-weight:bold; border:none;")
        mode.addWidget(self.mode)
        mode.addStretch()
        self.armed = QLabel("")
        mode.addWidget(self.armed)
        lay.addLayout(mode)

        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(1)
        self.vals = {}
        for i, (cap, key) in enumerate(self.FIELDS):
            c = QLabel(cap)
            c.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:10px; border:none;")
            val = QLabel("--")
            val.setStyleSheet(f"color:{g.TEXT}; font-size:11.5px; font-family:monospace; border:none;")
            grid.addWidget(c, i // 2, (i % 2) * 2)
            grid.addWidget(val, i // 2, (i % 2) * 2 + 1)
            self.vals[key] = val
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        lay.addLayout(grid)
        self._restyle()

    def mousePressEvent(self, e):
        self.clicked.emit(self.sysid)
        super().mousePressEvent(e)

    def _restyle(self):
        g = self.g
        edge = "#E2463F" if self.alarm else (g.HIT_GOLD if self.focused else g.PANEL_EDGE)
        self.setStyleSheet(f"DroneCard {{ background:{g.PANEL}; border:1px solid {edge};"
                           f" border-left:4px solid {self.color}; border-radius:6px; }}")

    def set_focus(self, on):
        if on != self.focused:
            self.focused = on
            self._restyle()

    def set_alarm(self, on):
        if on != self.alarm:
            self.alarm = on
            self._restyle()

    def update_from(self, v, low_cell_v=LOW_CELL_V):
        g = self.g
        if v["interface"] is None:
            # Shown for awareness only: the Swarm is for copters.
            self.kind.setText(f"{FAMILY_NAMES.get(v['family'], v['family'])} - not in the Swarm")
            self.kind.setStyleSheet("color:#E8892B; font-size:11px; border:none;")
            self.kind.setToolTip(not_in_swarm(v["family"]) + ". It is shown on the map and in the "
                                 "separation alarm, but gets no swarm commands. Fly it from the main screen.")
            self.check.setChecked(False)
            self.check.setEnabled(False)
        else:
            self.kind.setText(INTERFACE_NAMES[v["interface"]])
        text, col = STATE_STYLE[v["link_state"]]
        self.state.setText(text)
        self.state.setStyleSheet(f"color:{col}; border:1px solid {col}; border-radius:3px;"
                                 f" padding:0 5px; font-size:10px; font-weight:bold;")
        # The heart lights gold on every new heartbeat and fades to grey; a
        # drone whose link is down shows a red heart.
        fresh = v["hb_count"] != self._hb
        self._hb = v["hb_count"]
        heart = ("#E2463F" if v["link_state"] in ("lost", "conflict")
                 else g.HIT_GOLD if fresh else "#6E6762")
        self.beat.setStyleSheet(f"color:{heart}; font-size:13px; border:none;")
        radio = v.get("radio_age")
        if v["link_state"] in ("lost", "stale") and radio is not None and radio < 3:
            # The drone's own radio still answers: the flight controller is
            # what went quiet (wiring, baud, power, reboot), not the radio link.
            self.hbtext.setText(f"FC silent {v['hb_age']:.0f} s · its radio heard {radio:.1f} s ago")
            self.hbtext.setStyleSheet("color:#E8892B; font-size:11px; border:none;")
            self.hbtext.setToolTip("No heartbeat from the flight controller, but the drone's radio "
                                   "(ESP32 / telemetry radio) is still heard. Check the FC-radio "
                                   "wiring, the baud rate on both sides, and power to the FC.")
        else:
            self.hbtext.setText(f"heartbeat {v['hb_age']:.1f} s ago · {short_link_name(v['link_name'])}")
            self.hbtext.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px; border:none;")
            self.hbtext.setToolTip("")
        self.mode.setText(v["mode"] or "--")
        if v["armed"]:
            self.armed.setText("ARMED")
            self.armed.setStyleSheet("color:#FF6B6B; font-weight:bold; font-size:11px; border:none;")
        else:
            self.armed.setText("disarmed")
            self.armed.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px; border:none;")

        def f(x, fmt, unit=""):
            return "--" if x is None else (fmt.format(x) + unit)
        home = None
        if v.get("home") and v.get("lat") is not None:
            home = haversine_m(v["lat"], v["lon"], v["home"][0], v["home"][1])
        fix = {0: "none", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK fl", 6: "RTK"}
        vals = {
            "alt": f(v.get("alt_rel"), "{:.1f}", " m"), "vs": f(v.get("climb"), "{:+.1f}", " m/s"),
            "gs": f(v.get("gs"), "{:.1f}", " m/s"), "home": f(home, "{:.0f}", " m"),
            "batt": f(v.get("batt_pct"), "{}", " %") if v.get("batt_present") else "--",
            "volts": f(v.get("batt_v"), "{:.1f}", " V") if v.get("batt_present") else "--",
            "gps": ("--" if v.get("gps_fix") is None else
                    f"{fix.get(v['gps_fix'], '?')} {v.get('sats') or 0}"),
            "hdop": f(v.get("hdop"), "{:.1f}"),
            "ekf": "--" if v.get("ekf_ok") is None else ("ok" if v["ekf_ok"] else "BAD"),
            "thr": f(v.get("throttle"), "{}", " %"),
        }
        # The pack voltage turns orange when low and red when critical (per
        # cell, averaged): the % is only an estimate from current drawn.
        cell, n = cell_volts(v)
        vcol = g.TEXT
        if cell is not None:
            if cell < low_cell_v:
                vcol = "#E2463F" if cell < low_cell_v - CELL_CRITICAL_BELOW_V else "#E8892B"
            self.vals["volts"].setToolTip(f"{cell:.2f} V per cell ({n}S)")
        for k, t in vals.items():
            self.vals[k].setText(t)
        self.vals["volts"].setStyleSheet(
            f"color:{vcol}; font-size:11.5px; font-family:monospace; border:none;")
        bad = vals["ekf"] == "BAD"
        self.vals["ekf"].setStyleSheet(
            f"color:{'#E2463F' if bad else g.TEXT}; font-size:11.5px; font-family:monospace; border:none;")


SWARM_JS = """
(function () {
  if (window.swarm) return;
  try { map.removeLayer(marker); } catch (e) {}
  try { map.removeLayer(pathLine); } catch (e) {}
  try { map.off('contextmenu'); } catch (e) {}
  var V = {}, fitted = false;
  // The team's quadcopter drawing, nose up and turned to the heading, with
  // its body in the drone's own colour (drone_art.py; one copy per colour,
  // sent by the window as swarm.art) and its propellers always spinning.
  // Drawn at about the VTOL's size on the map (same area). A VTOL shown for
  // awareness gets assets/vtol.svg. A ring marks only the focus or an alarm.
  var ART = {};
  function glyphSrc(glyph) {
    var base = (typeof droneGlyphSrc === 'function') ? droneGlyphSrc() : '';
    return base.slice(0, base.lastIndexOf('/') + 1) + (glyph || 'copter') + '.svg';
  }
  function droneSrc(color, glyph) {
    return (glyph === 'copter' && ART[color]) || glyphSrc(glyph);
  }
  function icon(color, label, hdg, focus, alarm, glyph) {
    var ring = alarm ? '#E2463F' : (focus ? '#D4B02E' : '');
    // The heading arrow sits just ahead of the nose and turns with the drone.
    var big = glyph === 'vtol' ? 44 : 34;      // the VTOL's box; the copter at the same area
    var B = big + 12, off = 6;
    return L.divIcon({className: '', iconSize: [B, B + 12], iconAnchor: [B / 2, B / 2], html:
      '<div class="sw-ring" style="position:absolute;left:2px;top:2px;width:' + (B - 4) + 'px;height:' + (B - 4) + 'px;' +
      'border-radius:' + (B / 2) + 'px;box-sizing:border-box;' + (ring ? 'border:3px solid ' + ring + ';' : '') + '"></div>' +
      '<div class="sw-rot" style="position:absolute;left:0;top:0;width:' + B + 'px;height:' + B + 'px;transform:rotate(' + hdg + 'deg);">' +
      '<img src="' + droneSrc(color, glyph) + '" width="' + big + '" height="' + big + '" style="position:absolute;' +
      'left:' + off + 'px;top:' + off + 'px;width:' + big + 'px;height:' + big + 'px;' +
      'filter:drop-shadow(0 0 1.5px rgba(0,0,0,0.85));"/>' +
      '<svg class="sw-arrow" viewBox="0 0 ' + B + ' ' + B + '" width="' + B + '" height="' + B + '" style="position:absolute;left:0;top:0;">' +
      '<path d="M' + (B / 2) + ' 0 L' + (B / 2 + 6) + ' 8 L' + (B / 2 - 6) + ' 8 Z" fill="' + color + '" stroke="#12100F" ' +
      'stroke-width="1.2" stroke-linejoin="round"/></svg></div>' +
      '<div style="position:absolute;left:0;top:' + (B - 2) + 'px;width:' + B + 'px;text-align:center;font:bold 11px sans-serif;' +
      'color:#12100F;text-shadow:0 0 3px #fff,0 0 3px #fff;">' + label + '</div>'});
  }
  window.swarm = {
    art: function (color, uri) { ART[color] = uri; },
    update: function (list) {
      var seen = {};
      list.forEach(function (d) {
        seen[d.id] = true;
        var o = V[d.id];
        var key = d.color + d.focus + d.alarm + d.glyph + (ART[d.color] ? '/art' : '');
        if (!o) {
          o = V[d.id] = {m: L.marker([d.lat, d.lon], {icon: icon(d.color, d.label, d.hdg, d.focus, d.alarm, d.glyph),
                         zIndexOffset: 1000}).addTo(map),
                         t: L.polyline([], {color: d.color, weight: 2, opacity: 0.8}).addTo(map), pts: [], key: key};
        } else if (o.key !== key) {
          o.m.setIcon(icon(d.color, d.label, d.hdg, d.focus, d.alarm, d.glyph)); o.key = key;
        }
        o.m.setLatLng([d.lat, d.lon]);
        var el = o.m.getElement(); var r = el && el.querySelector('.sw-rot');
        if (r) r.style.transform = 'rotate(' + d.hdg + 'deg)';
        var last = o.pts[o.pts.length - 1];
        if (!last || Math.abs(last[0] - d.lat) > 1e-6 || Math.abs(last[1] - d.lon) > 1e-6) {
          o.pts.push([d.lat, d.lon]); if (o.pts.length > 1500) o.pts.shift(); o.t.setLatLngs(o.pts);
        }
      });
      Object.keys(V).forEach(function (id) {
        if (!seen[id]) { map.removeLayer(V[id].m); map.removeLayer(V[id].t); delete V[id]; }
      });
      if (!fitted && list.length) { window.swarm.fit(); fitted = true; }
    },
    fit: function () {
      var pts = []; Object.keys(V).forEach(function (id) { pts.push(V[id].m.getLatLng()); });
      if (pts.length === 1) map.setView(pts[0], 18);
      else if (pts.length > 1) map.fitBounds(L.latLngBounds(pts).pad(0.6), {maxZoom: 18});
    },
    focus: function (lat, lon) { map.panTo([lat, lon]); }
  };
  // Map buttons: one slim column in the top-right corner, all the same
  // size and style (zoom, fit all drones, map/satellite, download), instead
  // of the Data map's mixed row along the bottom.
  var css = document.createElement('style');
  css.textContent =
    '.leaflet-top.leaflet-right .leaflet-control{margin:8px 8px 0 0 !important;float:right;clear:both;}' +
    '.leaflet-top.leaflet-right .leaflet-bar{border:1px solid #D4B02E !important;border-radius:6px !important;' +
      'overflow:hidden;box-shadow:0 1px 4px rgba(0,0,0,.35);background:rgba(30,27,26,.92);}' +
    '.leaflet-top.leaflet-right .leaflet-bar a{width:30px !important;height:30px !important;line-height:30px !important;' +
      'display:flex !important;align-items:center;justify-content:center;background:rgba(30,27,26,.92) !important;' +
      'color:#D4B02E !important;border:none !important;border-bottom:1px solid #3A302E !important;border-radius:0 !important;' +
      'font:600 18px/30px sans-serif;text-decoration:none;}' +
    '.leaflet-top.leaflet-right .leaflet-bar a:last-child{border-bottom:none !important;}' +
    '.leaflet-top.leaflet-right .leaflet-bar a:hover{background:#2C2624 !important;}' +
    '.leaflet-top.leaflet-right .leaflet-bar a.leaflet-disabled{color:#6E6762 !important;}' +
    '.leaflet-top.leaflet-right .leaflet-bar svg{width:16px;height:16px;}';
  document.head.appendChild(css);
  var FitControl = L.Control.extend({
    options: { position: 'topright' },
    onAdd: function () {
      var wrap = L.DomUtil.create('div', 'leaflet-bar leaflet-control sw-fit-ctl');
      var a = L.DomUtil.create('a', 'sw-fit', wrap);
      a.href = '#'; a.title = 'Fit all drones';
      a.innerHTML = '<svg viewBox="0 0 24 24" fill="none" stroke="#D4B02E" ' +
        'stroke-width="2" stroke-linecap="round" stroke-linejoin="round">' +
        '<path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/><circle cx="12" cy="12" r="2.5"/></svg>';
      L.DomEvent.on(a, 'click', function (e) { L.DomEvent.stop(e); window.swarm.fit(); });
      L.DomEvent.disableClickPropagation(wrap);
      return wrap;
    }
  });
  map.addControl(new FitControl());
  var tr = document.querySelector('.leaflet-top.leaflet-right');
  var br = document.querySelector('.leaflet-bottom.leaflet-right');
  if (tr && br) {
    var zoom = br.querySelector('.leaflet-control-zoom');
    var fitw = tr.querySelector('.sw-fit-ctl');
    var rest = Array.prototype.slice.call(br.children).filter(function (n) { return n !== zoom; });
    [zoom, fitw].concat(rest).forEach(function (n) { if (n) tr.appendChild(n); });
  }
})();
"""


class SwarmWindow(QMainWindow):
    def __init__(self, main_app):
        super().__init__()
        self.main_app = main_app
        self.g = g = sys.modules[type(main_app).__module__]
        self.setWindowTitle("HIT - Swarm")
        self.setWindowIcon(g.app_icon())
        self.setWindowFlags(g.SUBWINDOW_FLAGS)
        self.setAttribute(Qt.WidgetAttribute.WA_QuitOnClose, False)
        g.fit_to_screen(self, 1560, 940, ref=main_app)
        self.setStyleSheet(g.dark_window_css() + self._scrollbar_css())
        self._force_close = False
        self.cards = {}
        self.colors = {}
        self.snap = {"vehicles": [], "links": []}
        self.focus_id = None
        self.map_ready = False
        self._alarm_keys = {}
        self._alarm_seen = {}
        self.readiness = {}
        # Automatic flight log: every event-log line of the session is kept
        # here, and written to disk from the first arm (see _flight_log_tick).
        self._log_history = []
        self._flog = None              # (events file, telemetry file, csv writer, path)
        self._flog_armed_t = 0.0
        self._flog_row_t = 0.0
        self._art_sent = set()         # colours whose drone drawing the map holds
        self._link_chips = {}

        self._recheck = QTimer(self)
        self._recheck.setSingleShot(True)
        self._recheck.timeout.connect(self.check_readiness)
        self.thread = SwarmThread()
        self.thread.fleet.connect(self._on_fleet)
        self.thread.event.connect(self._on_event)
        self.thread.result.connect(self._on_result)
        self._build()
        self.thread.start()

    # ================================================================ build
    def _btn(self, text, handler, kind="neutral", tip=""):
        g = self.g
        b = QPushButton(text)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        b.setFixedHeight(BTN_H)
        if kind == "danger":
            css = (f"QPushButton {{ background:{g.HIT_RED}; color:white; border:none; border-radius:4px;"
                   f" font-weight:bold; font-size:11.5px; padding:0 6px; }}"
                   f"QPushButton:hover {{ background:{g.HIT_RED_HOVER}; }}")
        elif kind == "warn":
            css = (f"QPushButton {{ background:transparent; color:{g.INTERFACE_WARN};"
                   f" border:1px solid {g.INTERFACE_WARN}; border-radius:4px; font-weight:bold;"
                   f" font-size:11.5px; padding:0 6px; }}"
                   f"QPushButton:hover {{ background:rgba(232,137,43,40); }}")
        else:
            css = self.main_app._neutral_button_style() + \
                " QPushButton { padding: 0 6px; font-size: 11.5px; } QPushButton:disabled { color:#5E5853; }"
        b.setStyleSheet(css)
        if tip:
            b.setToolTip(tip)
        b.clicked.connect(handler)
        return b

    def _section(self, title):
        g = self.g
        box = QFrame()
        box.setStyleSheet(f"QFrame {{ background:{g.PANEL}; border:1px solid {g.PANEL_EDGE};"
                          f" border-radius:6px; }} QLabel {{ border:none; }}")
        lay = QVBoxLayout(box)
        lay.setContentsMargins(8, 5, 8, 7)
        lay.setSpacing(4)
        h = QLabel(title)
        h.setStyleSheet(f"color:{g.HIT_RED}; font-size:10px; font-weight:bold; letter-spacing:1px;")
        lay.addWidget(h)
        return box, lay

    def _asset(self, name):
        return os.path.join(os.path.dirname(os.path.abspath(self.g.__file__)),
                            "assets", name).replace("\\", "/")

    def _spin_css(self):
        # The window's "* { background }" rule flattens the platform's spin
        # arrows (on Windows they were drawn over the number), so the two
        # buttons are drawn here: stacked at the right, with the app's own
        # arrow icons. The style sheet already keeps the text clear of the
        # buttons; extra right padding reserved that space twice and clipped
        # the numbers on Windows ("10 r" for "10 m").
        g = self.g
        return (f"QDoubleSpinBox {{ background:{g.BG}; color:{g.TEXT}; border:1px solid {g.PANEL_EDGE};"
                f" border-radius:4px; padding:0 2px 0 5px; font-size:11.5px; }}"
                f"QDoubleSpinBox QLineEdit {{ background:transparent; border:none; }}"
                f"QDoubleSpinBox:focus {{ border:1px solid {g.HIT_GOLD}; }}"
                f"QDoubleSpinBox::up-button {{ subcontrol-origin:border; subcontrol-position:top right;"
                f" width:16px; border-left:1px solid {g.PANEL_EDGE}; background:{g.BG};"
                f" border-top-right-radius:4px; }}"
                f"QDoubleSpinBox::down-button {{ subcontrol-origin:border; subcontrol-position:bottom right;"
                f" width:16px; border-left:1px solid {g.PANEL_EDGE}; border-top:1px solid {g.PANEL_EDGE};"
                f" background:{g.BG}; border-bottom-right-radius:4px; }}"
                f"QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover"
                f" {{ background:{g.PANEL_EDGE}; }}"
                f"QDoubleSpinBox::up-arrow {{ image:url({self._asset('arrow_up.svg')}); width:7px; height:4px; }}"
                f"QDoubleSpinBox::down-arrow {{ image:url({self._asset('arrow_down.svg')}); width:7px; height:4px; }}")

    def _scrollbar_css(self):
        g = self.g
        return (f"QScrollBar:vertical {{ background:transparent; width:8px; margin:0; }}"
                f"QScrollBar:horizontal {{ background:transparent; height:8px; margin:0; }}"
                f"QScrollBar::handle:vertical {{ background:{g.PANEL_EDGE}; border-radius:4px; min-height:24px; }}"
                f"QScrollBar::handle:horizontal {{ background:{g.PANEL_EDGE}; border-radius:4px; min-width:24px; }}"
                f"QScrollBar::handle:hover {{ background:{g.TEXT_MUTED}; }}"
                f"QScrollBar::add-line, QScrollBar::sub-line {{ width:0; height:0; border:none; }}"
                f"QScrollBar::add-page, QScrollBar::sub-page {{ background:none; }}")

    def _spin(self, value, lo, hi, step, suffix, decimals=0):
        g = self.g
        s = SafeSpin()
        s.setRange(lo, hi)
        s.setDecimals(decimals)
        s.setSingleStep(step)
        s.setValue(value)
        s.setSuffix(suffix)
        s.setFixedHeight(FIELD_H)
        s.setStyleSheet(self._spin_css())
        return s

    @staticmethod
    def _fit_width(s, want):
        """At least `want` px, and never too narrow for the widest value
        (fonts differ between Windows and Linux, and with display scaling)."""
        s.ensurePolished()
        widest = max((s.textFromValue(v) + s.suffix() for v in (s.minimum(), s.maximum())),
                     key=len)
        need = s.fontMetrics().horizontalAdvance(widest) + 5 + 2 + 16 + 10
        s.setFixedWidth(max(want, need))

    def _row(self, lay, text, widget):
        g = self.g
        r = QHBoxLayout()
        lab = QLabel(text)
        lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        lab.setWordWrap(True)           # wraps in a narrow panel instead of widening it
        r.addWidget(lab, stretch=1)
        self._fit_width(widget, 78)      # one width for every row's box
        r.addWidget(widget)
        lay.addLayout(r)

    def _pair(self, lay, text1, w1, text2, w2, tip=""):
        """Two short fields on one line: '<text1> [w1]  <text2> [w2]'."""
        g = self.g
        r = QHBoxLayout()
        r.setSpacing(4)
        for text, w, width in ((text1, w1, 64), (text2, w2, 56)):
            lab = QLabel(text)
            lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
            if tip:
                lab.setToolTip(tip)
                w.setToolTip(tip)
            self._fit_width(w, width)
            r.addWidget(lab, stretch=1)
            r.addWidget(w)
        lay.addLayout(r)

    def _splitter_css(self):
        g = self.g
        return (f"QSplitter::handle {{ background:transparent; }}"
                f" QSplitter::handle:hover {{ background:{g.PANEL_EDGE}; }}")

    def _fit_panels(self):
        """Side panels take a share of the width (within limits), the log
        a few lines; the map gets the rest. Run once, at first show, so a
        panel the operator has dragged keeps its size afterwards."""
        w = max(self.hsplit.width(), self.width() - 20)
        side = max(SIDE_MIN, min(SIDE_MAX, int(w * SIDE_SHARE)))
        self.hsplit.setSizes([side, max(320, w - 2 * side), side])
        h = max(self.vsplit.height(), 300)
        self.vsplit.setSizes([h - LOG_HEIGHT, LOG_HEIGHT])

    def _build(self):
        g = self.g
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(10, 8, 10, 8)
        root.setSpacing(8)
        root.addWidget(self._build_links_bar())

        # Fleet | map | controls in a splitter: the map takes all the spare
        # width, and the operator can drag a handle to resize a side panel
        # or collapse it to give the map the whole window. The event log
        # sits UNDER THE MAP only, so the fleet cards and the controls run
        # the full height of the window (more cards and more controls in
        # view without scrolling).
        self.hsplit = QSplitter(Qt.Orientation.Horizontal)
        self.hsplit.setHandleWidth(6)
        self.hsplit.setChildrenCollapsible(True)
        self.hsplit.setStyleSheet(self._splitter_css())
        self.hsplit.addWidget(self._build_fleet_panel())
        centre = QVBoxLayout()
        centre.setContentsMargins(0, 0, 0, 0)
        centre.setSpacing(6)
        self.alarm_banner = QLabel("")
        self.alarm_banner.setWordWrap(True)
        self.alarm_banner.setStyleSheet(
            "background:rgba(120,20,20,230); color:#FFDADA; border:1px solid #E2463F;"
            " border-radius:6px; padding:6px 12px; font-weight:bold; font-size:12.5px;")
        self.alarm_banner.hide()
        centre.addWidget(self.alarm_banner)
        self.map_view = QWebEngineView()
        self.map_view.setHtml(g.build_map_html())
        self.map_view.loadFinished.connect(self._on_map_loaded)
        self.map_view.setMinimumSize(320, 200)
        centre.addWidget(self.map_view, stretch=1)
        cw = QWidget()
        cw.setLayout(centre)

        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(2000)
        self.log.setMinimumHeight(40)
        self.log.setStyleSheet(f"QPlainTextEdit {{ background:{g.PANEL}; color:{g.TEXT};"
                               f" border:1px solid {g.PANEL_EDGE}; border-radius:6px;"
                               f" font-family:monospace; font-size:11.5px; }}")
        # Map over the event log, in the middle column only; drag the handle
        # between them to see more of either.
        self.vsplit = QSplitter(Qt.Orientation.Vertical)
        self.vsplit.setHandleWidth(6)
        self.vsplit.setStyleSheet(self._splitter_css())
        self.vsplit.addWidget(cw)
        self.vsplit.addWidget(self.log)
        self.vsplit.setCollapsible(0, False)
        self.vsplit.setStretchFactor(0, 1)
        self.vsplit.setStretchFactor(1, 0)

        self.hsplit.addWidget(self.vsplit)
        self.hsplit.addWidget(self._build_control_panel())
        self.hsplit.setCollapsible(1, False)        # never collapse the map
        for i, k in enumerate((0, 1, 0)):
            self.hsplit.setStretchFactor(i, k)
        root.addWidget(self.hsplit, stretch=1)
        self._sized = False
        self._log("Swarm ready. Add a link; each drone appears when its flight "
                  "controller's heartbeat arrives.", "info")

    def _build_links_bar(self):
        g = self.g
        bar = QFrame()
        bar.setStyleSheet(f"QFrame {{ background:{g.PANEL}; border:1px solid {g.PANEL_EDGE};"
                          f" border-radius:6px; }} QLabel {{ border:none; }}")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(10, 6, 10, 6)
        lay.setSpacing(8)
        t = QLabel("LINKS")
        t.setStyleSheet(f"color:{g.HIT_RED}; font-size:10px; font-weight:bold; letter-spacing:1px;")
        lay.addWidget(t)
        self.link_type = SafeCombo()
        self.link_type.addItems(["UDP listen (Wi-Fi / mesh / forward)",
                                 "UDP send to IP (mesh / bridge)",
                                 "DDL radios (multicast or to this PC)",
                                 "TCP client", "Serial (COM + Baud)"])
        self.link_type.setItemData(0, "This PC waits on the port; the mesh, bridge or Mission "
                                      "Planner forward sends to this PC's IP", Qt.ItemDataRole.ToolTipRole)
        self.link_type.setItemData(1, "This PC sends to the mesh node's or bridge's IP and port, "
                                      "and the node answers back", Qt.ItemDataRole.ToolTipRole)
        self.link_type.setItemData(2, "Each air radio sends its drone's MAVLink to this PC's IP or to a "
                                      "multicast group, port 1024; this link takes both, keeps each "
                                      "radio's data apart and answers each radio by its own IP",
                                   Qt.ItemDataRole.ToolTipRole)
        self.link_type.setStyleSheet(self.main_app._combo_style())
        self.link_type.setFixedWidth(230)
        lay.addWidget(self.link_type)
        self.link_fields = QStackedWidget()
        e = self.main_app._edit_style()

        def page(*pairs, default=None, tip="", default_text=None):
            w = QWidget()
            # Transparent, or the window's dark background paints an empty
            # box behind the shorter pages.
            w.setObjectName("linkpage")
            w.setStyleSheet("QWidget#linkpage { background:transparent; }")
            h = QHBoxLayout(w)
            h.setContentsMargins(0, 0, 0, 0)
            h.setSpacing(6)
            edits = []
            for label, value, width in pairs:
                lab = QLabel(label)
                lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
                ed = QLineEdit(value)
                ed.setFixedWidth(width)
                ed.setStyleSheet(e)
                ed.setPlaceholderText(value)
                if tip:
                    ed.setToolTip(tip)
                h.addWidget(lab)
                h.addWidget(ed)
                edits.append(ed)
            if default is not None:
                # The default, always in view, and one click to put it back.
                d = QPushButton(default_text or f"default {default[0]} : {default[1]}")
                d.setFlat(True)
                d.setCursor(Qt.CursorShape.PointingHandCursor)
                d.setToolTip("Click to put the default back: "
                             + "  ·  ".join(f"{p[0]} {v}" for p, v in zip(pairs, default)))
                d.setStyleSheet(f"QPushButton {{ color:{g.TEXT_MUTED}; font-size:11px; border:none;"
                                f" background:transparent; padding:0 2px; }}"
                                f"QPushButton:hover {{ color:{g.TEXT}; text-decoration:underline; }}")

                def restore(_=False, eds=tuple(edits), vals=default):
                    for ed, val in zip(eds, vals):
                        ed.setText(str(val))
                d.clicked.connect(restore)
                h.addWidget(d)
                w.default_btn = d
            h.addStretch()
            return w, edits
        p0, (self.udp_listen_ip, self.udp_port) = page(
            ("Listen IP", UDP_LISTEN_DEFAULT[0], 110), ("Port", str(UDP_LISTEN_DEFAULT[1]), 60),
            default=UDP_LISTEN_DEFAULT,
            tip="0.0.0.0 listens on every network adapter. To listen on one adapter only "
                "(e.g. the mesh's), enter this PC's own IP on that network.")
        p1, (self.udp_dest_ip, self.udp_dest_port) = page(
            ("IP", UDP_SEND_DEFAULT[0], 120), ("Port", str(UDP_SEND_DEFAULT[1]), 60),
            default=UDP_SEND_DEFAULT,
            tip="The IP address and UDP port of the mesh node or bridge this PC talks to. "
                "Every drone it relays appears by its own system ID.")
        mc_default = (f"{MCAST_DEFAULT_GROUP}:{MCAST_DEFAULT_PORT}", MCAST_DEFAULT_IFACE,
                      ", ".join(MCAST_DEFAULT_RADIOS))
        p2, (self.mc_group, self.mc_iface, self.mc_radios) = page(
            ("Group", mc_default[0], 110), ("PC IP", mc_default[1], 95),
            ("Air radios", mc_default[2], 150),
            default=mc_default, default_text="default",
            tip="Group: the multicast address:port the air radios send to.  PC IP: this "
                "PC's address on the radio network (0.0.0.0 = the default adapter).  Air "
                "radios: the AIR radios' own IPs, comma separated (not the ground radio); "
                "empty = every radio that sends (the log names each one). Radios that send "
                "straight to this PC's IP on the port are received too. Radios that wait to be "
                "contacted first (Mission Planner UDPCI) must be listed: the GCS sends to them.")
        self.mc_radios.setPlaceholderText("all radios")
        p3, (self.tcp_host, self.tcp_port) = page(("Host", "127.0.0.1", 120), ("Port", "5762", 70))
        p4, (self.ser_port, self.ser_baud) = page(("COM", "COM3", 90), ("Baud", "57600", 80))
        self._udp_pages = (p0, p1, p2)
        for p in (p0, p1, p2, p3, p4):
            self.link_fields.addWidget(p)
        self.link_type.currentIndexChanged.connect(self.link_fields.setCurrentIndex)
        # QStackedWidget is a QFrame: without this it picks up the bar's
        # framed style and stretches into an empty box.
        self.link_fields.setStyleSheet("QStackedWidget { border:none; background:transparent; }")
        self.link_fields.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Preferred)
        lay.addWidget(self.link_fields)
        lay.addWidget(self._btn("Add link", self.add_link_from_fields))
        # The link chips scroll sideways rather than widen the window: with
        # the UDP address fields and two links open the bar was wider than
        # the operator's 1280 px window.
        holder = QWidget()
        holder.setObjectName("chipholder")
        holder.setStyleSheet("QWidget#chipholder { background:transparent; }")
        self.chips = QHBoxLayout(holder)
        self.chips.setContentsMargins(0, 0, 0, 0)
        self.chips.setSpacing(6)
        self.chips.addStretch()
        self.chip_scroll = QScrollArea()
        self.chip_scroll.setWidget(holder)
        self.chip_scroll.setWidgetResizable(True)
        self.chip_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.chip_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.chip_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.chip_scroll.setStyleSheet(
            "QScrollArea { background:transparent; border:none; }"
            f" QScrollBar:horizontal {{ height:4px; background:transparent; }}"
            f" QScrollBar::handle:horizontal {{ background:{g.TEXT_MUTED}; border-radius:2px; }}"
            " QScrollBar::add-line, QScrollBar::sub-line { width:0; }")
        self.chip_scroll.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.chip_scroll.setMinimumWidth(60)
        self.chip_scroll.setFixedHeight(30)
        lay.addWidget(self.chip_scroll, stretch=1)
        self.cams_btn = self._btn("Cams", self.open_cameras,
                                  tip="Camera screen: every camera's live video at once")
        lay.addWidget(self.cams_btn)
        self.fleet_count = QLabel("0 drones")
        self.fleet_count.setStyleSheet(f"color:{g.TEXT}; font-size:12px; font-weight:bold;")
        lay.addWidget(self.fleet_count)
        return bar

    def open_cameras(self):
        """The Swarm camera screen (swarm_cams.py): built on first use,
        re-shown after that. Its streams run only while it is open."""
        win = getattr(self, "_cams_window", None)
        if win is None:
            from swarm_cams import SwarmCamWindow       # imported on demand
            win = SwarmCamWindow(self)
            self._cams_window = win
        self.g.present_window(win)

    def _build_fleet_panel(self):
        g = self.g
        panel = QFrame()
        panel.setMinimumWidth(SIDE_MIN - 20)
        panel.setStyleSheet("QFrame { border:none; }")
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)
        head = QHBoxLayout()
        t = QLabel("FLEET")
        t.setStyleSheet(f"color:{g.HIT_RED}; font-size:10px; font-weight:bold; letter-spacing:1px;")
        head.addWidget(t)
        head.addStretch()
        head.addWidget(self._btn("All", lambda: self._select_all(True)))
        head.addWidget(self._btn("None", lambda: self._select_all(False)))
        lay.addLayout(head)
        self.sel_label = QLabel("")
        self.sel_label.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        lay.addWidget(self.sel_label)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setStyleSheet(f"QScrollArea {{ background:{g.BG}; border:none; }}")
        holder = QWidget()
        self.cards_lay = QVBoxLayout(holder)
        self.cards_lay.setContentsMargins(0, 0, 4, 0)
        self.cards_lay.setSpacing(8)
        self.empty = QLabel("No drones yet.\n\nAdd a link above. Each drone appears here "
                            "when its flight controller's heartbeat arrives.\n\nEvery drone "
                            "needs its own MAV_SYSID (1, 2, 3 ...).\n\nThe Swarm is for "
                            "copters only. A VTOL on a swarm link is shown, but gets no "
                            "swarm commands.")
        self.empty.setWordWrap(True)
        self.empty.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:12px; padding:12px;")
        self.cards_lay.addWidget(self.empty)
        self.cards_lay.addStretch()
        scroll.setWidget(holder)
        lay.addWidget(scroll, stretch=1)
        return panel

    def _build_control_panel(self):
        g = self.g
        scroll = QScrollArea()
        scroll.setMinimumWidth(SIDE_MIN)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet(f"QScrollArea {{ background:{g.BG}; border:none; }}")
        holder = QWidget()
        lay = QVBoxLayout(holder)
        lay.setContentsMargins(0, 0, 6, 0)
        lay.setSpacing(6)

        box, b = self._section("SELECTED DRONES")
        self.takeoff_alt = self._spin(20, 2, 120, 1, " m")
        self.takeoff_step = self._spin(5, 0, 30, 1, " m")
        self._pair(b, "Takeoff", self.takeoff_alt, "step", self.takeoff_step,
                   "Takeoff height of the lowest-ID drone, plus this step for each next drone")
        grid = QGridLayout()
        grid.setSpacing(4)
        for i, (text, h, tip) in enumerate([
                ("Arm", lambda: self.group("arm"), "Arm the selected drones (pre-arm checked per drone)"),
                ("Takeoff", lambda: self.group("takeoff"), "Guided takeoff, staggered altitudes"),
                ("Guided", lambda: self.group("guided"), "Switch the selected drones to Guided"),
                ("Hold", lambda: self.group("hold"), "Brake: stop and hold position"),
                ("Auto", lambda: self.group("auto"), "Fly the mission already on each drone. A drone armed on the "
                 "ground starts its mission, takeoff included (no throttle needed)"),
                ("Disarm", lambda: self.group("disarm"), "Only drones on the ground")]):
            grid.addWidget(self._btn(text, h, tip=tip), i // 3, i % 3)
        b.addLayout(grid)
        r = QHBoxLayout()
        r.setSpacing(4)
        r.addWidget(self._btn("RTL", lambda: self.group("rtl"), "warn",
                              "Return the selected drones home"))
        r.addWidget(self._btn("Land", lambda: self.group("land"), "warn",
                              "Land the selected drones where they are"))
        b.addLayout(r)
        lay.addWidget(box)

        box, b = self._section("WHOLE FLEET")
        r = QHBoxLayout()
        r.setSpacing(4)
        r.addWidget(self._btn("RTL ALL", lambda: self.group("rtl", everyone=True), "danger",
                              "Every connected drone returns home (never locked)"))
        r.addWidget(self._btn("LAND ALL", lambda: self.group("land", everyone=True), "danger",
                              "Every connected drone lands where it is (never locked)"))
        b.addLayout(r)
        lay.addWidget(box)
        self._hover_test = HoverTest(self) if HOVER_TEST else None      # HOVER_TEST
        if self._hover_test:                                            # HOVER_TEST
            lay.addWidget(self._hover_test.build())                     # HOVER_TEST

        box, b = self._section("SAFETY LIMITS")
        self.min_h = self._spin(10, 1, 200, 1, " m")
        # 3 m, not 5: the default takeoff step is 5 m, and a limit equal to
        # the stagger alarms on every normal staggered takeoff.
        self.min_v = self._spin(3, 0, 100, 0.5, " m", 1)
        self.lost_s = self._spin(5, 2, 60, 1, " s")
        self.low_batt = self._spin(25, 0, 90, 1, " %")
        self._row(b, "Min horizontal gap", self.min_h)
        self._row(b, "Min vertical gap", self.min_v)
        self._row(b, "Link lost after", self.lost_s)
        self._row(b, "Low battery at", self.low_batt)
        self.min_h.setToolTip("Alarm when two airborne drones are closer than this sideways "
                              "AND closer than the vertical gap")
        self.min_v.setToolTip("Alarm when two airborne drones are closer than this in height "
                              "AND closer than the horizontal gap")
        lay.addWidget(box)

        box, b = self._section("RETURN ALTITUDES")
        self.rtl_base = self._spin(30, 5, 300, 1, " m")
        self.rtl_step = self._spin(5, 0, 50, 1, " m")
        self._pair(b, "RTL alt", self.rtl_base, "step", self.rtl_step,
                   "RTL height of the lowest-ID drone, plus this step for each next drone")
        b.addWidget(self._btn("Write staggered RTL altitudes", self.write_rtl_altitudes,
                              tip="RTL_ALT_M, one per drone"))
        lay.addWidget(box)

        lay.addWidget(self._build_spacing_box())
        lay.addWidget(self._build_formation_box())

        box, b = self._section("SWARM READINESS")
        self.ready_table = QTableWidget(0, 5)
        self.ready_table.setHorizontalHeaderLabels(["Drone", "GCS", "FS", "RTL", "Result"])
        for i, tip in enumerate(["", "Does the drone accept this GCS (ID 254)?", "GCS-loss fail-safe",
                                 "Return (RTL) altitude", ""]):
            if tip:
                self.ready_table.horizontalHeaderItem(i).setToolTip(tip)
        self.ready_table.setStyleSheet(self.main_app._table_style())
        self.ready_table.verticalHeader().setVisible(False)
        self.ready_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.ready_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.ready_table.verticalHeader().setDefaultSectionSize(20)
        self.ready_table.setMinimumHeight(84)
        b.addWidget(self.ready_table)
        r = QHBoxLayout()
        r.setSpacing(4)
        r.addWidget(self._btn("Check", self.check_readiness, tip="Read each drone's swarm parameters"))
        r.addWidget(self._btn("Apply fail-safe", self.apply_failsafe,
                              tip="Let each drone hear this GCS (ID 254) and turn on its GCS-loss fail-safe"))
        r.addWidget(self._btn("Set ID", self.set_system_id,
                              tip="Give the ONE ticked drone a new system ID (MAV_SYSID). "
                                  "Refused while two drones share its ID"))
        b.addLayout(r)
        self.ready_note = QLabel("")
        self.ready_note.setWordWrap(True)
        self.ready_note.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        b.addWidget(self.ready_note)
        lay.addWidget(box)

        box, b = self._section("ALARMS")
        self.alarm_list = QLabel("None")
        self.alarm_list.setWordWrap(True)
        self.alarm_list.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:12px;")
        b.addWidget(self.alarm_list)
        lay.addWidget(box)
        lay.addStretch()
        scroll.setWidget(holder)
        return scroll

    # ================================================================ links
    def add_link_from_fields(self):
        i = self.link_type.currentIndex()
        try:
            if i == 0:
                conn = udp_connection("listen", self.udp_listen_ip.text(), self.udp_port.text())
                baud = 57600
            elif i == 1:
                conn = udp_connection("send", self.udp_dest_ip.text(), self.udp_dest_port.text())
                baud = 57600
            elif i == 2:
                conn = mcast_connection(self.mc_group.text(), self.mc_iface.text(),
                                        self.mc_radios.text())
                baud = 57600
            elif i == 3:
                conn, baud = f"tcp:{self.tcp_host.text().strip()}:{int(self.tcp_port.text())}", 57600
            else:
                conn, baud = self.ser_port.text().strip(), int(self.ser_baud.text())
        except ValueError as e:
            why = str(e) if i in (0, 1, 2) else "the port and baud must be numbers"
            self._log(f"Link not added: {why}", "error")
            return
        self.add_link(conn, baud)

    def add_link(self, conn, baud=57600):
        if any(l["connection"] == conn for l in self.snap["links"]):
            self._log(f"{conn} is already open", "warning")
            return
        self._log(f"Opening link {conn} ...", "info")
        self.thread.submit("link", None, conn, self.thread.engine.add_link, conn, baud)

    def _remove_link(self, link_id):
        self.thread.submit("unlink", None, f"link {link_id}",
                           self.thread.engine.remove_link, link_id)

    def _refresh_link_chips(self, links):
        g = self.g
        ids = {l["id"] for l in links}
        for lid in list(self._link_chips):
            if lid not in ids:
                self._link_chips.pop(lid).deleteLater()
        for l in links:
            chip = self._link_chips.get(l["id"])
            if chip is None:
                chip = QFrame()
                h = QHBoxLayout(chip)
                h.setContentsMargins(8, 2, 4, 2)
                h.setSpacing(4)
                chip.lab = QLabel()
                h.addWidget(chip.lab)
                x = QPushButton("✕")
                x.setFixedSize(20, 20)
                x.setToolTip("Close this link")
                x.setStyleSheet(f"QPushButton {{ background:transparent; color:{g.TEXT_MUTED}; border:none; }}"
                                f"QPushButton:hover {{ color:{g.TEXT}; }}")
                x.clicked.connect(lambda _=False, lid=l["id"]: self._remove_link(lid))
                h.addWidget(x)
                self._link_chips[l["id"]] = chip
                self.chips.insertWidget(self.chips.count() - 1, chip)   # before the stretch
            alive = l["rx_age"] is not None and l["rx_age"] < 3 and not l["error"]
            col = "#4FBF72" if alive else ("#E2463F" if l["error"] else g.TEXT_MUTED)
            chip.setStyleSheet(f"QFrame {{ border:1px solid {col}; border-radius:10px; background:transparent; }}"
                               f" QLabel {{ color:{col}; font-size:11px; border:none; }}")
            chip.setToolTip(f"Link {l['id']}: {l['connection']}")
            chip.lab.setText(f"L{l['id']} {short_link_name(l['connection'])} · {l['vehicles']} drone"
                             f"{'' if l['vehicles'] == 1 else 's'} · {l['rate']:.0f} msg/s"
                             + (f" · {l['error']}" if l["error"] else ""))

    # ================================================================ fleet
    def _cfg(self):
        return {"min_h_m": self.min_h.value(), "min_v_m": self.min_v.value(),
                "lost_after_s": self.lost_s.value(), "low_batt_pct": self.low_batt.value(),
                "low_cell_v": LOW_CELL_V, "cells": 0}

    def _on_fleet(self, snap):
        self.snap = snap
        self.thread.lost_after = self.lost_s.value()
        self.thread.spacing_cfg = {"enabled": self.keep_dist.isChecked(), "min_h": self.min_h.value(),
                                   "min_v": self.min_v.value(), "spacing": self.spread_spacing.value(),
                                   "traffic": self.send_traffic.isChecked()}
        self._spacing_status(snap.get("spacing"))
        vs = snap["vehicles"]
        self._refresh_link_chips(snap["links"])
        for v in vs:
            sid = v["sysid"]
            if sid not in self.cards:
                color = DRONE_COLORS[len(self.colors) % len(DRONE_COLORS)]
                self.colors[sid] = color
                card = DroneCard(self.g, sid, color)
                card.clicked.connect(self.set_focus)
                card.check.stateChanged.connect(lambda _=0: self._update_selection_label())
                self.cards[sid] = card
                # Keep the list in system-ID order, whatever order they join in.
                pos = sorted(self.cards).index(sid) + 1     # +1: the empty-state label
                self.cards_lay.insertWidget(pos, card)
                self.empty.hide()
            self.cards[sid].update_from(v)
        # A drone renumbered with Set ID is gone under its old ID.
        for sid in [s for s in self.cards if s not in {v["sysid"] for v in vs}]:
            card = self.cards.pop(sid)
            self.cards_lay.removeWidget(card)
            card.deleteLater()
            self.readiness.pop(sid, None)
            if self.focus_id == sid:
                self.focus_id = None
        if not self.cards:
            self.empty.show()
        if self._flog is not False:
            self._flight_log_tick(vs)
        self.fleet_count.setText(f"{len(vs)} drone{'' if len(vs) == 1 else 's'}")
        self._update_selection_label()

        # An alarm stays up until it has been clear for ALARM_HOLD_S. Two
        # drones sitting right at a limit would otherwise flicker on and off
        # with centimetre altitude noise, and flood the log.
        now = time.time()
        for a in fleet_alarms(vs, self._cfg()):
            self._alarm_seen[(a["kind"], a["sysids"])] = (now, a)
        self._alarm_seen = {k: (t, a) for k, (t, a) in self._alarm_seen.items()
                            if now - t < ALARM_HOLD_S}
        alarms = [a for _, a in self._alarm_seen.values()]
        flagged = {sid for a in alarms for sid in a["sysids"]}
        for sid, card in self.cards.items():
            card.set_alarm(sid in flagged)
        # Log each alarm once when it starts and once when it clears. Keyed
        # by kind + drones, so a changing distance does not re-log it.
        now_alarms = {(a["kind"], a["sysids"]): a["text"] for a in alarms}
        for k, text in now_alarms.items():
            if k not in self._alarm_keys:
                self._log("ALARM " + text, "error")
        for k in set(self._alarm_keys) - set(now_alarms):
            drones = " and ".join(f"drone {s}" for s in k[1])
            self._log(f"Cleared: {k[0]} alarm, {drones}", "success")
        self._alarm_keys = now_alarms
        self._formation_tick(snap, alarms)
        if getattr(self, "_hover_test", None):                          # HOVER_TEST
            self._hover_test.tick(snap)                                 # HOVER_TEST
        if alarms:
            self.alarm_banner.setText("⚠  " + "   •   ".join(a["text"] for a in alarms[:4])
                                      + (f"   (+{len(alarms) - 4} more)" if len(alarms) > 4 else ""))
            self.alarm_banner.show()
            self.alarm_list.setText("<br>".join(f"<span style='color:#FF8A80'>●</span> {html.escape(a['text'])}"
                                                for a in alarms))
        else:
            self.alarm_banner.hide()
            self.alarm_list.setText("None")

        if self.map_ready:
            self._send_art(vs)
            pts = [{"id": v["sysid"], "lat": v["lat"], "lon": v["lon"],
                    "hdg": round(v.get("heading") or 0, 1), "color": self.colors[v["sysid"]],
                    "label": f"D{v['sysid']}", "focus": v["sysid"] == self.focus_id,
                    "alarm": v["sysid"] in flagged,
                    "glyph": "copter" if v.get("interface") == "copter" else "vtol"}
                   for v in vs if v.get("lat") is not None and abs(v["lat"]) > 1e-6]
            self._js(f"window.swarm && swarm.update({json.dumps(pts)});")

    def _update_selection_label(self):
        n = len(self.cards)
        k = sum(1 for c in self.cards.values() if c.check.isChecked())
        self.sel_label.setText(f"{k} of {n} selected for group commands" if n else "")

    def _select_all(self, on):
        for c in self.cards.values():
            if c.check.isEnabled():         # a VTOL card stays unticked
                c.check.setChecked(on)

    def set_focus(self, sysid):
        self.focus_id = sysid
        for sid, c in self.cards.items():
            c.set_focus(sid == sysid)
        v = self._vehicle(sysid)
        if v and v.get("lat"):
            self._js(f"window.swarm && swarm.focus({v['lat']}, {v['lon']});")

    def _vehicle(self, sysid):
        return next((v for v in self.snap["vehicles"] if v["sysid"] == sysid), None)

    # ============================================================= commands
    def group(self, kind, everyone=False):
        """One command to the selected drones (or the whole fleet): checked
        per drone, one confirmation listing who gets it and who does not.
        Returns the drones it was sent to (None when nothing was sent)."""
        vs = self.snap["vehicles"]
        if not everyone:
            vs = [v for v in vs if self.cards.get(v["sysid"]) and self.cards[v["sysid"]].check.isChecked()]
        label = {"arm": "Arm", "disarm": "Disarm", "takeoff": "Takeoff"}.get(kind) or ACTION_LABELS[kind]
        if not vs:
            self._log(f"{label}: no drones {'connected' if everyone else 'selected'}", "warning")
            return
        ready, excluded, warned = [], [], {}
        for v in vs:
            sid = v["sysid"]
            if v["link_state"] == "conflict":
                excluded.append((sid, "duplicate system ID"))
            elif v["link_state"] == "lost":
                excluded.append((sid, "link lost"))
            elif v["interface"] is None:
                excluded.append((sid, not_in_swarm(v["family"])))
            elif kind == "arm" and v["armed"]:
                excluded.append((sid, "already armed"))
            elif kind == "arm":
                w = prearm_warnings(v)
                if w:
                    warned[sid] = w
                ready.append(sid)
            elif kind == "takeoff" and not v["armed"]:
                excluded.append((sid, "not armed"))
            elif kind == "disarm" and not v["armed"]:
                excluded.append((sid, "already disarmed"))
            elif kind == "disarm" and (v.get("alt_rel") or 0) > 1.0 and v.get("landed") != 1:
                excluded.append((sid, f"in the air ({v['alt_rel']:.0f} m) - land it first"))
            else:
                ready.append(sid)
        if not ready:
            self._log(f"{label}: nothing to send - " + "; ".join(f"drone {s}: {r}" for s, r in excluded), "warning")
            return
        # Heights come from each drone's place in the whole selection, not
        # among those that passed: an excluded drone 1 must not hand its
        # height to drone 2, or a re-sent takeoff would stack two drones.
        alts = (stagger([v["sysid"] for v in vs], self.takeoff_alt.value(),
                        self.takeoff_step.value()) if kind == "takeoff" else {})
        lines = []
        for sid in ready:
            v = self._vehicle(sid)
            extra = f" to {alts[sid]:g} m" if kind == "takeoff" else ""
            if kind in ACTION_LABELS:
                extra = f" ({ACTIONS[v['interface']][kind]})"
            warn = f"   ⚠ {', '.join(warned[sid])}" if sid in warned else ""
            lines.append(f"  • Drone {sid} {INTERFACE_NAMES[v['interface']]}{extra}{warn}")
        text = f"{label} {len(ready)} drone{'s' if len(ready) != 1 else ''}:\n\n" + "\n".join(lines)
        if excluded:
            text += "\n\nNot sent to:\n" + "\n".join(f"  • Drone {s}: {r}" for s, r in excluded)
        send = list(ready)
        if kind == "arm" and warned:
            clear = [s for s in ready if s not in warned]
            box = QMessageBox(QMessageBox.Icon.Warning, "Swarm Arm",
                              text + "\n\nSome drones fail pre-arm checks.", parent=self)
            b_clear = box.addButton(f"Arm {len(clear)} clear", QMessageBox.ButtonRole.AcceptRole) if clear else None
            b_all = box.addButton(f"Arm all {len(ready)}", QMessageBox.ButtonRole.DestructiveRole)
            box.addButton(QMessageBox.StandardButton.Cancel)
            box.exec()
            if box.clickedButton() is b_all:
                send = list(ready)
            elif b_clear is not None and box.clickedButton() is b_clear:
                send = clear
            else:
                return
        else:
            staged = None
            if kind == "takeoff" and len(ready) > 1:
                d, a, b = spacing_geo.closest_ground_pair(
                    [v for v in (self._vehicle(s) for s in ready) if v and v.get("lat") is not None])
                if d is not None and d < spacing_geo.STAGED_GROUND_M:
                    staged = (d, a, b)
                    order = spacing_geo.staged_order({s: alts[s] for s in ready})
                    text += (f"\n\nDrones {a} and {b} stand {d:.1f} m apart (closer than "
                             f"{spacing_geo.STAGED_GROUND_M:g} m): they take off ONE AT A TIME, highest "
                             f"first - {' → '.join(f'D{s}' for s in order)}. Each starts once the one "
                             f"before is {spacing_geo.STAGED_CLEAR_M:g} m up. RTL / LAND stops the rest.")
            danger = kind in ("rtl", "land", "disarm")
            reply = QMessageBox.question(
                self, f"Swarm {label}", text + "\n\nSend?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.Yes if danger else QMessageBox.StandardButton.No)
            if reply != QMessageBox.StandardButton.Yes:
                return
        eng = self.thread.engine
        if kind == "takeoff" and staged:
            self.thread.submit("staged", None, "Staged take-off", eng.takeoff_staged,
                               {s: alts[s] for s in send})
            self._log(f"Staged take-off: drones {staged[1]} and {staged[2]} stand {staged[0]:.1f} m "
                      "apart - one at a time, highest first", "info")
            return send
        for sid in send:
            if kind == "arm":
                self.thread.submit("cmd", sid, "Arm", eng.arm, sid, True)
            elif kind == "disarm":
                self.thread.submit("cmd", sid, "Disarm", eng.arm, sid, False)
            elif kind == "takeoff":
                self.thread.submit("cmd", sid, f"Takeoff {alts[sid]:g} m", eng.takeoff, sid, alts[sid])
            else:
                self.thread.submit("cmd", sid, label, eng.action, sid, kind)
        self._log(f"{label} sent to drone{'s' if len(send) > 1 else ''} "
                  + ", ".join(str(s) for s in send), "info")
        return send

    # =========================================================== parameters
    # ============================================================ formation
    # ============================================================== spacing
    def _build_spacing_box(self):
        """Keeping the drones apart (swarm_spacing.py): keep distance by the
        GCS, spread out into a line / grid, and the drones' own avoidance."""
        g = self.g
        box, b = self._section("SPACING")
        self.keep_dist = QCheckBox("Keep distance (GCS makes one drone give way)")
        self.keep_dist.setChecked(True)
        self.keep_dist.setToolTip(
            "When two airborne drones are (or within 3 s will be) inside the Min horizontal AND Min "
            "vertical gap, one gives way:\n"
            "  • landing / RTL / avoiding / pilot-flown (Loiter, Alt Hold ...) / formation: never moved\n"
            "  • on a mission (Auto): WAITS (Brake), resumes the mission when clear\n"
            "  • holding (Guided, Brake): MOVES out of the way, to the spacing below\n"
            "  • same priority: the higher drone ID gives way")
        self.keep_dist.setStyleSheet(f"color:{g.TEXT}; font-size:11px;")
        b.addWidget(self.keep_dist)
        self.spread_spacing = self._spin(15, 5, 100, 1, " m")
        self.spread_pattern = SafeCombo()
        self.spread_pattern.addItem("Line", "line")
        self.spread_pattern.addItem("Grid", "grid")
        self.spread_pattern.setStyleSheet(self.main_app._combo_style())
        tip = ("Spread out: distance between neighbours (10-15 m suggested). Also how far keep "
               "distance moves a drone out of the way")
        r = QHBoxLayout()
        r.setSpacing(4)
        lab = QLabel("Spacing")
        lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        lab.setToolTip(tip)
        self.spread_spacing.setToolTip(tip)
        self._fit_width(self.spread_spacing, 64)
        r.addWidget(lab, stretch=1)
        r.addWidget(self.spread_spacing)
        r.addWidget(self.spread_pattern, stretch=1)
        b.addLayout(r)
        r = QHBoxLayout()
        r.setSpacing(4)
        r.addWidget(self._btn("Spread out", self.spread_out,
                              tip="The ticked drones (in the air, holding) fly to a line / grid at this "
                                  "spacing around their centre, each to its nearest place, at its own height"))
        r.addWidget(self._btn("On-board avoidance", self.apply_avoidance,
                              tip="Turn on each drone's own collision avoidance (ArduPilot AVD, "
                                  "drone-sized: climb or descend away from a drone 8 s ahead). Disarmed only"))
        b.addLayout(r)
        self.send_traffic = QCheckBox("Send drone positions for on-board avoidance")
        self.send_traffic.setChecked(True)
        self.send_traffic.setToolTip(
            "Each flying drone is sent the others' positions (as ADS-B traffic) for its own avoidance. "
            "Never its own position: drones sharing one radio link are not told about each other "
            "(keep distance covers them)")
        self.send_traffic.setStyleSheet(f"color:{g.TEXT}; font-size:11px;")
        b.addWidget(self.send_traffic)
        self.spacing_note = QLabel("")
        self.spacing_note.setWordWrap(True)
        self.spacing_note.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        b.addWidget(self.spacing_note)
        return box

    def _spacing_status(self, st):
        if st is None:
            return
        bits = []
        if st.get("staged"):
            bits.append("staged take-off running")
        for s, gd in sorted(st.get("managing", {}).items()):
            what = "waiting" if gd["set"] == "BRAKE" else "moved aside"
            bits.append(f"D{s} {what} for D{gd['other']}"
                        + (f", resumes {gd['prev']}" if gd["prev"] in spacing_geo.MISSION else ""))
        bits.insert(0, "Keep distance on" if self.keep_dist.isChecked() else "Keep distance OFF")
        if st.get("traffic_sent"):
            bits.append(f"traffic sent: {st['traffic_sent']}")
        if len(bits) == 1 and self.keep_dist.isChecked():
            bits.append("drones close on the ground take off one at a time")
        self.spacing_note.setText(" · ".join(bits))

    def spread_out(self):
        vs = [v for v in self.snap["vehicles"]
              if self.cards.get(v["sysid"]) and self.cards[v["sysid"]].check.isChecked()]
        if len(vs) < 2:
            self._log("Spread out: tick at least two drones (in the air)", "warning")
            return
        pattern, spacing = self.spread_pattern.currentData(), self.spread_spacing.value()
        if spacing < self.min_h.value():
            self._log(f"Spread out: spacing {spacing:g} m is under the Min horizontal gap "
                      f"{self.min_h.value():g} m - the drones would alarm at their places", "warning")
            return
        if QMessageBox.question(
                self, "Spread out",
                f"Drones {', '.join(str(v['sysid']) for v in vs)} fly to a {pattern} {spacing:g} m apart, "
                "around where they are now, each to its nearest place, at its own height (raised where "
                f"two are within {self.min_v.value():g} m in height).\n\nOnly drones holding in Guided or "
                "Brake are moved. Send?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        self.thread.submit("spacing", None, f"Spread out ({pattern})", self.thread.engine.spread_out,
                           [v["sysid"] for v in vs], spacing, pattern, self.min_v.value())

    def apply_avoidance(self):
        vs = [v for v in self.snap["vehicles"] if v["link_state"] == "ok" and v["interface"]]
        armed = [v["sysid"] for v in vs if v["armed"]]
        if armed:
            self._log("On-board avoidance: disarm first - armed: " + ", ".join(map(str, armed)), "warning")
            return
        if not vs:
            self._log("On-board avoidance: no live drones", "warning")
            return
        names = ", ".join(f"{n}={v:g}" for n, v in spacing_geo.AVOIDANCE_PARAMS)
        if QMessageBox.question(
                self, "On-board avoidance",
                "Every live drone gets ArduPilot's own collision avoidance, sized for drones: "
                "warned 10 s / 20 m ahead, and 8 s / 10 m ahead it climbs or descends away from the other "
                "drone by itself (the one above climbs), then carries on.\n\n"
                f"{names}\n\nThe GCS sends each drone the others' positions while they fly. Apply?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        for v in vs:
            self.thread.submit("param", v["sysid"], "On-board avoidance",
                               self.thread.engine.apply_avoidance, v["sysid"])

    def _build_formation_box(self):
        """Formation flight: the ticked drones follow a leader in a shape,
        each in ArduCopter's FOLLOW mode (swarm_formation.py). Take off
        first; RTL ALL / LAND ALL work at any time."""
        g = self.g
        box, b = self._section("FORMATION")
        r = QHBoxLayout()
        r.setSpacing(4)
        lab = QLabel("Shape")
        lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        r.addWidget(lab, stretch=1)
        self.form_shape = SafeCombo()
        for key, name in formation_geo.SHAPES:
            self.form_shape.addItem(name, key)
        self.form_shape.setStyleSheet(self.main_app._combo_style())
        self.form_shape.setToolTip("Where the followers fly, behind / beside the leader; "
                                   "the shape turns with the leader's heading")
        r.addWidget(self.form_shape, stretch=2)
        lab = QLabel("Leader")
        lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        r.addWidget(lab)
        self.form_leader = SafeCombo()
        self.form_leader.addItem("auto", 0)
        self.form_leader.setStyleSheet(self.main_app._combo_style())
        self.form_leader.setToolTip("The drone the others follow. auto = the lowest ticked drone. "
                                    "Fly the leader as usual (Auto mission, Guided, RC).")
        r.addWidget(self.form_leader, stretch=1)
        b.addLayout(r)
        self.form_spacing = self._spin(15, 5, 200, 1, " m")
        self.form_step = self._spin(5, 0, 50, 1, " m")
        self._pair(b, "Spacing", self.form_spacing, "height", self.form_step,
                   "Spacing: distance between neighbours in the shape. Height: each follower "
                   "this much higher than the one before, above the leader")
        self.form_relay = QCheckBox("Relay leader position via the GCS")
        self.form_relay.setChecked(True)
        self.form_relay.setToolTip("Also send the leader's position to every follower from the GCS. "
                                   "Off: only what the radios pass drone to drone (DDLmesh)")
        self.form_relay.setStyleSheet(f"color:{g.TEXT}; font-size:11px;")
        b.addWidget(self.form_relay)
        self.form_turns = QCheckBox("Shape turns with the leader")
        self.form_turns.setChecked(True)
        self.form_turns.setToolTip("On: the shape stays behind the leader as it turns (after a sharp turn "
                                   "the followers need some seconds to swing round). Off: the shape keeps its "
                                   "compass orientation (ahead = north) - steadier for missions with corners")
        self.form_turns.setStyleSheet(f"color:{g.TEXT}; font-size:11px;")
        b.addWidget(self.form_turns)
        r = QHBoxLayout()
        self.form_start_btn = self._btn("Start formation", self.start_formation,
                                        tip="The ticked drones (in the air) follow the leader in this shape")
        self.form_stop_btn = self._btn("Stop formation", lambda: self.stop_formation("by the operator"),
                                       kind="warn", tip="Followers BRAKE and hold where they are")
        r.addWidget(self.form_start_btn)
        r.addWidget(self.form_stop_btn)
        b.addLayout(r)
        self.form_status = QLabel("Not flying. Take off first, then Start formation.")
        self.form_status.setWordWrap(True)
        self.form_status.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        b.addWidget(self.form_status)
        self._form_stopping = False
        return box

    def _formation_plan(self):
        """(leader, followers, shape, spacing, step) from the panel, or a reason."""
        vs = [v for v in self.snap["vehicles"]
              if self.cards.get(v["sysid"]) and self.cards[v["sysid"]].check.isChecked()]
        picked = [v["sysid"] for v in vs]
        leader = self.form_leader.currentData() or (min(picked) if picked else None)
        if leader is None:
            return None, "tick the drones to fly in formation (the leader and its followers)"
        followers = [s for s in picked if s != leader]
        if not followers:
            return None, "tick at least one drone besides the leader"
        return (leader, followers, self.form_shape.currentData(), self.form_spacing.value(),
                self.form_step.value()), ""

    def start_formation(self):
        plan, why = self._formation_plan()
        if plan is None:
            self._log(f"Formation: {why}", "warning")
            return
        leader, followers, shape, spacing, step = plan
        offs = formation_geo.slots(shape, len(followers), spacing, step)
        bad = formation_geo.slot_conflicts(offs, self.min_h.value(), self.min_v.value())
        if bad:
            self._log(f"Formation not started: two slots closer than the separation limits "
                      f"({bad[0][2]} m apart, {bad[0][3]} m in height). More spacing or height.", "error")
            return
        lines = "\n".join(f"  Drone {f}: {self.thread.engine._slot_text(o)}" for f, o in zip(followers, offs))
        if QMessageBox.question(
                self, "Start formation",
                f"{formation_geo.SHAPE_NAMES[shape]} behind drone {leader}.\n\n{lines}\n\n"
                "Each follower switches to FOLLOW and holds its place by itself; fly the leader as "
                f"usual. Tip: {formation_geo.ACCEL_LIMIT_NOTE}.\n\nStart?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        self._form_stopping = False
        self._log(f"Starting formation {formation_geo.SHAPE_NAMES[shape]}: leader {leader}, "
                  f"followers {', '.join(map(str, followers))} ...", "info")
        self.thread.submit("formation", None, "Start formation", self.thread.engine.formation_start,
                           leader, followers, shape, spacing, step, self.form_relay.isChecked(),
                           self.min_h.value(), self.min_v.value(), self.form_turns.isChecked())

    def stop_formation(self, why="by the operator"):
        if not self.thread.engine.formation_active():
            if why == "by the operator":
                self._log("No formation is flying", "info")
            return
        self._form_stopping = True
        self.thread.submit("formation", None, "Stop formation", self.thread.engine.formation_stop, why)

    def _formation_tick(self, snap, alarms):
        """Leader list, status line, and the automatic stops."""
        ids = [v["sysid"] for v in snap["vehicles"] if v.get("interface") == "copter"]
        have = [self.form_leader.itemData(i) for i in range(1, self.form_leader.count())]
        if ids != have:
            cur = self.form_leader.currentData()
            self.form_leader.blockSignals(True)
            while self.form_leader.count() > 1:
                self.form_leader.removeItem(1)
            for s in ids:
                self.form_leader.addItem(f"D{s}", s)
            self.form_leader.setCurrentIndex(max(0, self.form_leader.findData(cur)))
            self.form_leader.blockSignals(False)
        f = snap.get("formation")
        if f is None:
            self._form_stopping = False
            self.form_status.setText("Not flying. Take off first, then Start formation.")
            return
        bits = []
        for s, st in sorted(f["followers"].items()):
            if not st["following"]:
                bits.append(f"D{s}: {st['mode'] or '?'}")
            elif st["error"] is None:
                bits.append(f"D{s}: -")
            else:
                bits.append(f"D{s} {st['error'][0]:.1f} m off")
        self.form_status.setText(f"{f['name']} · leader D{f['leader']} · " + " · ".join(bits))
        if self._form_stopping:
            return
        lead = self._vehicle(f["leader"]) or {}
        members = {f["leader"], *f["followers"]}
        if lead.get("link_state") == "lost":
            self._log(f"Formation: leader D{f['leader']} LOST - stopping, followers hold", "error")
            self.stop_formation(f"leader {f['leader']} lost")
            return
        for a in alarms:
            if a["kind"] == "separation" and set(a["sysids"]) & members:
                pair = " and ".join(f"D{s}" for s in a["sysids"])
                self._log(f"Formation: separation alarm ({pair}) - stopping, followers hold", "error")
                self.stop_formation(f"separation alarm {pair}")
                return

    def write_rtl_altitudes(self):
        vs = [v for v in self.snap["vehicles"] if v["link_state"] == "ok" and v["interface"]]
        if not vs:
            self._log("RTL altitudes: no live drones", "warning")
            return
        alts = stagger([v["sysid"] for v in vs], self.rtl_base.value(), self.rtl_step.value())
        text = "\n".join(f"  • Drone {s}: {a:g} m" for s, a in alts.items())
        if QMessageBox.question(self, "Write RTL altitudes",
                                f"Each drone returns home at its own height:\n\n{text}\n\nWrite?",
                                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        eng = self.thread.engine

        def write(sid, alt):
            name, raw = eng.rtl_alt_param(sid, alt)
            r = eng.param_set(sid, name, raw)
            r["result"] = f"{name} = {raw:g}: {r['result']}"
            return r
        for sid, alt in alts.items():
            self.thread.submit("param", sid, f"RTL altitude {alt:g} m", write, sid, alt)

    def check_readiness(self):
        vs = [v for v in self.snap["vehicles"] if v["link_state"] == "ok" and v["interface"]]
        if not vs:
            self._log("Readiness: no live drones", "warning")
            return
        self.readiness = {}
        self.ready_table.setRowCount(0)
        self.ready_note.setText("Reading parameters from each drone ...")
        for v in vs:
            self.thread.submit("ready", v["sysid"], "Readiness", self.thread.engine.readiness, v["sysid"])

    def _show_readiness(self):
        g = self.g
        rows = sorted(self.readiness.items())
        self.ready_table.setRowCount(len(rows))
        rtl = {}
        for sid, r in rows:
            alt = r.get("rtl_alt", (None, None))[1]
            if alt is not None:
                rtl.setdefault(round(alt, 1), []).append(sid)
        issues_total = 0
        for i, (sid, r) in enumerate(rows):
            lo = r.get("gcs_lo", (None, None))[1]
            hi = r.get("gcs_hi", (None, None))[1]
            covered = lo is not None and (lo == 254 or (hi and lo <= 254 <= hi))
            fs = r.get("fs_gcs", (None, None))[1]
            alt = r.get("rtl_alt", (None, None))[1]
            issues = []
            if lo is None:
                issues.append("GCS ID not read - Check again")
            elif not covered:
                issues.append("GCS 254 not heard")
            if fs is None:
                issues.append("fail-safe not read")
            elif not fs:
                issues.append("GCS fail-safe off")
            if alt is not None and len(rtl.get(round(alt, 1), [])) > 1:
                issues.append("same RTL alt")
            issues_total += len(issues)
            cells = [f"D{sid}",
                     "254 ok" if covered else f"{lo:g}" + (f"-{hi:g}" if hi else "") if lo is not None else "?",
                     ("on" if fs else "off") if fs is not None else "?",
                     f"{alt:g} m" if alt is not None else "?",
                     "OK" if not issues else ", ".join(issues)]
            for c, t in enumerate(cells):
                it = QTableWidgetItem(t)
                if c == 4:
                    it.setForeground(Qt.GlobalColor.green if not issues else Qt.GlobalColor.red)
                self.ready_table.setItem(i, c, it)
        batt_todo = self._battery_failsafe_notes(rows)
        if issues_total:
            note = "Fix with Apply fail-safe (GCS ID + fail-safe) and Write staggered RTL altitudes."
        elif batt_todo:
            note = "Press Apply fail-safe: battery fail-safe is off (details in the log)."
        else:
            note = "All drones ready for swarm flight."
        self.ready_note.setText(note)

    def _battery_failsafe_notes(self, rows):
        """Log, per drone, a battery fail-safe that Apply fail-safe would set
        (off, or made for a different pack - see battery_failsafe_plan), or a
        battery that is not measured. Returns the drones that need it."""
        live = {v["sysid"]: v for v in self.snap["vehicles"]}
        todo = []
        for sid, r in rows:
            cur = {k: r.get(k, (None, None))[1] for k in
                   ("batt_fs", "batt_low_v", "batt_low_mah", "batt_crt_act", "batt_crt_v")}
            if cur["batt_fs"] is None:
                continue                    # no battery parameters on this drone
            plan = battery_failsafe_plan(cell_count(live.get(sid, {})), cur)
            if plan is None:
                self._log(f"Drone {sid}: battery not measured - connect its flight battery and "
                          "press Check, so its battery fail-safe can be set", "warning")
            elif plan:
                todo.append(sid)
                what = ("off" if cur["batt_fs"] == 0 else
                        f"set for a different pack (BATT_LOW_VOLT {cur['batt_low_v'] or 0:g} V)")
                self._log(f"Drone {sid}: battery fail-safe {what}. Apply fail-safe sets it: "
                          + ", ".join(f"{n} = {v:g}" for n, v in plan), "warning")
        return todo

    def apply_failsafe(self):
        vs = [v for v in self.snap["vehicles"] if v["link_state"] == "ok" and v["interface"]]
        airborne = [v["sysid"] for v in vs if v["armed"]]
        if airborne:
            self._log("Apply fail-safe: disarm first - armed: " + ", ".join(map(str, airborne)), "warning")
            return
        if not vs:
            self._log("Apply fail-safe: no live drones", "warning")
            return
        cells = {v["sysid"]: cell_count(v) for v in vs}
        if QMessageBox.question(
                self, "Apply fail-safe",
                "Every live drone will:\n\n"
                "  • return home if this GCS goes silent\n"
                "  • return home on low battery, and land on critical battery\n\n"
                "Apply?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        eng = self.thread.engine

        def apply(sid):
            out = []
            if eng.param_get(sid, "MAV_GCS_SYSID") is not None:
                for name, val in (("MAV_GCS_SYSID", 254), ("MAV_GCS_SYSID_HI", 255)):
                    r = eng.param_set(sid, name, val)
                    out.append(f"{name}={val}: {r['result']}")
                    if not r["accepted"]:
                        return {"accepted": False, "result": "; ".join(out)}
            else:
                r = eng.param_set(sid, "SYSID_MYGCS", 254)
                out.append(f"SYSID_MYGCS=254: {r['result']}")
                if not r["accepted"]:
                    return {"accepted": False, "result": "; ".join(out)}
            time.sleep(2.5)            # let heartbeats arrive under the new ID
            name = eng.fs_gcs_param(sid)
            r = eng.param_set(sid, name, 1)
            out.append(f"{name}=1: {r['result']}")
            if not r["accepted"]:
                return {"accepted": False, "result": "; ".join(out)}
            ok = self._apply_battery_failsafe(eng, sid, cells.get(sid), out)
            return {"accepted": ok, "result": "; ".join(out)}
        self._log("Apply fail-safe sent to drone" + ("s " if len(vs) > 1 else " ")
                  + ", ".join(str(v["sysid"]) for v in vs), "info")
        for v in vs:
            n = cells[v["sysid"]]
            if not n:
                self._log(f"Drone {v['sysid']}: battery not measured - its battery fail-safe is "
                          "not set (connect the flight battery, then Apply fail-safe again)", "warning")
                continue
            low, crt, now = BATT_LOW_CELL_V * n, BATT_CRT_CELL_V * n, v.get("batt_v")
            self._log(f"Drone {v['sysid']} ({n}S): battery fail-safe RTL at {low:.1f} V, "
                      f"land at {crt:.1f} V" + (f", now {now:.1f} V" if now else ""), "info")
            if now and now < low + 0.1 * n:
                self._log(f"Drone {v['sysid']}: battery {now:.1f} V is at or below its low limit "
                          f"{low:.1f} V - charge it before flying", "warning")
        for v in vs:
            self.thread.submit("failsafe", v["sysid"], "Fail-safe", apply, v["sysid"])

    @staticmethod
    def _apply_battery_failsafe(eng, sid, n, out):
        """Write the battery fail-safe planned for one drone (worker thread).
        Appends to `out`; returns False only when a write is refused."""
        names = {"batt_fs": "BATT_FS_LOW_ACT", "batt_low_v": "BATT_LOW_VOLT",
                 "batt_low_mah": "BATT_LOW_MAH", "batt_crt_act": "BATT_FS_CRT_ACT",
                 "batt_crt_v": "BATT_CRT_VOLT"}
        cur = {k: eng.param_get(sid, p) for k, p in names.items()}
        plan = battery_failsafe_plan(n, cur)
        if plan is None:
            out.append("battery fail-safe not set: " + ("no battery parameters" if cur["batt_fs"] is None
                                                        else "battery not measured"))
            return True
        if not plan:
            out.append("battery fail-safe already set")
            return True
        for name, val in plan:
            r = eng.param_set(sid, name, val)
            out.append(f"{name}={val:g}: {r['result']}")
            if not r["accepted"]:
                return False
        return True

    def set_system_id(self):
        ticked = [v for v in self.snap["vehicles"]
                  if v["sysid"] in self.cards and self.cards[v["sysid"]].check.isChecked()]
        if len(ticked) != 1:
            self._log("Set ID: tick exactly ONE drone (the one to renumber)", "warning")
            return
        v = ticked[0]
        sid = v["sysid"]
        if v["link_state"] == "conflict":
            QMessageBox.warning(
                self, "Set ID",
                f"Two flight controllers report system ID {sid}. A new ID sent now would reach "
                f"both, and both would change.\n\nPower off every drone that uses ID {sid} "
                f"except ONE, remove the link and add it again (this clears the warning), "
                f"then press Set ID.")
            return
        if v["link_state"] != "ok":
            self._log(f"Set ID: drone {sid} is not live ({v['link_state']})", "warning")
            return
        if v["armed"]:
            self._log(f"Set ID: disarm drone {sid} first", "warning")
            return
        used = {x["sysid"] for x in self.snap["vehicles"]}
        free = next(i for i in range(1, 251) if i not in used)
        new_id, ok = QInputDialog.getInt(
            self, "Set system ID",
            f"New system ID for drone {sid} (1-250, unused):\n\n"
            f"It is written to the flight controller (MAV_SYSID, or SYSID_THISMAV on\n"
            f"older firmware) and saved there. ArduPilot 4.7 and newer change at once;\n"
            f"older firmware reboots the drone (about 15 s).\n\n"
            f"Every POWERED drone that uses ID {sid} takes the new ID: keep the others off.",
            free, 1, 250, 1)
        if not ok:
            return
        if new_id in used:
            self._log(f"Set ID: ID {new_id} is already used by drone {new_id}", "warning")
            return
        self._log(f"Set ID: drone {sid} -> {new_id} ...", "info")
        self.thread.submit("setid", sid, f"Set system ID {sid} -> {new_id}",
                           self.thread.engine.set_system_id, sid, new_id)

    # ============================================================== results
    def _on_result(self, r):
        sid = r["sysid"]
        who = f"Drone {sid}: " if sid is not None else ""
        if r["job"] == "ready":
            if r["accepted"] and isinstance(r["result"], dict):
                self.readiness[sid] = r["result"]
                self._show_readiness()
            else:
                self._log(f"{who}readiness check failed: {r['result']}", "error")
            return
        if r["job"] in ("failsafe", "param") and r["accepted"]:
            # One re-check after the LAST write, not one per drone: parallel
            # checks only add load on a shared link.
            self._recheck.start(1200)
        if r["job"] == "link" and r["accepted"]:
            self._log(f"Link {r['result']} open: {r['label']}", "success")
            return
        res = r["result"]
        if r["job"] != "cmd":           # parameter writes, link jobs: as before
            ok = "accepted" if r["accepted"] else "FAILED"
            self._log(f"{who}{r['label']} {ok} ({res})", "success" if r["accepted"] else "error")
        elif r.get("confirmed"):
            # The reply was lost on the radio, but the drone's own state
            # shows the command took effect.
            self._log(f"{who}{r['label']} done - reply lost on the radio, the drone's state "
                      "confirms it", "success")
        elif r["accepted"]:
            n = r.get("sends", 1)
            again = (" (sent twice: first reply lost)" if n == 2 else
                     f" (sent {n} times: earlier tries lost)" if n > 2 else "")
            self._log(f"{who}{r['label']} accepted{again}", "success")
        elif res == "TIMEOUT_NO_ACK":
            sends = r.get("sends", 1)
            self._log(f"{who}{r['label']} FAILED - no reply after {sends} "
                      f"attempt{'s' if sends > 1 else ''}, and the drone's state shows it did not "
                      "happen. Check the link, then send again.", "error")
        elif res in ("FAILED", "DENIED", "TEMPORARILY_REJECTED", "UNSUPPORTED") or str(res).startswith("GUIDED "):
            why = f": {r['reason']}" if r.get("reason") else ""
            self._log(f"{who}{r['label']} refused by the drone ({res}){why}", "error")
        else:
            self._log(f"{who}{r['label']} FAILED ({res})", "error")

    def _on_event(self, e):
        sev = {"vehicle": "info", "notice": "notice"}.get(e["severity"], e["severity"])
        who = f"D{e['sysid']}: " if e["sysid"] is not None and e["severity"] == "vehicle" else ""
        self._log(who + e["text"], sev)

    # ========================================================== flight log
    # Real flights need a record without anyone remembering to copy the
    # log: from the first arm, the whole event log of the session (with
    # what happened before the arm) and the fleet's telemetry once a second
    # are written to the same folder as the main screen's flight logs
    # (~/gcs_flight_logs, or GCS_LOG_DIR). The files close once no drone
    # has been armed for FLIGHT_LOG_IDLE_S; the next arm starts new ones.
    _FLOG_FIELDS = ["time", "drone", "link", "mode", "armed", "lat", "lon", "alt_rel_m",
                    "alt_amsl_m", "gs_ms", "climb_ms", "batt_v", "batt_pct", "cell_v",
                    "gps_fix", "sats", "hdop", "ekf_ok", "throttle"]

    def _flight_log_tick(self, vs):
        now = time.time()
        armed = any(v.get("armed") for v in vs)
        if armed:
            self._flog_armed_t = now
        if self._flog is None and armed:
            self._flight_log_open(vs)
        elif self._flog and not armed and now - self._flog_armed_t > FLIGHT_LOG_IDLE_S:
            self._flight_log_close()
        if self._flog and now - self._flog_row_t >= 1.0:
            self._flog_row_t = now
            stamp = datetime.now().strftime("%H:%M:%S")
            w = self._flog[2]
            try:
                for v in vs:
                    cell, _ = cell_volts(v)
                    w.writerow([stamp, v["sysid"], v["link_state"], v.get("mode"), int(bool(v.get("armed"))),
                                v.get("lat"), v.get("lon"), _r(v.get("alt_rel")), _r(v.get("alt_amsl")),
                                _r(v.get("gs")), _r(v.get("climb")), _r(v.get("batt_v"), 2),
                                v.get("batt_pct"), _r(cell, 2), v.get("gps_fix"), v.get("sats"),
                                _r(v.get("hdop")), v.get("ekf_ok"), v.get("throttle")])
                self._flog[1].flush()
            except (OSError, ValueError):
                pass

    def _flight_log_open(self, vs):
        stem = datetime.now().strftime("swarm_%Y%m%d_%H%M%S")
        try:
            LOG_DIR.mkdir(parents=True, exist_ok=True)
            ev = open(LOG_DIR / f"{stem}_events.log", "w", encoding="utf-8")
            tel = open(LOG_DIR / f"{stem}_telemetry.csv", "w", newline="", encoding="utf-8")
        except OSError as e:
            self._flog = False         # do not retry every 200 ms
            self._log(f"Flight log could not be saved in {LOG_DIR}: {e}", "error")
            return
        ev.write(f"HIT GCS swarm flight log, {datetime.now():%Y-%m-%d %H:%M:%S}\n"
                 f"Links: {', '.join(l['connection'] for l in self.snap.get('links', []))}\n"
                 f"Drones: {', '.join(str(v['sysid']) for v in vs)}\n\n")
        ev.write("\n".join(self._log_history) + "\n")
        ev.flush()
        w = csv.writer(tel)
        w.writerow(self._FLOG_FIELDS)
        self._flog = (ev, tel, w, LOG_DIR / stem)
        self._log(f"Flight log: saving to {LOG_DIR / stem}_events.log and _telemetry.csv", "info")

    def _flight_log_close(self):
        if not self._flog:
            self._flog = None
            return
        path = self._flog[3]
        self._log(f"Flight log saved: {path}_events.log", "success")
        for f in self._flog[:2]:
            try:
                f.close()
            except OSError:
                pass
        self._flog = None

    # ================================================================ misc
    def _log(self, text, sev="info"):
        line = f"{time.strftime('%H:%M:%S')} {text}"
        self._log_history.append(line)
        if len(self._log_history) > 20000:
            del self._log_history[:5000]
        if self._flog:
            try:
                self._flog[0].write(line + "\n")
                self._flog[0].flush()
            except OSError:
                pass
        col = {"error": "#FF8A80", "warning": "#E8892B", "success": "#4FBF72",
               "notice": "#D4B02E"}.get(sev, self.g.TEXT)
        self.log.appendHtml(f"<span style='color:#8C857E'>{time.strftime('%H:%M:%S')}</span> "
                            f"<span style='color:{col}'>{html.escape(text)}</span>")
        if sev in ("error", "warning", "success", "notice"):
            self.main_app.log_message("Swarm: " + text, sev)

    def _js(self, code):
        if self.map_ready:
            self.map_view.page().runJavaScript(code)

    def _on_map_loaded(self, ok):
        self.map_ready = ok
        self._art_sent = set()             # a (re)loaded page holds no artwork yet
        if ok:
            self.map_view.page().runJavaScript(SWARM_JS)

    def _send_art(self, vs):
        """Give the map the drone drawing in each copter's colour, once per
        colour per page load (each copy is a few hundred kB)."""
        for v in vs:
            color = self.colors.get(v["sysid"])
            if v.get("interface") != "copter" or not color or color in self._art_sent:
                continue
            self.map_view.page().runJavaScript(
                f"window.swarm && swarm.art({json.dumps(color)}, {json.dumps(art_uri(color))});")
            self._art_sent.add(color)

    def closeEvent(self, event):
        if self._force_close:
            cams = getattr(self, "_cams_window", None)
            if cams is not None:
                cams.shutdown()
            self._flight_log_close()
            self.thread.stop()
            event.accept()
            return
        # Hide only: the fleet stays connected and supervised.
        event.ignore()
        self.hide()
        self.g._refresh_main_tabs(self.main_app)

    def showEvent(self, event):
        super().showEvent(event)
        if not self._sized:
            self._sized = True
            QTimer.singleShot(0, self._fit_panels)
        self.g._refresh_main_tabs(self.main_app)

    def shutdown(self):
        self._force_close = True
        self.close()
