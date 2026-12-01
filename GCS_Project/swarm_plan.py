"""Swarm missions on the Plan screen: one mission per drone.

The Swarm is for COPTERS ONLY: a VTOL on a swarm link gets no chip here, and
a swarm mission may not carry VTOL-only items (VTOL_TAKEOFF / VTOL_LAND).

When the Swarm window has drones, the Plan screen shows a "Mission for" bar:
one chip per drone (in its Swarm colour) plus "This vehicle" for the header
connection. Clicking a chip loads that drone's mission into the ordinary
table and map; the other drones' routes stay on the map, faint, in their
own colours. Write / Read / Clear on Vehicle then act on the selected drone
through the Swarm window's link, and "Upload all" writes every drone's
mission one after another.

Automatic spacing ("auto adjust horizontal and vertical distance"):
  * Height layers   every drone's mission on its own height, base + n x step,
                    the step never under the vertical separation limit;
  * Copy route      the selected route copied to the other drones, each
                    shifted sideways (by at least 1.5 x the horizontal limit)
                    and on its own height layer;
  * Check spacing   every pair of routes (take-off climbs included) checked
                    for places closer than the Swarm window's horizontal AND
                    vertical limits; run before every upload, with a one-
                    click fix (height layers).

The geometry below is plain Python with no Qt, so it can be tested alone.
"""
import copy
import json
import math

from PyQt6.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt6.QtWidgets import (QHBoxLayout, QLabel, QMessageBox, QPushButton,
                             QSizePolicy, QVBoxLayout, QWidget)

import backend_link  # noqa: F401  (puts GCS/ on sys.path)
from swarm_engine import is_flying
from drone_art import art_uris

CMD_WAYPOINT, CMD_LOITER_UNLIM, CMD_LOITER_TURNS, CMD_LOITER_TIME = 16, 17, 18, 19
CMD_RTL, CMD_LAND, CMD_TAKEOFF, CMD_LOITER_TO_ALT = 20, 21, 22, 31
CMD_SPLINE, CMD_VTOL_TAKEOFF, CMD_VTOL_LAND, CMD_PAYLOAD_PLACE = 82, 84, 85, 94
FRAME_REL = 3
TAKEOFFS = {CMD_TAKEOFF, CMD_VTOL_TAKEOFF}
# Items whose altitude is a flying height: these move with a height layer.
LAYER_CMDS = {CMD_WAYPOINT, CMD_LOITER_UNLIM, CMD_LOITER_TURNS, CMD_LOITER_TIME,
              CMD_TAKEOFF, CMD_LOITER_TO_ALT, CMD_SPLINE, CMD_VTOL_TAKEOFF}
# Items the aircraft flies to (a point on its route).
ROUTE_CMDS = {CMD_WAYPOINT, CMD_LOITER_UNLIM, CMD_LOITER_TURNS, CMD_LOITER_TIME,
              CMD_LOITER_TO_ALT, CMD_SPLINE, CMD_LAND, CMD_VTOL_LAND, CMD_PAYLOAD_PLACE}
LANDS = {CMD_LAND, CMD_VTOL_LAND}


# ======================================================== geometry (no Qt)
def _has_pos(wp):
    return abs(float(wp.get("lat") or 0)) > 1e-7 or abs(float(wp.get("lon") or 0)) > 1e-7


def _cmd(wp):
    return int(wp.get("command", CMD_WAYPOINT))


class Local:
    """Flat east/north metres around a reference point (fine over a few km)."""

    def __init__(self, lat, lon):
        self.lat0, self.lon0 = lat, lon
        self.k = 111320.0 * math.cos(math.radians(lat))

    def en(self, lat, lon):
        return ((lon - self.lon0) * self.k, (lat - self.lat0) * 111320.0)

    def ll(self, e, n):
        return (self.lat0 + n / 111320.0, self.lon0 + e / self.k)


def layer_alts(sysids, base, step):
    """Height layer per drone, in system-ID order."""
    return {s: base + i * step for i, s in enumerate(sorted(sysids))}


def cruise_alt(wps):
    """The height a mission flies at: its first takeoff or route item."""
    for wp in wps:
        c = _cmd(wp)
        if c in TAKEOFFS or (c in LAYER_CMDS and _has_pos(wp)):
            return float(wp.get("alt") or 0)
    return None


def shift_to_layer(wps, layer):
    """Move a mission to a height layer, keeping its height profile: every
    flying height moves by the same amount. Landing and RTL items are left
    alone. Returns (new list, metres moved)."""
    ref = cruise_alt(wps)
    out = copy.deepcopy(wps)
    if ref is None:
        return out, 0.0
    delta = layer - ref
    for wp in out:
        if _cmd(wp) in LAYER_CMDS:
            wp["alt"] = round(max(2.0, float(wp.get("alt") or 0) + delta), 2)
    return out, delta


def ensure_takeoff(wps, alt):
    """A copter starts AUTO from the ground only with a TAKEOFF first. Adds
    one (climb in place to `alt`) when missing. Returns (list, added?)."""
    for wp in wps:
        if _cmd(wp) in TAKEOFFS:
            return copy.deepcopy(wps), False
        if _has_pos(wp) or _cmd(wp) in ROUTE_CMDS:
            break
    take = {"lat": 0.0, "lon": 0.0, "alt": float(alt), "command": CMD_TAKEOFF,
            "frame": FRAME_REL, "param1": 0.0, "param2": 0.0, "param3": 0.0, "param4": 0.0}
    return [take] + copy.deepcopy(wps), True


def copy_route(src_wps, k, spacing, layer):
    """The route shifted sideways by k x spacing (right of the direction of
    travel for k > 0) and moved to a height layer."""
    pts = [wp for wp in src_wps if _has_pos(wp)]
    out = copy.deepcopy(src_wps)
    if pts:
        loc = Local(float(pts[0]["lat"]), float(pts[0]["lon"]))
        e1, n1 = loc.en(float(pts[-1]["lat"]), float(pts[-1]["lon"]))
        if math.hypot(e1, n1) < 1:            # a loop: use the longest leg instead
            best = (0, 0, 0)
            for a, b in zip(pts, pts[1:]):
                ea, na = loc.en(float(a["lat"]), float(a["lon"]))
                eb, nb = loc.en(float(b["lat"]), float(b["lon"]))
                d = math.hypot(eb - ea, nb - na)
                if d > best[0]:
                    best = (d, eb - ea, nb - na)
            e1, n1 = best[1], best[2]
        d = math.hypot(e1, n1)
        ue, un = (e1 / d, n1 / d) if d > 0 else (0.0, 1.0)
        re_, rn = un, -ue                      # right of travel
        for wp in out:
            if _has_pos(wp):
                e, n = loc.en(float(wp["lat"]), float(wp["lon"]))
                lat, lon = loc.ll(e + re_ * k * spacing, n + rn * k * spacing)
                wp["lat"], wp["lon"] = round(lat, 7), round(lon, 7)
    out, _ = shift_to_layer(out, layer)
    return out


def route_3d(wps, home, loc):
    """Where a drone will be: a polyline of (east, north, alt) points from
    its take-off spot, through every positioned route item, to its landing.
    A takeoff climbs at home; a waypoint without a position is skipped."""
    pts = []
    if home is not None:
        he, hn = loc.en(home[0], home[1])
        pts.append((he, hn, 0.0))
    for wp in wps:
        c = _cmd(wp)
        alt = float(wp.get("alt") or 0)
        if c in TAKEOFFS:
            if pts:
                pts.append((pts[-1][0], pts[-1][1], alt))
            if _has_pos(wp):
                e, n = loc.en(float(wp["lat"]), float(wp["lon"]))
                pts.append((e, n, alt))
            continue
        if c not in ROUTE_CMDS:
            continue
        if _has_pos(wp):
            e, n = loc.en(float(wp["lat"]), float(wp["lon"]))
        elif pts:
            e, n = pts[-1][0], pts[-1][1]
        else:
            continue
        if c in LANDS:
            if pts:
                pts.append((e, n, pts[-1][2]))
            pts.append((e, n, 0.0))
        else:
            if pts and pts[-1][2] == 0.0:
                # Still on the ground: a copter climbs straight up first (the
                # takeoff the GCS adds), it does not fly a slope from its
                # take-off spot.
                pts.append((pts[-1][0], pts[-1][1], alt))
            pts.append((e, n, alt))
    return pts


def _seg_dist(p1, p2, q1, q2):
    """Shortest horizontal distance between segments p1p2 and q1q2, and the
    point on p1p2 where it happens."""
    def pt_seg(p, a, b):
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
        x, y = ax + t * dx, ay + t * dy
        return math.hypot(p[0] - x, p[1] - y), (x, y)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    a, b, c, d = p1[:2], p2[:2], q1[:2], q2[:2]
    d1, d2, d3, d4 = cross(c, d, a), cross(c, d, b), cross(a, b, c), cross(a, b, d)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 != d2 and d3 != d4:
        t = d1 / (d1 - d2)
        return 0.0, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
    best = min(pt_seg(c, a, b), pt_seg(d, a, b), (pt_seg(a, c, d)[0], a), (pt_seg(b, c, d)[0], b),
               key=lambda r: r[0])
    return best


def check_spacing(missions, homes, min_h, min_v):
    """Every place two drones' routes come closer than BOTH limits.

    missions: {sysid: waypoints}; homes: {sysid: (lat, lon)} (take-off
    spots, may be missing). Routes are compared as paths, not in time: two
    routes that cross at the same height are reported even if the drones
    might pass that point at different moments. Returns a list of
    {"a", "b", "h", "v", "lat", "lon", "takeoff"}, closest first, at most
    one per pair."""
    anchor = None
    for s in sorted(missions):
        for wp in missions[s]:
            if _has_pos(wp):
                anchor = (float(wp["lat"]), float(wp["lon"]))
                break
        if anchor:
            break
    if anchor is None:
        anchor = next(iter(homes.values()), None)
    if anchor is None:
        return []
    loc = Local(*anchor)
    routes = {s: route_3d(w, homes.get(s), loc) for s, w in missions.items() if w}
    out = []
    ids = sorted(routes)
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            worst = None
            ra, rb = routes[a], routes[b]
            for p1, p2 in zip(ra, ra[1:]):
                for q1, q2 in zip(rb, rb[1:]):
                    h, where = _seg_dist(p1, p2, q1, q2)
                    if h >= min_h:
                        continue
                    lo_a, hi_a = sorted((p1[2], p2[2]))
                    lo_b, hi_b = sorted((q1[2], q2[2]))
                    v = max(0.0, max(lo_a, lo_b) - min(hi_a, hi_b))
                    if v >= min_v:
                        continue
                    takeoff = (p1[2] == 0.0 or q1[2] == 0.0 or p2[2] == 0.0 or q2[2] == 0.0)
                    score = h + v
                    if worst is None or score < worst[0]:
                        lat, lon = loc.ll(*where)
                        worst = (score, {"a": a, "b": b, "h": round(h, 1), "v": round(v, 1),
                                         "lat": lat, "lon": lon, "takeoff": takeoff})
            if worst:
                out.append(worst[1])
    return sorted(out, key=lambda c: c["h"] + c["v"])


def describe(conflicts):
    lines = []
    for c in conflicts:
        where = ("near their take-off / landing spots" if c["takeoff"] else "where their routes meet")
        lines.append(f"Drone {c['a']} and drone {c['b']}: {c['h']:.0f} m apart sideways and "
                     f"{c['v']:.0f} m in height, {where}")
    return lines


# ================================================================ Qt parts
class MissionJob(QThread):
    """Runs mission transfers one drone after another, off the GUI thread."""
    progress = pyqtSignal(int, int, int)          # sysid, done, total
    finished_one = pyqtSignal(int, str, dict)     # sysid, action, result

    def __init__(self, engine, tasks):
        super().__init__()
        self.engine, self.tasks = engine, tasks   # [(sysid, action, waypoints)]

    def run(self):
        for sysid, action, wps in self.tasks:
            try:
                if action == "upload":
                    r = self.engine.mission_upload(
                        sysid, wps, on_progress=lambda d, t, s=sysid: self.progress.emit(s, d, t))
                elif action == "download":
                    r = self.engine.mission_download(
                        sysid, on_progress=lambda d, t, s=sysid: self.progress.emit(s, d, t))
                else:
                    r = self.engine.mission_clear(sysid)
            except Exception as e:                 # link closed, drone gone, ...
                r = {"accepted": False, "result": str(e)}
            self.finished_one.emit(sysid, action, r)


OVERLAY_JS = """
(function () {
  if (window.swarmPlan) return;
  var layers = [], drones = {}, ART = {};
  window.__wpColor = null;
  // Waypoint markers in the selected drone's colour (red for this vehicle).
  makeIcon = function (index) {
    var c = window.__wpColor || '#A81818';
    return L.divIcon({
      html: '<div style="background:' + c + ';color:white;border-radius:50%;width:22px;height:22px;' +
            'display:flex;align-items:center;justify-content:center;font-size:11px;font-weight:bold;' +
            'border:2px solid white;">' + index + '</div>',
      className: '', iconSize: [22, 22], iconAnchor: [11, 11]});
  };
  function clear() { layers.forEach(function (l) { map.removeLayer(l); }); layers = []; }
  window.swarmPlan = {
    art: function (color, still, spin) { ART[color] = {still: still, spin: spin}; },
    routes: function (list, activeColor) {
      clear();
      window.__wpColor = activeColor;
      waypointLine.setStyle({color: activeColor || '#D4B02E'});
      list.forEach(function (r) {
        var ll = r.pts.map(function (p) { return [p[0], p[1]]; });
        var pl = L.polyline(ll, {color: r.color, weight: 2.5, opacity: 0.6, dashArray: '6,5',
                                 interactive: false}).addTo(map);
        layers.push(pl);
        r.pts.forEach(function (p, i) {
          var c = L.circleMarker([p[0], p[1]], {radius: 4, color: r.color, weight: 1,
                                 fillColor: r.color, fillOpacity: 0.8}).addTo(map);
          c.bindTooltip(r.label + ' wp ' + p[3] + ' · ' + p[2] + ' m', {direction: 'top'});
          layers.push(c);
        });
      });
    },
    drones: function (list) {
      var seen = {};
      list.forEach(function (d) {
        seen[d.id] = true;
        // The team's quadcopter drawing with its body in the drone's colour
        // (drone_art.py, sent once per colour as swarmPlan.art), turned to
        // the heading, over its label. Propellers spin from take-off until
        // the drone has landed.
        var a = ART[d.color];
        var base = (typeof droneGlyphSrc === 'function') ? droneGlyphSrc() : '';
        var src = a ? (d.spin ? a.spin : a.still)
                    : base.slice(0, base.lastIndexOf('/') + 1) + (d.spin ? 'copter_spin.svg' : 'copter.svg');
        var key = d.color + (d.spin ? '/spin' : '') + (a ? '/art' : '');
        if (!drones[d.id] || drones[d.id]._swKey !== key) {
          // The heading arrow sits just ahead of the nose and turns with it.
          var html = '<div class="sp-rot" style="position:absolute;left:0;top:0;width:46px;height:46px;' +
                     'transform:rotate(' + (d.hdg || 0) + 'deg);"><img src="' + src + '" width="36" height="36" ' +
                     'style="position:absolute;left:5px;top:5px;width:36px;height:36px;' +
                     'filter:drop-shadow(0 0 1.5px rgba(0,0,0,0.85));"/>' +
                     '<svg viewBox="0 0 46 46" width="46" height="46" style="position:absolute;left:0;top:0;">' +
                     '<path d="M23 0 L29 8 L17 8 Z" fill="' + d.color + '" stroke="#12100F" stroke-width="1.2" ' +
                     'stroke-linejoin="round"/></svg></div>' +
                     '<div style="position:absolute;left:4px;top:43px;width:38px;text-align:center;">' +
                     '<span style="background:' + d.color + ';color:#12100F;border-radius:9px;padding:0 6px;' +
                     'font:bold 11px sans-serif;border:2px solid #12100F;white-space:nowrap;">D' + d.id + '</span></div>';
          var icon = L.divIcon({html: html, className: '', iconSize: [46, 60], iconAnchor: [23, 23]});
          if (drones[d.id]) map.removeLayer(drones[d.id]);
          drones[d.id] = L.marker([d.lat, d.lon], {icon: icon, interactive: false,
                                                   zIndexOffset: 3000}).addTo(map);
          drones[d.id]._swKey = key;
        } else {
          drones[d.id].setLatLng([d.lat, d.lon]);
        }
        var el = drones[d.id].getElement();
        var r = el && el.querySelector('.sp-rot');
        if (r) r.style.transform = 'rotate(' + (d.hdg || 0) + 'deg)';
      });
      Object.keys(drones).forEach(function (id) {
        if (!seen[id]) { map.removeLayer(drones[id]); delete drones[id]; }
      });
    },
    fit: function (pts) {
      if (pts.length) map.fitBounds(L.latLngBounds(pts).pad(0.25), {maxZoom: 18});
    }
  };
})();
"""


class SwarmPlanBar(QWidget):
    """The 'Mission for' bar on the Plan screen. Owns one mission per drone;
    the drone being edited lives in the Plan screen's own `waypoints`."""

    def __init__(self, plan):
        super().__init__()
        import sys
        self.plan = plan
        self.g = sys.modules[type(plan).__module__]
        self.active = None              # None = "This vehicle" (header link)
        self.missions = {}              # sysid -> waypoints (not the active one)
        self.uploaded = {}              # sysid -> waypoints as last written / read
        self.colors = {}
        self.state = {}                 # sysid -> "uploading 3/12" etc. while busy
        self._vehicle_wps = []          # the header vehicle's plan while a drone is shown
        self._job = None
        self._overlay_key = None
        self._art_sent = set()          # colours whose drone drawing the overlay holds
        self._fitted = False
        self._build()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(1000)
        self.hide()

    # ------------------------------------------------------------ building
    def _build(self):
        g = self.g
        self.setObjectName("swarmPlanBar")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet(f"#swarmPlanBar {{ background: transparent; }}")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(3)
        row = QHBoxLayout()
        row.setSpacing(5)
        t = QLabel("MISSION FOR")
        t.setStyleSheet(f"color:{g.HIT_RED}; font-size:10px; font-weight:bold; letter-spacing:1px;")
        row.addWidget(t)
        self.chips_lay = QHBoxLayout()
        self.chips_lay.setSpacing(4)
        row.addLayout(self.chips_lay)
        self.chips = {}
        self.vehicle_chip = self._chip("This vehicle", None, "#9A938C")
        self.chips_lay.addWidget(self.vehicle_chip)
        row.addStretch()
        self.not_swarm = QLabel("")
        self.not_swarm.setStyleSheet(f"color:{g.INTERFACE_WARN}; font-size:10px;")
        self.not_swarm.setToolTip("The Swarm is for copters only. Plan a VTOL's mission with "
                                  "'This vehicle' on its own connection.")
        row.addWidget(self.not_swarm)
        lay.addLayout(row)
        # Tools on their own row, under the chips: on a narrow window the
        # chips would otherwise be squeezed until their names are cut off.
        row = QHBoxLayout()
        row.setSpacing(5)
        self.info = QLabel("")
        self.info.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:10px;")
        self.info.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        row.addWidget(self.info, stretch=1)
        self.btn_copy = self._tool("Copy route to others", self.copy_to_others,
                                   "Copy this drone's route to the other drones: each shifted sideways "
                                   "by at least 1.5 x the horizontal limit, on its own height")
        self.btn_layers = self._tool("Height layers", self.apply_layers,
                                     "Put every drone's mission on its own height: base + step per drone "
                                     "(Swarm window: Takeoff height and step, never under the vertical limit)")
        self.btn_check = self._tool("Check spacing", self.show_check,
                                    "Find places where two drones' routes come closer than the Swarm "
                                    "window's horizontal AND vertical limits")
        self.btn_all = self._tool("Upload all", self.upload_all,
                                  "Write every drone's mission, one after another", gold=True)
        for b in (self.btn_copy, self.btn_layers, self.btn_check, self.btn_all):
            row.addWidget(b)
        lay.addLayout(row)

    def _chip(self, text, sysid, color):
        b = QPushButton(text)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        b.setFixedHeight(22)
        b.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Fixed)
        b.clicked.connect(lambda _=False, s=sysid: self.select(s))
        b._color = color
        return b

    def _tool(self, text, slot, tip, gold=False):
        g = self.g
        b = QPushButton(text)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        b.setFixedHeight(22)
        b.setToolTip(tip)
        edge = g.HIT_GOLD if gold else g.PANEL_EDGE
        b.setStyleSheet(f"QPushButton {{ background:transparent; color:{g.HIT_GOLD if gold else g.TEXT};"
                        f" border:1px solid {edge}; border-radius:4px; padding:0 8px; font-size:11px; }}"
                        f"QPushButton:hover {{ background:{g.PANEL_EDGE}; }}"
                        f"QPushButton:disabled {{ color:#5E5853; border-color:#3A302E; }}")
        b.clicked.connect(lambda _=False: slot())
        return b

    def _style_chip(self, b, active, mark):
        g = self.g
        c = b._color
        bg = c if active else "transparent"
        fg = "#12100F" if active else g.TEXT
        b.setStyleSheet(f"QPushButton {{ background:{bg}; color:{fg}; border:1px solid {c};"
                        f" border-radius:11px; padding:0 9px; font-size:11px; font-weight:bold; }}"
                        f"QPushButton:hover {{ border:2px solid {c}; }}")
        base = b.text().split("  ")[0]
        text = f"{base}  {mark}" if mark else base
        b.setText(text)
        b.ensurePolished()
        b.setMinimumWidth(b.fontMetrics().horizontalAdvance(text) + 26)   # never clipped

    # ------------------------------------------------------------- swarm
    def swarm(self):
        return getattr(self.plan.main_app, "_swarm_window", None)

    def engine(self):
        sw = self.swarm()
        return sw.thread.engine if sw is not None else None

    def vehicles(self):
        """The swarm's copters. Anything else on a swarm link is not planned here."""
        sw = self.swarm()
        return {v["sysid"]: v for v in (sw.snap["vehicles"] if sw is not None else [])
                if v.get("interface") == "copter"}

    def excluded(self):
        """Drones on a swarm link that are not copters."""
        sw = self.swarm()
        return [v for v in (sw.snap["vehicles"] if sw is not None else [])
                if v.get("interface") != "copter"]

    def limits(self):
        sw = self.swarm()
        if sw is None:
            return 10.0, 3.0, 20.0, 5.0
        min_h, min_v = sw.min_h.value(), sw.min_v.value()
        step = max(sw.takeoff_step.value(), min_v + 1.0)
        return min_h, min_v, sw.takeoff_alt.value(), step

    def homes(self):
        out = {}
        for s, v in self.vehicles().items():
            if v.get("home"):
                out[s] = (v["home"][0], v["home"][1])
            elif v.get("lat") is not None and abs(v["lat"]) > 1e-6:
                out[s] = (v["lat"], v["lon"])
        return out

    def mission(self, sysid):
        if sysid == self.active:
            return self.plan.waypoints
        return self.missions.get(sysid, [])

    def set_mission(self, sysid, wps):
        if sysid == self.active:
            self.plan.waypoints = wps
            self.plan._selected_row = None
            self.plan._refresh_wp_table()
            self.plan._redraw_markers()
        else:
            self.missions[sysid] = wps
        self._overlay_key = None

    def all_missions(self):
        ids = set(self.missions) | set(self.vehicles())
        if self.active is not None:
            ids.add(self.active)
        return {s: self.mission(s) for s in sorted(ids) if self.mission(s)}

    def default_alt(self):
        """Height for a new waypoint: the selected drone's height layer."""
        if self.active is None:
            return 20.0
        _, _, base, step = self.limits()
        ids = sorted(set(self.vehicles()) | set(self.missions) | {self.active})
        return base + ids.index(self.active) * step

    # ----------------------------------------------------------- refresh
    def refresh(self):
        sw = self.swarm()
        vs = self.vehicles()
        if not vs and self.active is None:
            if self.isVisible():
                self.hide()
            return
        if not self.isVisible():
            self.show()
            self.plan._place_panel()
        if sw is not None:
            self.colors = dict(sw.colors)
        ex = self.excluded()
        self.not_swarm.setText(
            "Not in the swarm (copters only): " +
            ", ".join(f"drone {v['sysid']} ({ {'plane': 'VTOL / plane', 'vtol': 'VTOL'}.get(v.get('family'), v.get('family') or '?')})"
                      for v in ex) if ex else "")
        for s in sorted(set(vs) | set(self.missions) | ({self.active} - {None})):
            if s not in self.chips:
                b = self._chip(f"Drone {s}", s, self.colors.get(s, "#9A938C"))
                self.chips[s] = b
                pos = sorted(self.chips).index(s) + 1
                self.chips_lay.insertWidget(pos, b)
            self.chips[s]._color = self.colors.get(s, self.chips[s]._color)
        self._style_chip(self.vehicle_chip, self.active is None, "")
        for s, b in self.chips.items():
            self._style_chip(b, s == self.active, self._mark(s, vs))
        busy = self._job is not None
        for b in (self.btn_copy, self.btn_layers, self.btn_check, self.btn_all):
            b.setEnabled(not busy)
        self.btn_copy.setEnabled(not busy and self.active is not None and bool(self.plan.waypoints))
        self._draw_overlay(vs)

    def _mark(self, s, vs):
        if s in self.state:
            return self.state[s]
        wps = self.mission(s)
        if s not in vs:
            return "offline"
        if not wps:
            return "–"
        if self._same(wps, self.uploaded.get(s)):
            return "✓"
        return "●"

    @staticmethod
    def _same(a, b):
        if b is None or len(a) != len(b):
            return False
        for x, y in zip(a, b):
            if int(x.get("command", 16)) != int(y.get("command", 16)):
                return False
            for k in ("lat", "lon"):
                if abs(float(x.get(k) or 0) - float(y.get(k) or 0)) > 2e-7:
                    return False
            if abs(float(x.get("alt") or 0) - float(y.get("alt") or 0)) > 0.05:
                return False
        return True

    def _draw_overlay(self, vs):
        if not self.plan.map_ready:
            return
        page = self.plan.map_view.page()
        routes = []
        for s in sorted(set(self.missions) | set(vs)):
            if s == self.active:
                continue
            wps = self.mission(s)
            pts = [[round(float(w["lat"]), 7), round(float(w["lon"]), 7), round(float(w.get("alt") or 0)), i + 1]
                   for i, w in enumerate(wps) if _has_pos(w)]
            if pts:
                routes.append({"label": f"D{s}", "color": self.colors.get(s, "#9A938C"), "pts": pts})
        active_color = self.colors.get(self.active) if self.active is not None else None
        key = json.dumps([routes, active_color])
        if self._overlay_key is None:
            self._art_sent = set()         # a fresh (or reloaded) overlay holds no artwork
        if key != self._overlay_key:
            self._overlay_key = key
            page.runJavaScript(OVERLAY_JS)
            page.runJavaScript(f"window.swarmPlan && swarmPlan.routes({json.dumps(routes)}, "
                               f"{json.dumps(active_color)});")
            # Colour change of the active markers needs a redraw.
            self.plan._redraw_markers()
        pos = [{"id": s, "lat": v["lat"], "lon": v["lon"], "color": self.colors.get(s, "#9A938C"),
                "hdg": round(v.get("heading") or 0, 1), "spin": is_flying(v)}
               for s, v in vs.items() if v.get("lat") is not None and abs(v["lat"]) > 1e-6]
        for p in pos:                      # the drone drawing in each colour, once per page
            if p["color"] not in self._art_sent:
                still, spin = art_uris(p["color"])
                page.runJavaScript(f"window.swarmPlan && swarmPlan.art({json.dumps(p['color'])}, "
                                   f"{json.dumps(still)}, {json.dumps(spin)});")
                self._art_sent.add(p["color"])
        page.runJavaScript(f"window.swarmPlan && swarmPlan.drones({json.dumps(pos)});")
        if not self._fitted and pos and not self.plan.waypoints:
            self._fitted = True
            page.runJavaScript(f"window.swarmPlan && swarmPlan.fit({json.dumps([[p['lat'], p['lon']] for p in pos])});")

    def on_map_loaded(self):
        self._overlay_key = None
        self.refresh()

    # ------------------------------------------------------------ select
    def select(self, sysid):
        if sysid == self.active:
            return
        cur = list(self.plan.waypoints)
        if self.active is None:
            self._vehicle_wps = cur
        else:
            self.missions[self.active] = cur
        self.active = sysid
        new = list(self._vehicle_wps) if sysid is None else list(self.missions.pop(sysid, []))
        self.plan.waypoints = new
        self.plan._selected_row = None
        self._overlay_key = None
        self.refresh()                  # sets the marker colour before the redraw
        self.plan._refresh_wp_table()
        self.plan._redraw_markers()
        if sysid is None:
            self.plan.status_label.setText("Editing the mission for the vehicle on the header connection")
        else:
            self.plan.status_label.setText(
                f"Editing drone {sysid}'s mission. Click the map to add waypoints "
                f"(new ones at {self.default_alt():g} m, its height layer). Write sends it to drone {sysid}.")

    # ------------------------------------------------------- auto spacing
    def apply_layers(self, quiet=False):
        missions = self.all_missions()
        if not missions:
            self._say("No drone missions yet")
            return []
        _, _, base, step = self.limits()
        lay = layer_alts(missions, base, step)
        changed = []
        for s, wps in missions.items():
            new, delta = shift_to_layer(wps, lay[s])
            if abs(delta) > 0.05:
                changed.append(f"drone {s} -> {lay[s]:g} m")
                self.set_mission(s, new)
        msg = ("Height layers: " + ", ".join(changed)) if changed else "Height layers already set"
        self._say(msg)
        self.refresh()
        return changed

    def copy_to_others(self):
        if self.active is None or not self.plan.waypoints:
            self._say("Select a drone with a route first")
            return
        vs = self.vehicles()
        others = [s for s in sorted(set(vs) | set(self.missions)) if s != self.active]
        if not others:
            self._say("No other drones to copy to")
            return
        full = [s for s in others if self.mission(s)]
        if full:
            r = QMessageBox.question(
                self.plan, "Copy route",
                "Replace the missions already planned for " +
                ", ".join(f"drone {s}" for s in full) + "?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if r != QMessageBox.StandardButton.Yes:
                return
        min_h, min_v, base, step = self.limits()
        spacing = max(1.5 * min_h, 15.0)
        ids = sorted(set(others) | {self.active})
        lay = layer_alts(ids, base, step)
        src_k = ids.index(self.active)
        src = list(self.plan.waypoints)
        for s in others:
            self.set_mission(s, copy_route(src, ids.index(s) - src_k, spacing, lay[s]))
        new_src, _ = shift_to_layer(src, lay[self.active])
        self.set_mission(self.active, new_src)
        self._say(f"Route copied to {', '.join(f'drone {s}' for s in others)}: {spacing:g} m apart "
                  f"sideways, heights {', '.join(f'{lay[s]:g}' for s in ids)} m")
        self.refresh()

    def check(self):
        min_h, min_v, _, _ = self.limits()
        return check_spacing(self.all_missions(), self.homes(), min_h, min_v)

    def show_check(self):
        min_h, min_v, _, _ = self.limits()
        conflicts = self.check()
        if not conflicts:
            self._say(f"Spacing OK: no two routes closer than {min_h:g} m sideways and {min_v:g} m in height")
            return conflicts
        self._say("Too close: " + "; ".join(describe(conflicts)))
        return conflicts

    def _say(self, text):
        self.info.setText(text)
        self.info.setToolTip(text)
        self.plan.status_label.setText(text)

    # ----------------------------------------------------- before writing
    def _prepare(self, ids):
        """Takeoff + spacing checks before writing these drones. Returns the
        list to write, or None if the operator cancelled."""
        vtol_items = [s for s in ids if any(_cmd(w) in (CMD_VTOL_TAKEOFF, CMD_VTOL_LAND)
                                            for w in self.mission(s))]
        if vtol_items:
            self._say("Not written: " + ", ".join(f"drone {s}" for s in vtol_items) +
                      " has VTOL_TAKEOFF / VTOL_LAND items. The swarm is copters only: use "
                      "TAKEOFF and LAND.")
            return None
        _, _, base, step = self.limits()
        all_ids = sorted(set(self.vehicles()) | set(self.missions) | ({self.active} - {None}))
        lay = layer_alts(all_ids, base, step)
        added = []
        for s in ids:
            wps, did = ensure_takeoff(self.mission(s), lay[s] if cruise_alt(self.mission(s)) is None
                                      else cruise_alt(self.mission(s)))
            if did:
                self.set_mission(s, wps)
                added.append(s)
        if added:
            self._say("Takeoff added at the start of " + ", ".join(f"drone {s}" for s in added) +
                      " (a copter needs one to start AUTO from the ground)")
        conflicts = [c for c in self.check() if c["a"] in ids or c["b"] in ids]
        if conflicts:
            box = QMessageBox(QMessageBox.Icon.Warning, "Drones too close",
                              "These routes come closer than the Swarm window's limits:\n\n" +
                              "\n".join("• " + l for l in describe(conflicts)) +
                              "\n\nHeight layers put every drone on its own height. Routes that meet "
                              "near take-off spots need the drones placed further apart.",
                              parent=self.plan)
            b_fix = box.addButton("Fix with height layers", QMessageBox.ButtonRole.AcceptRole)
            b_any = box.addButton("Write anyway", QMessageBox.ButtonRole.DestructiveRole)
            box.addButton(QMessageBox.StandardButton.Cancel)
            box.exec()
            if box.clickedButton() is b_fix:
                self.apply_layers()
                left = [c for c in self.check() if c["a"] in ids or c["b"] in ids]
                if left:
                    self._say("Still too close after height layers: " + "; ".join(describe(left)))
                    return None
            elif box.clickedButton() is not b_any:
                return None
        return ids

    # ------------------------------------------------------ write / read
    def _start(self, tasks, label):
        eng = self.engine()
        if eng is None:
            self._say("The Swarm window is not open")
            return False
        if self._job is not None:
            self._say("A mission transfer is already running")
            return False
        self._job = MissionJob(eng, tasks)
        self._job.progress.connect(self._on_progress)
        self._job.finished_one.connect(self._on_done)
        self._job.finished.connect(self._job_finished)
        self._pending = [t[0] for t in tasks]
        for s in self._pending:
            self.state[s] = "waiting"
        self._label = label
        self._job.start()
        self.refresh()
        return True

    def _live(self, s):
        v = self.vehicles().get(s)
        if v is None:
            return "not connected"
        if v["link_state"] in ("lost", "conflict"):
            return {"lost": "link lost", "conflict": "duplicate system ID"}[v["link_state"]]
        return None

    def write_active(self):
        s = self.active
        if not self.plan.waypoints:
            self._say("Add at least one waypoint first")
            return
        why = self._live(s)
        if why:
            self._say(f"Drone {s}: {why} - cannot write")
            return
        if self._prepare([s]) is None:
            return
        v = self.vehicles()[s]
        warn = "\n\nDrone %d is ARMED: its current mission is replaced in flight." % s if v.get("armed") else ""
        r = QMessageBox.question(self.plan, "Confirm Write",
                                 f"Write {len(self.mission(s))} item(s) to drone {s}?{warn}\n\n"
                                 "This replaces the mission on that drone.",
                                 QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        if r != QMessageBox.StandardButton.Yes:
            return
        self._start([(s, "upload", copy.deepcopy(self.mission(s)))], "Write")

    def upload_all(self):
        missions = self.all_missions()
        ids, skipped = [], []
        for s in sorted(missions):
            why = self._live(s)
            (skipped.append(f"drone {s}: {why}") if why else ids.append(s))
        no_plan = [s for s in self.vehicles() if s not in missions]
        if not ids:
            self._say("No connected drone has a mission to write")
            return
        if self._prepare(ids) is None:
            return
        armed = [s for s in ids if self.vehicles()[s].get("armed")]
        text = "Write these missions, one drone after another?\n\n" + "\n".join(
            f"  • Drone {s}: {len(self.mission(s))} item(s), flying at "
            f"{cruise_alt(self.mission(s)) or 0:g} m" for s in ids)
        if skipped:
            text += "\n\nNot written:\n" + "\n".join("  • " + x for x in skipped)
        if no_plan:
            text += "\n\nNo mission planned for: " + ", ".join(f"drone {s}" for s in sorted(no_plan))
        if armed:
            text += "\n\nARMED, mission replaced in flight: " + ", ".join(f"drone {s}" for s in armed)
        r = QMessageBox.question(self.plan, "Upload all", text,
                                 QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        if r != QMessageBox.StandardButton.Yes:
            return
        self._start([(s, "upload", copy.deepcopy(self.mission(s))) for s in ids], "Upload all")

    def read_active(self):
        s = self.active
        why = self._live(s)
        if why:
            self._say(f"Drone {s}: {why} - cannot read")
            return
        if self.plan.waypoints and not self._same(self.plan.waypoints, self.uploaded.get(s)):
            r = QMessageBox.question(self.plan, "Read mission",
                                     f"Replace drone {s}'s plan on this screen with the mission on the drone?",
                                     QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
            if r != QMessageBox.StandardButton.Yes:
                return
        self._start([(s, "download", None)], "Read")

    def clear_active(self):
        s = self.active
        why = self._live(s)
        if why:
            self._say(f"Drone {s}: {why} - cannot clear")
            return
        r = QMessageBox.question(self.plan, "Confirm Clear on Vehicle",
                                 f"Erase the mission stored on drone {s}?\n\n"
                                 "It will have NO mission left to fly in AUTO.",
                                 QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        if r != QMessageBox.StandardButton.Yes:
            return
        self._start([(s, "clear", None)], "Clear")

    # ------------------------------------------------------- job results
    def _on_progress(self, s, done, total):
        self.state[s] = f"{done}/{total}"
        self._progress_text()
        self.refresh()

    def _progress_text(self):
        parts = []
        for s in self._pending:
            st = self.state.get(s, "")
            parts.append(f"Drone {s} {st}")
        self._say(f"{self._label}: " + " · ".join(parts))

    def _on_done(self, s, action, r):
        sw = self.swarm()
        ok = r.get("accepted")
        why = f": {r['reason']}" if r.get("reason") else ""
        if action == "upload":
            if ok:
                self.uploaded[s] = copy.deepcopy(self.mission(s))
                msg = f"Drone {s}: mission written ({r.get('items', '?')} items)"
            else:
                msg = f"Drone {s}: mission NOT written ({r.get('result')}){why}"
        elif action == "download":
            if ok:
                wps = r["waypoints"]
                self.uploaded[s] = copy.deepcopy(wps)
                self.set_mission(s, copy.deepcopy(wps))
                msg = f"Drone {s}: {len(wps)} item(s) read from the drone" if wps else \
                    f"Drone {s} has no mission stored"
            else:
                msg = f"Drone {s}: mission NOT read ({r.get('result')}){why}"
        else:
            if ok:
                self.uploaded[s] = []
                self.set_mission(s, [])
                msg = f"Drone {s}: mission cleared on the drone"
            else:
                msg = f"Drone {s}: mission NOT cleared ({r.get('result')}){why}"
        self.state[s] = "✓" if ok else "failed"
        self._progress_text()
        if sw is not None:
            sw._log(msg, "success" if ok else "error")
        self.results = getattr(self, "results", [])
        self.results.append((s, action, r))
        self.plan.status_label.setText(msg)

    def _job_finished(self):
        self._job = None
        done = [s for s in self._pending if self.state.get(s) == "✓"]
        failed = [s for s in self._pending if self.state.get(s) == "failed"]
        for s in self._pending:
            self.state.pop(s, None)
        text = f"{self._label}: " + (f"done for {', '.join(f'drone {s}' for s in done)}" if done else "")
        if failed:
            text += ("; " if done else "") + f"FAILED for {', '.join(f'drone {s}' for s in failed)} - send again"
        self._say(text)
        self.refresh()
