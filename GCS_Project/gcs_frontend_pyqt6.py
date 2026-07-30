"""
GCS Mission Planner - Frontend (Approved layout + real Plan/Parameter tabs)
=============================================================================
Heavy Industries Taxila (HIT) themed Ground Control Station, PyQt6.

Layout (approved):
  Header: Logo/title | Connection fields | Connect | Arm
  Tab bar: Map Street/Satellite toggle | Data | Plan | Parameter
  Data tab: Modes | Map (HDOP/Sat + Lat/Lon/Alt/Battery overlays, bottom) | Camera/Horizon
  Plan tab: Click-to-add-waypoint map + editable waypoint table + Upload to Vehicle
  Parameter tab: Live vehicle parameter list (read + edit + set)

REQUIREMENTS:
  python -m pip install PyQt6 PyQt6-WebEngine pymavlink

BEFORE RUNNING (for SITL testing):
  Mission Planner -> SIMULATION -> Multirotor, keep ArduCopter.exe window open.

IMPORTANT: Mission upload and parameter read/write reuse the SAME MAVLink
connection as telemetry (SITL/telemetry radios usually allow only one
client). All outgoing commands are queued into the single background
thread rather than opening a second connection.
"""

import sys
import os
import json
import math
import queue
import time
import functools
import threading
import http.server

from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout, QGridLayout, QFrame, QComboBox,
    QLineEdit, QStackedWidget, QTableWidget, QTableWidgetItem,
    QMessageBox, QHeaderView, QFileDialog, QDialog,
)
from PyQt6.QtCore import Qt, QThread, pyqtSignal, pyqtSlot, QTimer, QPointF, QRectF
from PyQt6.QtGui import QPixmap, QPainter, QColor, QPen, QBrush, QFont, QPainterPath, QPolygonF, QImage, QLinearGradient, QRadialGradient
from PyQt6.QtWebEngineWidgets import QWebEngineView

from pymavlink import mavutil


TILE_MIN_ZOOM = 12
TILE_MAX_ZOOM = 16
MAP_CENTER_LAT = 33.675   # Taxila/Rawalpindi area (Pakistan)
MAP_CENTER_LON = 72.95
LOCAL_TILE_PORT = 8765

# Must match download_tiles.py's MIN_LAT/MAX_LAT/MIN_LON/MAX_LON
COVERAGE_MIN_LAT = 33.55
COVERAGE_MAX_LAT = 33.80
COVERAGE_MIN_LON = 72.75
COVERAGE_MAX_LON = 73.15


HIT_RED        = "#A81818"
HIT_RED_HOVER  = "#C41E1E"
HIT_GOLD       = "#D4B02E"
BG             = "#12100F"
PANEL          = "#1E1B1A"
PANEL_EDGE     = "#3A302E"
TEXT           = "#F0EDE8"
TEXT_MUTED     = "#9A938C"

# Two swappable palettes - Night = the colors above, Day = bright/light
NIGHT_THEME = {
    "red": "#A81818", "red_hover": "#C41E1E", "gold": "#D4B02E",
    "bg": "#12100F", "panel": "#1E1B1A", "panel_edge": "#3A302E",
    "text": "#F0EDE8", "text_muted": "#9A938C",
}
DAY_THEME = {
    "red": "#A81818", "red_hover": "#C41E1E", "gold": "#9C7A1E",
    "bg": "#F5F2EC", "panel": "#FFFFFF", "panel_edge": "#D8D2C8",
    "text": "#1A1815", "text_muted": "#6B655F",
}


def apply_theme_palette(palette):
    """Swap the active color palette. Any widget built AFTER this call
    (f-strings evaluate at call time) will use the new colors."""
    global HIT_RED, HIT_RED_HOVER, HIT_GOLD, BG, PANEL, PANEL_EDGE, TEXT, TEXT_MUTED
    HIT_RED = palette["red"]
    HIT_RED_HOVER = palette["red_hover"]
    HIT_GOLD = palette["gold"]
    BG = palette["bg"]
    PANEL = palette["panel"]
    PANEL_EDGE = palette["panel_edge"]
    TEXT = palette["text"]
    TEXT_MUTED = palette["text_muted"]


# ArduPilot Plane / QuadPlane flight modes (custom_mode numbers).
# QuadPlane is Plane firmware with VTOL rotors - its mode numbering is
# completely different from Copter's.
PLANE_MODES = {
    0: "MANUAL", 1: "CIRCLE", 2: "STABILIZE", 3: "TRAINING", 4: "ACRO",
    5: "FBWA", 6: "FBWB", 7: "CRUISE", 8: "AUTOTUNE", 10: "AUTO",
    11: "RTL", 12: "LOITER", 13: "TAKEOFF", 14: "AVOID_ADSB", 15: "GUIDED",
    16: "INITIALISING", 17: "QSTABILIZE", 18: "QHOVER", 19: "QLOITER",
    20: "QLAND", 21: "QRTL", 22: "QAUTOTUNE", 23: "QACRO",
    24: "THERMAL", 25: "LOITER_ALT_QLAND",
}
FLIGHT_MODE_NUMBERS = {name: num for num, name in PLANE_MODES.items()}

# VTOL-focused mode buttons shown in the Flight Modes panel
MODE_LIST = ["QSTABILIZE", "MANUAL", "GUIDED", "CRUISE", "AUTO"]
MODE_DISPLAY_NAMES = {
    "QSTABILIZE": "QStabilize", "QHOVER": "QHover", "QLOITER": "QLoiter",
    "QRTL": "QRTL", "QLAND": "QLand", "CRUISE": "Cruise", "AUTO": "Auto",
}

# MAV_VTOL_STATE enum: 0=undefined, 1=transition to fixed-wing,
# 2=transition to multicopter/VTOL, 3=VTOL/hover, 4=fixed-wing/cruise
VTOL_STATE_LABELS = {
    0: "", 1: "TRANSITIONING", 2: "TRANSITIONING",
    3: "VTOL MODE", 4: "FIXED-WING",
}
DEFAULT_TAKEOFF_ALT_M = "10"

# Safety thresholds - checked before Arm and Takeoff
MIN_SATS_FOR_ARM = 6
MAX_HDOP_FOR_ARM = 2.0
MIN_BATTERY_FOR_ARM = 20  # percent

MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_CMD_NAV_WAYPOINT = 16
HEARTBEAT_TIMEOUT_SECONDS = 5
GPS_FIX_TYPES = {0: "No GPS", 1: "No Fix", 2: "2D Fix", 3: "3D Fix", 4: "DGPS", 5: "RTK Float", 6: "RTK Fixed"}


class LocalTileServer:
    def __init__(self, directory, port=LOCAL_TILE_PORT):
        self.directory = directory
        self.port = port
        self.httpd = None
        self.thread = None

    def start(self):
        handler = functools.partial(
            http.server.SimpleHTTPRequestHandler, directory=self.directory
        )
        self.httpd = http.server.ThreadingHTTPServer(("127.0.0.1", self.port), handler)
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()

    def stop(self):
        if self.httpd is not None:
            self.httpd.shutdown()


DATA_MAP_HTML_TEMPLATE = """
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <link rel="stylesheet" href="http://127.0.0.1:__PORT__/leaflet/leaflet.css" />
  <script src="http://127.0.0.1:__PORT__/leaflet/leaflet.js"></script>
  <style> html, body, #map { height: 100%; margin: 0; background: #16130F; } </style>
</head>
<body>
  <div id="map"></div>
  <script>
    var map = L.map('map').setView([__CENTER_LAT__, __CENTER_LON__], 13);
    var streetLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/street/{z}/{x}/{y}.png', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__,
        attribution: 'Offline map - MapTiler'
    });
    var satelliteLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/satellite/{z}/{x}/{y}.jpg', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__,
        attribution: 'Offline satellite - MapTiler'
    });
    streetLayer.addTo(map);
    var activeLayer = 'street';
    function setLayer(name) {
        if (name === activeLayer) return;
        if (name === 'street') { map.removeLayer(satelliteLayer); streetLayer.addTo(map); }
        else { map.removeLayer(streetLayer); satelliteLayer.addTo(map); }
        activeLayer = name;
        if (window.__syncLayerBtn) window.__syncLayerBtn();
    }
    /* Street <-> satellite toggle, docked in the same corner as the
       +/- zoom buttons. Styled explicitly (not relying on Leaflet's own
       CSS) so it is clearly visible: a labelled gold-bordered button
       showing the view you will GET when you click it. */
    var LayerControl = L.Control.extend({
        options: { position: 'topleft' },
        onAdd: function () {
            var wrap = L.DomUtil.create('div', 'leaflet-bar leaflet-control');
            wrap.style.marginTop = '8px';
            wrap.style.border = '2px solid #D4B02E';
            wrap.style.borderRadius = '4px';
            wrap.style.overflow = 'hidden';
            var link = L.DomUtil.create('a', '', wrap);
            link.href = '#';
            link.title = 'Toggle satellite / street view';
            link.style.width = '46px';
            link.style.height = '38px';
            link.style.display = 'flex';
            link.style.flexDirection = 'column';
            link.style.alignItems = 'center';
            link.style.justifyContent = 'center';
            link.style.background = '#1E1B1A';
            link.style.color = '#D4B02E';
            link.style.fontWeight = 'bold';
            link.style.fontSize = '10px';
            link.style.lineHeight = '12px';
            link.style.textDecoration = 'none';
            window.__syncLayerBtn = function () {
                var goingTo = (activeLayer === 'street') ? 'SAT' : 'MAP';
                link.innerHTML =
                    '<span style="font-size:15px;line-height:15px;">'
                    + (activeLayer === 'street' ? '\\u25A6' : '\\u25A4')
                    + '</span><span>' + goingTo + '</span>';
            };
            window.__syncLayerBtn();
            L.DomEvent.on(link, 'click', function (e) {
                L.DomEvent.stop(e);
                setLayer(activeLayer === 'street' ? 'satellite' : 'street');
            });
            L.DomEvent.disableClickPropagation(wrap);
            return wrap;
        }
    });
    map.addControl(new LayerControl());
    var droneIcon = L.divIcon({
        html: '<div style="font-size:26px; line-height:26px;">\\u2708\\uFE0F</div>',
        className: '', iconSize: [26,26], iconAnchor: [13,13]
    });
    var marker = L.marker([__CENTER_LAT__, __CENTER_LON__], {icon: droneIcon}).addTo(map);
    var pathLine = L.polyline([], {color: '#D4B02E', weight: 3}).addTo(map);
    var pathPoints = [];
    var firstFix = true;
    var COVERAGE_MIN_LAT = __COV_MIN_LAT__, COVERAGE_MAX_LAT = __COV_MAX_LAT__;
    var COVERAGE_MIN_LON = __COV_MIN_LON__, COVERAGE_MAX_LON = __COV_MAX_LON__;
    function isWithinCoverage(lat, lon) {
        return lat >= COVERAGE_MIN_LAT && lat <= COVERAGE_MAX_LAT &&
               lon >= COVERAGE_MIN_LON && lon <= COVERAGE_MAX_LON;
    }
    function updateDrone(lat, lon) {
        var pos = [lat, lon];
        marker.setLatLng(pos);
        pathPoints.push(pos);
        pathLine.setLatLngs(pathPoints);
        // Only follow the drone if it's inside our downloaded map coverage.
        // Otherwise keep showing the local operational area instead of
        // jumping to a blank region with no offline data.
        if (isWithinCoverage(lat, lon)) {
            if (firstFix) { map.setView(pos, 16); firstFix = false; }
            else { map.panTo(pos); }
        }
    }
    function clearPath() { pathPoints = []; pathLine.setLatLngs(pathPoints); firstFix = true; }

    // --- Right-click context menu: "Go to this position" ---
    var contextMenu = document.createElement('div');
    contextMenu.style.cssText = 'position:absolute; display:none; background:#1E1B1A;' +
        'border:1px solid #3A302E; border-radius:6px; padding:4px; z-index:2000;' +
        'font-family:sans-serif; font-size:12px; box-shadow:0 2px 8px rgba(0,0,0,0.5);';
    contextMenu.innerHTML = '<div id="ctx-goto" style="padding:8px 14px; color:#F0EDE8;' +
        'cursor:pointer; border-radius:4px; white-space:nowrap;">Go to this position</div>';
    document.body.appendChild(contextMenu);
    var contextLatLng = null;

    map.on('contextmenu', function(e) {
        contextLatLng = e.latlng;
        contextMenu.style.left = e.containerPoint.x + 'px';
        contextMenu.style.top = e.containerPoint.y + 'px';
        contextMenu.style.display = 'block';
    });
    map.on('click', function() { contextMenu.style.display = 'none'; });

    var gotoItem = document.getElementById('ctx-goto');
    gotoItem.addEventListener('mouseenter', function() { this.style.background = '#A81818'; });
    gotoItem.addEventListener('mouseleave', function() { this.style.background = 'transparent'; });
    gotoItem.addEventListener('click', function() {
        if (contextLatLng) { map.setView(contextLatLng, 16); }
        contextMenu.style.display = 'none';
    });

    // --- Graceful "no offline data here" message instead of blank tiles ---
    var noCoverageBanner = document.createElement('div');
    noCoverageBanner.style.cssText = 'position:absolute; top:50%; left:50%;' +
        'transform:translate(-50%,-50%); background:rgba(30,27,26,0.92); color:#9A938C;' +
        'padding:10px 18px; border-radius:8px; font-family:sans-serif; font-size:13px;' +
        'display:none; z-index:1500; border:1px solid #3A302E; pointer-events:none; text-align:center;';
    noCoverageBanner.innerText = 'No offline map data for this area';
    document.body.appendChild(noCoverageBanner);

    var tileErrorCount = 0;
    function onTileError() {
        tileErrorCount++;
        if (tileErrorCount > 6) { noCoverageBanner.style.display = 'block'; }
    }
    function onTileLoad() {
        tileErrorCount = 0;
        noCoverageBanner.style.display = 'none';
    }
    streetLayer.on('tileerror', onTileError);
    streetLayer.on('tileload', onTileLoad);
    satelliteLayer.on('tileerror', onTileError);
    satelliteLayer.on('tileload', onTileLoad);
  </script>
</body>
</html>
"""

# Plan map: click to add numbered waypoint markers + dashed connecting line.
# JS keeps a small "last click" record; Python polls it (simple, robust,
# avoids needing QWebChannel) to learn about new clicks.
PLAN_MAP_HTML_TEMPLATE = """
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <link rel="stylesheet" href="http://127.0.0.1:__PORT__/leaflet/leaflet.css" />
  <script src="http://127.0.0.1:__PORT__/leaflet/leaflet.js"></script>
  <style> html, body, #map { height: 100%; margin: 0; background: #16130F; } </style>
</head>
<body>
  <div id="map"></div>
  <script>
    var map = L.map('map').setView([__CENTER_LAT__, __CENTER_LON__], 13);
    var streetLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/street/{z}/{x}/{y}.png', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__,
        attribution: 'Offline map - MapTiler'
    }).addTo(map);
    var satelliteLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/satellite/{z}/{x}/{y}.jpg', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__,
        attribution: 'Offline satellite - MapTiler'
    });
    var activeLayer = 'street';
    function setLayer(name) {
        if (name === activeLayer) return;
        if (name === 'street') { map.removeLayer(satelliteLayer); streetLayer.addTo(map); }
        else { map.removeLayer(streetLayer); satelliteLayer.addTo(map); }
        activeLayer = name;
        if (window.__syncLayerBtn) window.__syncLayerBtn();
    }
    /* Same satellite/street toggle as the Data map - planning a mission
       over satellite imagery is often easier than over street tiles. */
    var LayerControl = L.Control.extend({
        options: { position: 'topleft' },
        onAdd: function () {
            var wrap = L.DomUtil.create('div', 'leaflet-bar leaflet-control');
            wrap.style.marginTop = '8px';
            wrap.style.border = '2px solid #D4B02E';
            wrap.style.borderRadius = '4px';
            wrap.style.overflow = 'hidden';
            var link = L.DomUtil.create('a', '', wrap);
            link.href = '#';
            link.title = 'Toggle satellite / street view';
            link.style.width = '46px';
            link.style.height = '38px';
            link.style.display = 'flex';
            link.style.flexDirection = 'column';
            link.style.alignItems = 'center';
            link.style.justifyContent = 'center';
            link.style.background = '#1E1B1A';
            link.style.color = '#D4B02E';
            link.style.fontWeight = 'bold';
            link.style.fontSize = '10px';
            link.style.lineHeight = '12px';
            link.style.textDecoration = 'none';
            window.__syncLayerBtn = function () {
                var goingTo = (activeLayer === 'street') ? 'SAT' : 'MAP';
                link.innerHTML =
                    '<span style="font-size:15px;line-height:15px;">'
                    + (activeLayer === 'street' ? '\\u25A6' : '\\u25A4')
                    + '</span><span>' + goingTo + '</span>';
            };
            window.__syncLayerBtn();
            L.DomEvent.on(link, 'click', function (e) {
                L.DomEvent.stop(e);
                setLayer(activeLayer === 'street' ? 'satellite' : 'street');
            });
            L.DomEvent.disableClickPropagation(wrap);
            return wrap;
        }
    });
    map.addControl(new LayerControl());

    var waypointMarkers = [];
    var waypointLine = L.polyline([], {color:'#D4B02E', weight:2, dashArray:'5,5'}).addTo(map);
    var lastClickSeq = 0, lastClickLat = 0, lastClickLon = 0;

    map.on('click', function(e) {
        lastClickSeq += 1;
        lastClickLat = e.latlng.lat;
        lastClickLon = e.latlng.lng;
    });

    function addWaypointMarker(index, lat, lon) {
        var icon = L.divIcon({
            html: '<div style="background:#A81818;color:white;border-radius:50%;width:22px;height:22px;' +
                  'display:flex;align-items:center;justify-content:center;font-size:11px;font-weight:bold;' +
                  'border:2px solid white;">' + index + '</div>',
            className:'', iconSize:[22,22], iconAnchor:[11,11]
        });
        var m = L.marker([lat, lon], {icon: icon}).addTo(map);
        waypointMarkers.push(m);
        redrawLine();
    }
    function redrawLine() {
        waypointLine.setLatLngs(waypointMarkers.map(function(m){ return m.getLatLng(); }));
    }
    function clearWaypointMarkers() {
        waypointMarkers.forEach(function(m){ map.removeLayer(m); });
        waypointMarkers = [];
        waypointLine.setLatLngs([]);
    }
    function getLastClick() {
        return JSON.stringify({seq: lastClickSeq, lat: lastClickLat, lon: lastClickLon});
    }
  </script>
</body>
</html>
"""


def _fill_map_template(template):
    html = template
    html = html.replace("__CENTER_LAT__", str(MAP_CENTER_LAT))
    html = html.replace("__CENTER_LON__", str(MAP_CENTER_LON))
    html = html.replace("__PORT__", str(LOCAL_TILE_PORT))
    html = html.replace("__MAX_ZOOM__", str(TILE_MAX_ZOOM))
    html = html.replace("__MIN_ZOOM__", str(TILE_MIN_ZOOM))
    html = html.replace("__COV_MIN_LAT__", str(COVERAGE_MIN_LAT))
    html = html.replace("__COV_MAX_LAT__", str(COVERAGE_MAX_LAT))
    html = html.replace("__COV_MIN_LON__", str(COVERAGE_MIN_LON))
    html = html.replace("__COV_MAX_LON__", str(COVERAGE_MAX_LON))
    return html


def build_map_html():
    return _fill_map_template(DATA_MAP_HTML_TEMPLATE)


def build_plan_map_html():
    return _fill_map_template(PLAN_MAP_HTML_TEMPLATE)


# ---------------------------------------------------------------------------
# The MAVLink worker now runs on the GCS backend engine
# (GCS/mavlink_bridge.Bridge), but exposes the SAME signals and queue_*
# methods this GUI has always used - so the GUI code below is unchanged.
# ---------------------------------------------------------------------------
from mavlink_thread import MavlinkThread




def _blend_color(c1, c2, t):
    """Mix two QColors. t=0 -> c1, t=1 -> c2."""
    r = int(c1.red() + (c2.red() - c1.red()) * t)
    g = int(c1.green() + (c2.green() - c1.green()) * t)
    b = int(c1.blue() + (c2.blue() - c1.blue()) * t)
    return QColor(r, g, b)


class AttitudeIndicator(QWidget):
    """Compact combined HUD (Mission-Planner style): horizon + heading +
    speed/altitude tapes + armed status + flight mode + battery/GPS text.
    All values come from real MAVLink messages - nothing here is fake."""
    SKY_COLOR = QColor(40, 105, 175)     # natural sky blue
    GROUND_COLOR = QColor(87, 74, 40)    # natural earthy green-brown
    MARKER_COLOR = QColor(212, 176, 46)  # gold aircraft symbol - standard on real ADIs too
    ARMED_COLOR = QColor(212, 176, 46)
    DISARMED_COLOR = QColor(255, 255, 255)

    def __init__(self):
        super().__init__()
        # Theme-aware colors, read fresh at creation time so Day/Night
        # switches (which rebuild this widget) pick up the current palette.
        # Sky/ground stay fixed natural colors (real ADIs don't change these
        # for day/night); only the instrument bezel/text adapts to theme.
        self.LINE_COLOR = QColor(TEXT)
        self.BORDER_COLOR = QColor(PANEL_EDGE)
        self.TAPE_BG = QColor(PANEL)
        self.TAPE_BG.setAlpha(215)
        self.background_pixmap = self._load_background_image()
        self.background_horizon_frac = 0.30  # where the horizon sits in the photo (0=top,1=bottom)
        self.roll = 0.0
        self.pitch = 0.0
        self.heading = 0.0
        self.speed = 0.0
        self.altitude = 0.0
        self.armed = None
        self.mode = "--"
        self.battery = None
        self.gps_text = "--"
        self.vtol_state = 0
        self.airspeed = 0.0
        self.wind_speed = 0.0
        self.wind_dir = 0.0
        self.has_attitude = False
        self.setMinimumSize(140, 140)

    def update_field(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)
        if "roll" in kwargs or "pitch" in kwargs:
            self.has_attitude = True
        self.update()

    def _load_background_image(self):
        here = os.path.dirname(os.path.abspath(__file__))
        for path in [os.path.join(here, "assets", "horizon_sky.jpg"),
                     os.path.join(here, "horizon_sky.jpg")]:
            if os.path.exists(path):
                pm = QPixmap(path)
                if not pm.isNull():
                    return pm
        return None

    def clear_all(self):
        self.roll = 0.0
        self.pitch = 0.0
        self.heading = 0.0
        self.speed = 0.0
        self.altitude = 0.0
        self.armed = None
        self.mode = "--"
        self.battery = None
        self.gps_text = "--"
        self.vtol_state = 0
        self.airspeed = 0.0
        self.wind_speed = 0.0
        self.wind_dir = 0.0
        self.has_attitude = False
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()

        compass_h = 13
        bottom_h = 12
        tape_w = 22
        horizon_rect = QRectF(0, compass_h, w, h - compass_h - bottom_h)
        cx = horizon_rect.center().x()
        cy = horizon_rect.center().y()

        # --- Horizon (sky/ground), rotates with roll, shifts with pitch ---
        painter.save()
        clip = QPainterPath()
        clip.addRect(horizon_rect)
        painter.setClipPath(clip)
        painter.translate(cx, cy)
        painter.rotate(-self.roll)

        px_per_deg = horizon_rect.height() / 90.0
        pitch_offset = self.pitch * px_per_deg
        big = max(horizon_rect.width(), horizon_rect.height()) * 2
        curve_depth = 16  # how much the horizon bulges - suggests Earth's curvature

        horizon_curve = QPainterPath()
        horizon_curve.moveTo(-big, pitch_offset)
        horizon_curve.quadTo(0, pitch_offset + curve_depth, big, pitch_offset)

        sky_path = QPainterPath()
        sky_path.moveTo(-big, -big)
        sky_path.lineTo(big, -big)
        sky_path.lineTo(big, pitch_offset)
        sky_path.quadTo(0, pitch_offset + curve_depth, -big, pitch_offset)
        sky_path.closeSubpath()

        ground_path = QPainterPath()
        ground_path.moveTo(-big, big)
        ground_path.lineTo(big, big)
        ground_path.lineTo(big, pitch_offset)
        ground_path.quadTo(0, pitch_offset + curve_depth, -big, pitch_offset)
        ground_path.closeSubpath()

        painter.setPen(Qt.PenStyle.NoPen)

        if self.background_pixmap is not None:
            # Use the real photo as the horizon background. Scale it up
            # generously and pan it vertically with pitch, so tilting the
            # aircraft reveals more sky or more ground, same as the
            # procedural version - but with an actual photograph.
            clip_path = QPainterPath()
            clip_path.addPath(sky_path)
            clip_path.addPath(ground_path)
            painter.setClipPath(clip_path, Qt.ClipOperation.IntersectClip)

            scale = (horizon_rect.height() * 4.0) / self.background_pixmap.height()
            scaled_w = self.background_pixmap.width() * scale
            scaled_h = self.background_pixmap.height() * scale
            draw_x = -scaled_w / 2
            draw_y = pitch_offset - (scaled_h * self.background_horizon_frac)
            painter.drawPixmap(QRectF(draw_x, draw_y, scaled_w, scaled_h), self.background_pixmap,
                                QRectF(self.background_pixmap.rect()))
        else:
            # Fallback: sunrise-style radial shading + drawn sun + clouds,
            # used only if horizon_sky.jpg hasn't been placed in assets/.
            glow_radius = horizon_rect.height() * 1.3
            sky_gradient = QRadialGradient(0, pitch_offset, glow_radius)
            sky_gradient.setColorAt(0.0, QColor(255, 205, 130))
            sky_gradient.setColorAt(0.22, QColor(255, 150, 95))
            sky_gradient.setColorAt(0.50, QColor(200, 100, 115))
            sky_gradient.setColorAt(0.80, QColor(95, 70, 130))
            sky_gradient.setColorAt(1.0, QColor(45, 40, 95))
            ground_gradient = QRadialGradient(0, pitch_offset, glow_radius)
            ground_gradient.setColorAt(0.0, QColor(150, 100, 70))
            ground_gradient.setColorAt(0.4, QColor(90, 62, 48))
            ground_gradient.setColorAt(1.0, QColor(28, 22, 20))

            painter.setBrush(QBrush(sky_gradient))
            painter.drawPath(sky_path)
            painter.setBrush(QBrush(ground_gradient))
            painter.drawPath(ground_path)

            sun_radius = 13
            sun_gradient = QRadialGradient(0, pitch_offset, sun_radius * 2.4)
            sun_gradient.setColorAt(0.0, QColor(255, 250, 225, 255))
            sun_gradient.setColorAt(0.35, QColor(255, 215, 130, 190))
            sun_gradient.setColorAt(1.0, QColor(255, 190, 110, 0))
            painter.setBrush(QBrush(sun_gradient))
            painter.drawEllipse(QPointF(0, pitch_offset), sun_radius * 2.4, sun_radius * 2.4)

            painter.setBrush(QBrush(QColor(255, 255, 255, 55)))
            for cloud_x, cloud_y, cloud_w, cloud_h in (
                (-34, -42, 22, 7), (26, -58, 18, 6), (6, -26, 26, 7), (-14, -70, 16, 5),
            ):
                painter.drawEllipse(QPointF(cloud_x, pitch_offset + cloud_y), cloud_w, cloud_h)

        glow_color = QColor(255, 190, 110)
        glow_color.setAlpha(90)
        painter.setPen(QPen(glow_color, 8))
        painter.drawPath(horizon_curve)
        glow_color.setAlpha(150)
        painter.setPen(QPen(glow_color, 4))
        painter.drawPath(horizon_curve)
        painter.setPen(QPen(QColor(255, 230, 190), 1.5))
        painter.drawPath(horizon_curve)

        painter.setPen(QPen(self.LINE_COLOR, 1))
        painter.setFont(QFont("Arial", 6))
        for deg in range(-90, 91, 10):
            if deg == 0:
                continue
            y = pitch_offset - deg * px_per_deg
            if abs(y) > horizon_rect.height():
                continue
            line_w = 16 if deg % 30 == 0 else 9
            painter.drawLine(QPointF(-line_w, y), QPointF(line_w, y))
            if deg % 30 == 0:
                painter.drawText(QRectF(line_w + 2, y - 5, 16, 10),
                                  Qt.AlignmentFlag.AlignVCenter, str(abs(deg)))

        # Roll/bank-angle scale - rotates with the ball, read against the
        # fixed pointer drawn after restore(). Standard ADI convention.
        roll_radius = min(horizon_rect.width(), horizon_rect.height()) / 2 - 3
        for tick_deg in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            ang = math.radians(tick_deg)
            tick_len = 6 if tick_deg in (0, -30, 30, -60, 60) else 4
            x1 = roll_radius * math.sin(ang)
            y1 = -roll_radius * math.cos(ang)
            x2 = (roll_radius - tick_len) * math.sin(ang)
            y2 = -(roll_radius - tick_len) * math.cos(ang)
            painter.setPen(QPen(self.LINE_COLOR, 1.5 if tick_deg == 0 else 1))
            painter.drawLine(QPointF(x1, y1), QPointF(x2, y2))
        painter.restore()

        # Fixed bank-angle reference pointer (does not rotate) - the ball's
        # roll scale rotates under this to show current bank angle.
        painter.setBrush(QBrush(self.MARKER_COLOR))
        painter.setPen(Qt.PenStyle.NoPen)
        ptr_y = horizon_rect.top() + 2
        painter.drawPolygon(QPolygonF([
            QPointF(cx, ptr_y + 6), QPointF(cx - 4, ptr_y), QPointF(cx + 4, ptr_y),
        ]))

        # --- Fixed aircraft marker (center reference, doesn't rotate) ---
        painter.setPen(QPen(self.MARKER_COLOR, 2))
        painter.drawLine(QPointF(cx - 20, cy), QPointF(cx - 6, cy))
        painter.drawLine(QPointF(cx + 6, cy), QPointF(cx + 20, cy))
        painter.setBrush(QBrush(self.MARKER_COLOR))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.drawEllipse(QPointF(cx, cy), 2.5, 2.5)

        # --- Vignette: subtle dark corners over the horizon, like looking
        # through a rounded viewport at a curved sphere ---
        vignette = QRadialGradient(cx, cy, max(horizon_rect.width(), horizon_rect.height()) * 0.75)
        transparent = QColor(0, 0, 0, 0)
        shadow = QColor(0, 0, 0, 90)
        vignette.setColorAt(0.6, transparent)
        vignette.setColorAt(1.0, shadow)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(vignette))
        painter.drawRect(horizon_rect)

        # --- Compass strip (top): current heading, real from ATTITUDE.yaw ---
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(self.TAPE_BG))
        painter.drawRect(QRectF(0, 0, w, compass_h))
        painter.setPen(QPen(self.LINE_COLOR))
        painter.setFont(QFont("Arial", 7, QFont.Weight.Bold))
        painter.drawText(QRectF(0, 0, w, compass_h), Qt.AlignmentFlag.AlignCenter,
                          f"{int(self.heading) % 360:03d}\u00b0")
        painter.setBrush(QBrush(self.LINE_COLOR))
        pointer = QPolygonF([QPointF(w / 2 - 4, compass_h), QPointF(w / 2 + 4, compass_h),
                              QPointF(w / 2, compass_h - 5)])
        painter.drawPolygon(pointer)

        vtol_label = VTOL_STATE_LABELS.get(self.vtol_state, "")
        if vtol_label:
            if self.vtol_state == 3:
                vtol_color = QColor(80, 190, 220)     # VTOL/hover - cyan
            elif self.vtol_state == 4:
                vtol_color = QColor(90, 200, 110)     # fixed-wing - green
            else:
                vtol_color = QColor(230, 160, 40)     # transitioning - amber
            painter.setPen(QPen(vtol_color))
            painter.setFont(QFont("Arial", 6, QFont.Weight.Bold))
            painter.drawText(QRectF(4, 0, w / 2, compass_h),
                              Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, vtol_label)

        # --- Wind indicator (top-right of compass strip): speed + direction arrow ---
        painter.save()
        wind_cx, wind_cy = w - 12, compass_h / 2
        painter.translate(wind_cx, wind_cy)
        painter.rotate(self.wind_dir)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(self.LINE_COLOR))
        wind_arrow = QPolygonF([QPointF(0, -5), QPointF(-3, 3), QPointF(3, 3)])
        painter.drawPolygon(wind_arrow)
        painter.restore()
        painter.setPen(QPen(self.LINE_COLOR))
        painter.setFont(QFont("Arial", 6))
        painter.drawText(QRectF(w - 55, 0, 38, compass_h),
                          Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight,
                          f"{self.wind_speed:.1f}m/s")

        # --- Speed tape (left): real ground speed + airspeed from VFR_HUD ---
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(self.TAPE_BG))
        painter.drawRect(QRectF(0, compass_h, tape_w, horizon_rect.height()))
        painter.setPen(QPen(self.LINE_COLOR))
        painter.setFont(QFont("Arial", 8, QFont.Weight.Bold))
        painter.drawText(QRectF(0, cy - 9, tape_w, 14), Qt.AlignmentFlag.AlignCenter, f"{self.speed:.1f}")
        painter.setFont(QFont("Arial", 6))
        painter.drawText(QRectF(0, cy + 4, tape_w, 12), Qt.AlignmentFlag.AlignCenter, "m/s")
        painter.setPen(QPen(self.MARKER_COLOR))
        painter.setFont(QFont("Arial", 6, QFont.Weight.Bold))
        painter.drawText(QRectF(0, cy + 15, tape_w, 12), Qt.AlignmentFlag.AlignCenter, f"AS {self.airspeed:.1f}")

        # --- Altitude tape (right): real relative altitude ---
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(self.TAPE_BG))
        painter.drawRect(QRectF(w - tape_w, compass_h, tape_w, horizon_rect.height()))
        painter.setPen(QPen(self.LINE_COLOR))
        painter.setFont(QFont("Arial", 8, QFont.Weight.Bold))
        painter.drawText(QRectF(w - tape_w, cy - 9, tape_w, 14), Qt.AlignmentFlag.AlignCenter, f"{self.altitude:.1f}")
        painter.setFont(QFont("Arial", 6))
        painter.drawText(QRectF(w - tape_w, cy + 4, tape_w, 12), Qt.AlignmentFlag.AlignCenter, "m")

        # --- Armed / Disarmed overlay, real from HEARTBEAT base_mode ---
        if self.armed is not None:
            status_text = "ARMED" if self.armed else "DISARMED"
            status_color = self.ARMED_COLOR if self.armed else self.DISARMED_COLOR
            painter.setPen(QPen(status_color))
            painter.setFont(QFont("Arial", 9, QFont.Weight.Bold))
            painter.drawText(QRectF(tape_w, cy - 22, w - 2 * tape_w, 16),
                              Qt.AlignmentFlag.AlignCenter, status_text)

        # --- Bottom strip: real flight mode + battery/GPS fix ---
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(self.TAPE_BG))
        painter.drawRect(QRectF(0, h - bottom_h, w, bottom_h))
        painter.setPen(QPen(self.LINE_COLOR))
        painter.setFont(QFont("Arial", 6))
        painter.drawText(QRectF(4, h - bottom_h, w / 2, bottom_h),
                          Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, self.mode or "--")
        batt_text = f"{self.battery}%" if self.battery is not None else "--"
        gps_short = self.gps_text if self.gps_text and self.gps_text != "--" else ""
        right_text = f"{batt_text} {gps_short}".strip()
        painter.drawText(QRectF(w / 2, h - bottom_h, w / 2 - 4, bottom_h),
                          Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, right_text)

        # --- Outer border ---
        painter.setPen(QPen(self.BORDER_COLOR, 1))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(QRectF(0, 0, w - 1, h - 1))

        if not self.has_attitude:
            painter.setPen(QPen(QColor(154, 147, 140)))
            painter.setFont(QFont("Arial", 8))
            painter.drawText(QRectF(0, 0, w, h), Qt.AlignmentFlag.AlignCenter, "No attitude data")

        painter.end()


def cv2_has_gstreamer():
    """True only if THIS OpenCV build has GStreamer compiled in.
    The pip 'opencv-python' wheels do NOT, which is why a pipeline can
    fail even though GStreamer itself is installed on the machine."""
    try:
        import cv2
    except ImportError:
        return False
    try:
        return "GStreamer" in cv2.getBuildInformation() and \
               "GStreamer:                   NO" not in \
               cv2.getBuildInformation()
    except Exception:
        return False


def gst_launch_path():
    """Path to gst-launch-1.0 if the GStreamer runtime is installed.
    This is the fallback route that works with plain pip OpenCV."""
    import shutil
    return shutil.which("gst-launch-1.0")


def default_gst_pipeline(port=5600, codec="h264"):
    """Typical drone air-unit feed: RTP over UDP. Ends in appsink because
    OpenCV's GStreamer backend requires it. drop/sync settings keep us on
    the newest frame instead of drifting seconds behind the aircraft."""
    depay = "rtph265depay ! avdec_h265" if codec == "h265" \
            else "rtph264depay ! avdec_h264"
    enc = "H265" if codec == "h265" else "H264"
    return (f'udpsrc port={port} caps="application/x-rtp,media=video,'
            f'encoding-name={enc},payload=96" ! {depay} ! videoconvert ! '
            f'video/x-raw,format=BGR ! appsink drop=true max-buffers=1 '
            f'sync=false')


class GstProcessReader:
    """Reads raw BGR frames from a gst-launch-1.0 subprocess.

    This exists because pip's OpenCV has no GStreamer support: instead of
    asking OpenCV to run the pipeline, we run GStreamer ourselves and
    read decoded frames from its stdout. The pipeline's tail is rewritten
    to force a known size and format, because reading raw frames means we
    must know exactly how many bytes each frame occupies."""

    def __init__(self, pipeline, width, height):
        self.width, self.height = int(width), int(height)
        self.frame_bytes = self.width * self.height * 3
        self.proc = None
        self._pipeline = self._to_fdsink(pipeline)

    def _to_fdsink(self, pipeline):
        """Replace any appsink tail with a fixed-size BGR fdsink tail."""
        head = pipeline.split("!")
        kept = []
        for element in head:
            if "appsink" in element or "fdsink" in element or \
                    "autovideosink" in element:
                continue
            if "video/x-raw" in element and "format=" in element:
                continue
            kept.append(element.strip())
        body = " ! ".join(p for p in kept if p)
        return (f"{body} ! videoconvert ! videoscale ! "
                f"video/x-raw,format=BGR,width={self.width},"
                f"height={self.height} ! fdsink fd=1 sync=false")

    def open(self):
        import shlex
        import subprocess
        exe = gst_launch_path()
        if not exe:
            return False, "GStreamer runtime not found (gst-launch-1.0)"
        args = [exe, "-q"] + shlex.split(self._pipeline)
        try:
            self.proc = subprocess.Popen(
                args, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                bufsize=0)
        except OSError as e:
            return False, f"Could not start GStreamer: {e}"
        return True, self._pipeline

    def read(self):
        """Returns (ok, frame) like cv2.VideoCapture.read()."""
        import numpy as np
        if self.proc is None or self.proc.stdout is None:
            return False, None
        buf = bytearray()
        while len(buf) < self.frame_bytes:
            chunk = self.proc.stdout.read(self.frame_bytes - len(buf))
            if not chunk:
                return False, None
            buf.extend(chunk)
        frame = np.frombuffer(bytes(buf), dtype=np.uint8).reshape(
            (self.height, self.width, 3))
        return True, frame

    def stderr_text(self):
        if self.proc is None or self.proc.stderr is None:
            return ""
        try:
            self.proc.stderr.flush()
            import select
            if select.select([self.proc.stderr], [], [], 0)[0]:
                return self.proc.stderr.read(2000).decode(
                    "utf-8", "replace")
        except Exception:
            pass
        return ""

    def release(self):
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=2)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
            self.proc = None


class CameraProbeThread(QThread):
    """Finds a working video source at startup so the operator does not
    have to configure anything for the common cases.

    Candidates are tried in priority order and the FIRST one that yields
    a real frame wins. Probing runs off the GUI thread and each candidate
    gets a short budget, so a dead source cannot stall the app.

    Order: GStreamer UDP feeds (the aircraft's own downlink) first,
    because on a GCS that is the stream that matters; then any configured
    network URL; then local USB cameras."""
    found = pyqtSignal(dict)          # winning spec
    none_found = pyqtSignal(str)
    progress = pyqtSignal(str)

    def __init__(self, candidates, per_source_timeout=2.5):
        super().__init__()
        self.candidates = candidates
        self.timeout = per_source_timeout
        self.running = True

    def run(self):
        try:
            import cv2                                  # noqa: F401
        except ImportError:
            self.none_found.emit(
                "OpenCV not installed - run: pip install opencv-python")
            return
        for spec in self.candidates:
            if not self.running:
                return
            self.progress.emit(f"Looking for {spec.get('label', 'video')}...")
            if self._probe(spec):
                self.found.emit(spec)
                return
        self.none_found.emit("No video source found")

    def _probe(self, spec):
        """True if this source delivers one real frame inside the budget."""
        import cv2
        kind = spec.get("kind")
        reader = None
        try:
            if kind == "gst":
                if not (cv2_has_gstreamer() or gst_launch_path()):
                    return False
                if cv2_has_gstreamer():
                    reader = cv2.VideoCapture(spec["value"],
                                              cv2.CAP_GSTREAMER)
                    if not reader.isOpened():
                        return False
                else:
                    proc = GstProcessReader(spec["value"],
                                            spec.get("width", 1280),
                                            spec.get("height", 720))
                    ok, _ = proc.open()
                    if not ok:
                        return False
                    reader = proc
            elif kind == "usb":
                if hasattr(cv2, "CAP_DSHOW"):
                    reader = cv2.VideoCapture(spec["value"], cv2.CAP_DSHOW)
                    if not reader.isOpened():
                        reader.release()
                        reader = cv2.VideoCapture(spec["value"])
                else:
                    reader = cv2.VideoCapture(spec["value"])
                if not reader.isOpened():
                    return False
            else:
                reader = cv2.VideoCapture(spec["value"])
                if not reader.isOpened():
                    return False

            deadline = time.time() + self.timeout
            while time.time() < deadline:
                if not self.running:
                    return False
                ok, frame = reader.read()
                if ok and frame is not None:
                    return True
                time.sleep(0.05)
            return False
        except Exception:
            return False
        finally:
            if reader is not None:
                try:
                    reader.release()
                except Exception:
                    pass

    def stop(self):
        self.running = False
        self.wait(4000)


class CameraThread(QThread):
    """Captures real video from any supported source and emits QImages.

    Sources are described by a spec dict so all options stay available:
        {"kind": "usb",     "value": 0}
        {"kind": "network", "value": "rtsp://..."}
        {"kind": "gst",     "value": "<pipeline>", "width": W, "height": H}

    GStreamer has TWO routes, tried in this order:
      1. OpenCV's own CAP_GSTREAMER backend - only if this OpenCV build
         has GStreamer compiled in (pip wheels do not).
      2. A gst-launch-1.0 subprocess we read raw BGR frames from, which
         works with plain pip OpenCV as long as the GStreamer runtime is
         installed. See GstProcessReader.

    Snapshot/recording requests are simple flags set from the main thread
    and consumed inside the capture loop, so only this one thread ever
    touches the capture/writer objects."""
    frame_ready = pyqtSignal(QImage)
    status = pyqtSignal(str)

    def __init__(self, source, spec=None):
        super().__init__()
        self.source = source
        # spec keeps the full description; source stays for compatibility
        self.spec = spec or {"kind": ("usb" if isinstance(source, int)
                                      else "network"), "value": source}
        self.running = True
        self.recording = False
        self.recording_requested = False
        self.stop_recording_requested = False
        self.recording_path = None
        self.snapshot_requested = False
        self.snapshot_path = None

    def run(self):
        try:
            import cv2
        except ImportError:
            self.status.emit("OpenCV not installed - run: pip install opencv-python")
            return

        kind = self.spec.get("kind", "usb")
        cap = None            # anything exposing .read()/.release()

        if kind == "gst":
            pipeline = self.spec["value"]
            width = self.spec.get("width", 1280)
            height = self.spec.get("height", 720)
            # Route 1: OpenCV's GStreamer backend (needs a build with it)
            if cv2_has_gstreamer():
                tail = pipeline if "appsink" in pipeline else \
                    pipeline + " ! videoconvert ! appsink"
                candidate = cv2.VideoCapture(tail, cv2.CAP_GSTREAMER)
                if candidate.isOpened():
                    cap = candidate
                else:
                    candidate.release()
            # Route 2: run GStreamer ourselves and read raw frames
            if cap is None:
                reader = GstProcessReader(pipeline, width, height)
                ok, detail = reader.open()
                if not ok:
                    self.status.emit(f"GStreamer: {detail}")
                    return
                cap = reader
        else:
            # Laptop/USB webcams on Windows open far more reliably through
            # DirectShow than the default MSMF backend (MSMF often opens
            # but delivers no frames). Try DSHOW first for integer
            # indexes, then fall back to the platform default.
            attempts = []
            if isinstance(self.source, int) and hasattr(cv2, "CAP_DSHOW"):
                attempts.append(("DirectShow", lambda: cv2.VideoCapture(
                    self.source, cv2.CAP_DSHOW)))
            attempts.append(("default",
                             lambda: cv2.VideoCapture(self.source)))
            for name, opener in attempts:
                candidate = opener()
                if candidate.isOpened():
                    cap = candidate
                    break
                candidate.release()
            if cap is None:
                self.status.emit(
                    f"Failed to open camera source: {self.source} "
                    f"(tried {', '.join(n for n, _ in attempts)})")
                return

            # Keep only the newest frame: without this, network streams
            # drift seconds behind the aircraft.
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass

        # Some webcams hand back a few empty frames while exposure
        # settles; only report Connected once a real frame arrives.
        # USB cameras settle in a moment; a network or GStreamer feed may
        # need longer (the transmitter might not be sending yet).
        tries = 30 if kind == "usb" else 100
        first_ok = False
        for _ in range(tries):
            if not self.running:
                cap.release()
                return
            ok, probe = cap.read()
            if ok and probe is not None:
                first_ok = True
                break
            time.sleep(0.1)
        if not first_ok:
            detail = ""
            if isinstance(cap, GstProcessReader):
                err = cap.stderr_text().strip().splitlines()
                if err:
                    detail = " - " + err[-1][:120]
            cap.release()
            if kind == "usb":
                self.status.emit("Camera opened but sent no frames "
                                 "(is another app using it?)")
            else:
                self.status.emit("Source opened but no frames arrived "
                                 "(is the transmitter sending?)" + detail)
            return
        self.status.emit("Connected")

        video_writer = None
        while self.running:
            ret, frame = cap.read()
            if not ret:
                self.status.emit("Camera feed lost")
                break
            h, w = frame.shape[:2]

            if self.snapshot_requested:
                cv2.imwrite(self.snapshot_path, frame)
                self.status.emit(f"Photo saved: {os.path.basename(self.snapshot_path)}")
                self.snapshot_requested = False

            if self.recording_requested and video_writer is None:
                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                video_writer = cv2.VideoWriter(self.recording_path, fourcc, 20.0, (w, h))
                self.recording_requested = False
                self.recording = True
                self.status.emit("Recording...")

            if self.stop_recording_requested and video_writer is not None:
                video_writer.release()
                video_writer = None
                self.recording = False
                self.stop_recording_requested = False
                self.status.emit(f"Recording saved: {os.path.basename(self.recording_path)}")

            if self.recording and video_writer is not None:
                video_writer.write(frame)

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            qimg = QImage(rgb.data, w, h, ch := rgb.strides[0], QImage.Format.Format_RGB888)
            self.frame_ready.emit(qimg.copy())

        if video_writer is not None:
            video_writer.release()
        cap.release()

    def request_snapshot(self, path):
        self.snapshot_path = path
        self.snapshot_requested = True

    def request_recording_start(self, path):
        self.recording_path = path
        self.recording_requested = True

    def request_recording_stop(self):
        self.stop_recording_requested = True

    def stop(self):
        self.running = False
        self.wait()


class GridOverlayBox(QFrame):
    """Telemetry readouts in a grid of cells instead of a tall stack:
    each cell shows a small caption above a big value, so Lat/Lon/Alt/
    Battery read across the bottom of the map at a glance.

    Same set_value(name, value) API as OverlayBox, so all existing
    telemetry code works untouched."""

    def __init__(self, labels, columns=4):
        super().__init__()
        self.setStyleSheet(
            f"background-color: rgba(30,27,26,235);"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 6px;")
        grid = QGridLayout(self)
        grid.setContentsMargins(4, 4, 4, 4)
        grid.setHorizontalSpacing(2)
        grid.setVerticalSpacing(2)
        self.value_labels = {}
        for i, name in enumerate(labels):
            cell = QFrame()
            cell.setStyleSheet(
                f"background-color: rgba(18,16,15,140);"
                f" border: 1px solid {PANEL_EDGE}; border-radius: 4px;")
            cell_lay = QVBoxLayout(cell)
            cell_lay.setContentsMargins(8, 4, 8, 4)
            cell_lay.setSpacing(0)
            title = QLabel(name.upper())
            title.setAlignment(Qt.AlignmentFlag.AlignCenter)
            title.setStyleSheet(
                f"color: {TEXT_MUTED}; font-size: 9px;"
                f" letter-spacing: 1px; border: none;")
            value = QLabel("--")
            value.setAlignment(Qt.AlignmentFlag.AlignCenter)
            value.setStyleSheet(
                f"color: {HIT_GOLD}; font-size: 14px; font-weight: bold;"
                f" font-family: monospace; border: none;")
            cell_lay.addWidget(title)
            cell_lay.addWidget(value)
            grid.addWidget(cell, i // columns, i % columns)
            self.value_labels[name] = value

    def set_value(self, name, value):
        if name in self.value_labels:
            self.value_labels[name].setText(str(value))


class OverlayBox(QFrame):
    def __init__(self, labels):
        super().__init__()
        self.setStyleSheet(
            f"background-color: rgba(30,27,26,235); border: 1px solid {PANEL_EDGE}; border-radius: 6px;"
        )
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(3)
        self.value_labels = {}
        for name in labels:
            row = QHBoxLayout()
            row.setSpacing(14)
            title = QLabel(name + ":")
            title.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px; border: none;")
            value = QLabel("--")
            value.setStyleSheet(f"color: {HIT_GOLD}; font-size: 12px; font-weight: bold; border: none;")
            row.addWidget(title)
            row.addStretch()
            row.addWidget(value)
            layout.addLayout(row)
            self.value_labels[name] = value

    def set_value(self, name, value):
        if name in self.value_labels:
            self.value_labels[name].setText(str(value))


class CameraView(QWidget):
    """The camera video plus its own compact control strip, so the
    controls travel with the video whether it is the floating thumbnail
    or the fullscreen view. The strip sits along the bottom; the
    FloatingPanel deliberately leaves that band uncovered so these
    buttons receive clicks instead of the drag/swap handler.

    Buttons: gear (choose source) | connect/stop | photo | record."""
    STRIP_H = 30

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setStyleSheet("background-color: #000;")

        # MUST be parented to self: an unparented QLabel is an invisible
        # orphan window, so the video would never appear on screen.
        self.video_label = QLabel("Camera\nnot connected", self)
        self.video_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.video_label.setWordWrap(True)
        self.video_label.setStyleSheet(
            f"background-color: #000; color: {TEXT_MUTED};"
            f" font-size: 11px; border: none;")

        # status text floats over the top-left of the video
        self.status_label = QLabel("", self)
        self.status_label.setStyleSheet(
            f"background-color: rgba(0,0,0,150); color: {HIT_GOLD};"
            f" font-size: 9px; border: none; padding: 1px 4px;")
        self.status_label.hide()

        self.strip = QFrame(self)
        self.strip.setStyleSheet(
            f"background-color: rgba(18,16,15,220);"
            f" border: none; border-radius: 4px;")
        strip_lay = QHBoxLayout(self.strip)
        strip_lay.setContentsMargins(4, 2, 4, 2)
        strip_lay.setSpacing(4)

        def mk(text, tip, width=0):
            b = QPushButton(text)
            b.setToolTip(tip)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setFixedHeight(22)
            if width:
                b.setFixedWidth(width)
            b.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_RED}; color: #FFF;"
                f" border: none; border-radius: 3px; font-size: 10px;"
                f" font-weight: bold; padding: 0 6px; }}"
                f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}")
            return b

        self.settings_btn = mk("\u2699", "Camera source settings", 24)
        self.connect_btn = mk("Connect", "Connect / disconnect the camera")
        self.photo_btn = mk("\U0001F4F7", "Take a photo", 28)
        self.record_btn = mk("REC", "Start / stop recording", 40)
        for b in (self.settings_btn, self.connect_btn,
                  self.photo_btn, self.record_btn):
            strip_lay.addWidget(b)
        strip_lay.addStretch()

    def resizeEvent(self, event):
        # The strip always keeps its full height so the buttons never
        # become unclickable; panel minimums guarantee room for it.
        w, h = self.width(), self.height()
        strip_h = self.STRIP_H
        self.video_label.setGeometry(0, 0, w, max(0, h - strip_h))
        self.video_label.lower()          # video sits behind the chrome
        self.strip.setGeometry(2, h - strip_h, w - 4, strip_h - 2)
        self.strip.raise_()
        self.status_label.setMaximumWidth(max(60, w - 8))
        self.status_label.adjustSize()
        self.status_label.move(4, 4)
        self.status_label.raise_()
        super().resizeEvent(event)

    def set_status(self, text):
        self.status_label.setText(text)
        self.status_label.setVisible(bool(text))
        self.status_label.adjustSize()
        # A failure means there will be no picture at all, so say why on
        # the (black) video area itself where the operator is looking.
        low = text.lower()
        if any(k in low for k in ("fail", "not installed", "lost",
                                  "enter a network")):
            self.video_label.setPixmap(QPixmap())
            self.video_label.setText(text)


class FloatGlass(QWidget):
    """Transparent interaction layer covering a FloatingPanel. It exists
    because the panel's content can be a QWebEngineView (the map), which
    swallows mouse events - so the glass catches them first and hands
    them to the panel for dragging, resizing, and click-to-swap. It also
    paints the panel chrome: gold border, corner tag, resize handles."""

    def __init__(self, panel):
        super().__init__(panel)
        self.panel = panel
        self.setMouseTracking(True)

    def mousePressEvent(self, event):
        self.panel.begin_interaction(event)

    def mouseMoveEvent(self, event):
        self.panel.continue_interaction(event)

    def mouseReleaseEvent(self, event):
        self.panel.end_interaction(event)

    def leaveEvent(self, event):
        self.panel.hover_zone = None
        self.update()

    def wheelEvent(self, event):
        """Scroll anywhere on a floating panel to scale it."""
        notches = event.angleDelta().y() / 120.0
        if notches:
            self.panel.scale_by(self.panel.WHEEL_STEP ** notches)
            event.accept()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        resizing = self.panel.hover_zone not in (None, "move")
        painter.setPen(QPen(QColor(HIT_GOLD), 3 if resizing else 2))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRoundedRect(QRectF(1, 1, w - 2, h - 2), 6, 6)

        if self.panel.tag:
            painter.setFont(QFont("Arial", 8, QFont.Weight.Bold))
            fm = painter.fontMetrics()
            tw = fm.horizontalAdvance(self.panel.tag) + 12
            chip = QRectF(6, h - 22, tw, 16)
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QColor(0, 0, 0, 170))
            painter.drawRoundedRect(chip, 4, 4)
            painter.setPen(QColor(HIT_GOLD))
            painter.drawText(chip, Qt.AlignmentFlag.AlignCenter,
                             self.panel.tag)

        # bottom-right handle: wedge + diagonals, plus ticks marking the
        # other three corners (all four corners resize)
        C = self.panel.CORNER
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(0, 0, 0, 150))
        painter.drawPolygon(QPolygonF([QPointF(w - C, h - 2),
                                       QPointF(w - 2, h - 2),
                                       QPointF(w - 2, h - C)]))
        painter.setPen(QPen(QColor(HIT_GOLD), 1.8))
        for i in (6, 11, 16):
            painter.drawLine(w - i - 3, h - 4, w - 4, h - i - 3)
        painter.setPen(QPen(QColor(HIT_GOLD), 1.4))
        for (cx, cy, dx, dy) in ((3, 3, 1, 1), (w - 3, 3, -1, 1),
                                 (3, h - 3, 1, -1)):
            painter.drawLine(int(cx), int(cy + 9 * dy), int(cx), int(cy))
            painter.drawLine(int(cx), int(cy), int(cx + 9 * dx), int(cy))


class FloatingPanel(QWidget):
    """A draggable, mouse-resizable floating widget hosting one content
    widget (camera video, the map thumbnail, or the horizon).

    - drag the middle to move (kept inside the parent area)
    - drag ANY edge or corner to resize (generous grab zones, so a drag
      aimed near a corner never degrades into a move)
    - scroll the wheel to scale it around its centre
    - press-and-release without moving counts as a CLICK (the camera/map
      thumbnail uses that to swap views)"""
    clicked = pyqtSignal()
    EDGE = 10          # px grab band along each edge
    CORNER = 26        # px corner squares - the easiest target
    CLICK_SLOP = 5     # px of movement still counting as a click
    WHEEL_STEP = 1.12  # scale factor per wheel notch

    _CURSORS = {
        "move": Qt.CursorShape.OpenHandCursor,
        "n": Qt.CursorShape.SizeVerCursor,
        "s": Qt.CursorShape.SizeVerCursor,
        "e": Qt.CursorShape.SizeHorCursor,
        "w": Qt.CursorShape.SizeHorCursor,
        "nw": Qt.CursorShape.SizeFDiagCursor,
        "se": Qt.CursorShape.SizeFDiagCursor,
        "ne": Qt.CursorShape.SizeBDiagCursor,
        "sw": Qt.CursorShape.SizeBDiagCursor,
    }

    def __init__(self, parent, tag="", clickable=True,
                 min_w=140, min_h=110):
        super().__init__(parent)
        self.tag = tag
        self.clickable = clickable
        self.MIN_W, self.MIN_H = min_w, min_h
        self.hover_zone = None
        self._reserve_bottom = 0
        self.content = None
        self._glass = FloatGlass(self)
        self._zone = None          # active drag zone; None when idle
        self._press_global = None
        self._start_geo = None
        self._moved = False
        self.setToolTip("Drag middle to move \u2022 drag any edge or "
                        "corner to resize \u2022 scroll to scale")

    # ---- content management (container swaps camera/map in and out) ----
    def set_content(self, widget, reserve_bottom=0):
        """reserve_bottom: px at the bottom the glass must NOT cover, so
        the content's own buttons (e.g. the camera control strip) stay
        clickable while the rest of the panel drags/resizes/swaps."""
        self._reserve_bottom = reserve_bottom
        if widget is self.content:
            self._layout_children()
            self._glass.raise_()
            return
        self.content = widget
        widget.setParent(self)
        widget.show()
        self._layout_children()
        self._glass.raise_()

    def _layout_children(self):
        if self.content is not None:
            self.content.setGeometry(2, 2, self.width() - 4,
                                     self.height() - 4)
        self._glass.setGeometry(
            0, 0, self.width(),
            max(self.CORNER + 4, self.height() - self._reserve_bottom))

    def resizeEvent(self, event):
        self._layout_children()
        super().resizeEvent(event)

    # ---- which part of the panel is under the cursor ----
    def zone_at(self, pos):
        """'move' or a compass direction naming the resize edge. Corners
        win over edges, so aiming near a corner always resizes both axes
        instead of silently becoming a move."""
        x, y = pos.x(), pos.y()
        w, h = self._glass.width(), self._glass.height()
        C, E = self.CORNER, self.EDGE
        left, right = x <= C, x >= w - C
        top, bottom = y <= C, y >= h - C
        if right and bottom:
            return "se"
        if left and bottom:
            return "sw"
        if right and top:
            return "ne"
        if left and top:
            return "nw"
        if x >= w - E:
            return "e"
        if x <= E:
            return "w"
        if y >= h - E:
            return "s"
        if y <= E:
            return "n"
        return "move"

    # ---- interaction, driven by the glass ----
    def begin_interaction(self, event):
        self._press_global = event.globalPosition().toPoint()
        self._start_geo = self.geometry()
        self._zone = self.zone_at(event.position().toPoint())
        self._moved = False
        self.raise_()
        self._glass.raise_()

    def continue_interaction(self, event):
        pos = event.position().toPoint()
        if self._zone is None:
            zone = self.zone_at(pos)          # idle hover feedback
            if zone != self.hover_zone:
                self.hover_zone = zone
                self._glass.update()
            if zone == "move" and self.clickable:
                self._glass.setCursor(Qt.CursorShape.PointingHandCursor)
            else:
                self._glass.setCursor(self._CURSORS.get(
                    zone, Qt.CursorShape.ArrowCursor))
            return

        delta = event.globalPosition().toPoint() - self._press_global
        if delta.manhattanLength() > self.CLICK_SLOP:
            self._moved = True
        parent = self.parentWidget()
        g = self._start_geo
        if self._zone == "move":
            x = max(0, min(g.x() + delta.x(), parent.width() - g.width()))
            y = max(0, min(g.y() + delta.y(), parent.height() - g.height()))
            self.move(x, y)
            return

        # resize: each named edge moves independently; left/top edges also
        # shift the origin. Every result is clamped to this panel's
        # minimum and to the parent's bounds.
        x, y, w, h = g.x(), g.y(), g.width(), g.height()
        if "e" in self._zone:
            w = min(g.width() + delta.x(), parent.width() - g.x())
        if "s" in self._zone:
            h = min(g.height() + delta.y(), parent.height() - g.y())
        if "w" in self._zone:
            new_x = max(0, min(g.x() + delta.x(), g.right() - self.MIN_W))
            w = g.right() - new_x + 1
            x = new_x
        if "n" in self._zone:
            new_y = max(0, min(g.y() + delta.y(), g.bottom() - self.MIN_H))
            h = g.bottom() - new_y + 1
            y = new_y
        self.setGeometry(x, y, max(self.MIN_W, w), max(self.MIN_H, h))

    def end_interaction(self, event):
        was_click = (self._zone == "move" and not self._moved)
        self._zone = None
        if was_click and self.clickable:
            self.clicked.emit()

    def scale_by(self, factor):
        """Grow/shrink around the panel's own centre (mouse wheel), then
        clamp so it stays fully inside the map area."""
        parent = self.parentWidget()
        if parent is None:
            return
        g = self.geometry()
        cx, cy = g.center().x(), g.center().y()
        w = max(self.MIN_W, min(int(g.width() * factor), parent.width()))
        h = max(self.MIN_H, min(int(g.height() * factor), parent.height()))
        x = max(0, min(cx - w // 2, parent.width() - w))
        y = max(0, min(cy - h // 2, parent.height() - h))
        self.setGeometry(x, y, w, h)


class MapOverlayContainer(QWidget):
    """The Data tab's main area. The map or the camera video fills it;
    the other floats as a live thumbnail, and the artificial horizon
    floats as a second panel over the map. Both floating panels can be
    dragged anywhere and resized from their bottom-right grip; clicking
    the camera/map thumbnail (without dragging) swaps the two views.
    The HDOP and info boxes keep floating along the bottom edge."""

    def __init__(self, map_view, camera_view, horizon_widget,
                 hdop_box, info_box):
        super().__init__()
        self.map_view = map_view
        self.camera_view = camera_view
        self.hdop_box = hdop_box
        self.hdop_box.setParent(self)
        self.info_box = info_box
        self.info_box.setParent(self)

        self.camera_is_main = False   # start: map big, camera floating

        # camera thumbnail: wide enough for the 4-button control strip
        self.pip_panel = FloatingPanel(self, clickable=True,
                                       min_w=210, min_h=150)
        self.pip_panel.clicked.connect(self.swap_views)
        # horizon: square-ish minimum so the compass and tapes stay legible
        self.horizon_panel = FloatingPanel(self, tag="HORIZON",
                                           clickable=False,
                                           min_w=150, min_h=150)
        self.horizon_panel.set_content(horizon_widget)
        self._panels_placed = False

    def swap_views(self):
        self.camera_is_main = not self.camera_is_main
        self._apply()

    def _apply(self):
        if self.camera_is_main:
            main, thumb = self.camera_view, self.map_view
            self.pip_panel.tag = "MAP"
        else:
            main, thumb = self.map_view, self.camera_view
            self.pip_panel.tag = "CAMERA"
        main.setParent(self)
        main.setGeometry(0, 0, self.width(), self.height())
        main.show()
        main.lower()
        reserve = (thumb.STRIP_H if isinstance(thumb, CameraView) else 0)
        self.pip_panel.set_content(thumb, reserve_bottom=reserve)
        self.pip_panel.raise_()
        self.horizon_panel.raise_()
        # telemetry boxes stay on top of everything
        self.hdop_box.adjustSize()
        self.hdop_box.move(10, self.height() - self.hdop_box.height() - 10)
        self.hdop_box.raise_()
        self.info_box.adjustSize()
        self.info_box.move((self.width() - self.info_box.width()) // 2,
                           self.height() - self.info_box.height() - 10)
        self.info_box.raise_()

    def _clamp_panel(self, panel):
        """Keep a floating panel fully inside after the window resizes,
        honouring that panel's own minimum size."""
        w = min(panel.width(), max(panel.MIN_W, self.width() - 20))
        h = min(panel.height(), max(panel.MIN_H, self.height() - 20))
        x = max(0, min(panel.x(), self.width() - w))
        y = max(0, min(panel.y(), self.height() - h))
        panel.setGeometry(x, y, w, h)

    def resizeEvent(self, event):
        if not self._panels_placed and self.width() > 50:
            # first real layout: camera thumbnail top-right,
            # horizon top-left (both movable from here on)
            self.pip_panel.setGeometry(self.width() - 240, 10, 230, 140)
            self.horizon_panel.setGeometry(10, 10, 200, 200)
            self._panels_placed = True
        self._clamp_panel(self.pip_panel)
        self._clamp_panel(self.horizon_panel)
        self._apply()
        if event is not None:
            super().resizeEvent(event)

    def showEvent(self, event):
        self.resizeEvent(None)
        super().showEvent(event)


class MissionPlannerWindow(QMainWindow):
    """Standalone mission planning window: click-to-add waypoints on a map,
    edit them, and Read/Write missions to the vehicle or Load/Save them
    to a file - matching real Mission Planner's Plan screen workflow."""

    def __init__(self, main_app):
        super().__init__()
        self.main_app = main_app  # gives access to main_app.mav_thread
        self.setWindowTitle("HIT - Mission Planning")
        self.resize(1100, 700)
        self.waypoints = []
        self._last_click_seq = 0
        self.map_ready = False

        central = QWidget()
        self.setCentralWidget(central)
        layout = QHBoxLayout(central)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)
        central.setStyleSheet(f"background-color: {BG};")

        self.map_view = QWebEngineView()
        self.map_view.setHtml(build_plan_map_html())
        self.map_view.loadFinished.connect(self._on_map_loaded)
        layout.addWidget(self.map_view, stretch=2)

        right = QVBoxLayout()
        heading = QLabel("MISSION WAYPOINTS")
        heading.setStyleSheet(f"color: {HIT_RED}; font-size: 12px; font-weight: bold; letter-spacing: 1px;")
        right.addWidget(heading)

        hint = QLabel("Click on the map to add a waypoint.")
        hint.setWordWrap(True)
        hint.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        right.addWidget(hint)

        self.wp_table = QTableWidget(0, 4)
        self.wp_table.setHorizontalHeaderLabels(["#", "Latitude", "Longitude", "Altitude (m)"])
        self.wp_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.wp_table.setStyleSheet(self._table_style())
        self.wp_table.itemChanged.connect(self._on_wp_table_edited)
        self.wp_table.itemSelectionChanged.connect(self._on_wp_selected)
        right.addWidget(self.wp_table, stretch=1)

        # Selected waypoint detail fields
        detail_frame = QFrame()
        detail_frame.setStyleSheet(f"background-color: {PANEL}; border: 1px solid {PANEL_EDGE}; border-radius: 6px;")
        detail_layout = QGridLayout(detail_frame)
        detail_layout.addWidget(self._field_label("Latitude"), 0, 0)
        self.detail_lat_edit = QLineEdit()
        self.detail_lat_edit.setReadOnly(True)
        self.detail_lat_edit.setStyleSheet(self._edit_style())
        detail_layout.addWidget(self.detail_lat_edit, 0, 1)
        detail_layout.addWidget(self._field_label("Longitude"), 1, 0)
        self.detail_lon_edit = QLineEdit()
        self.detail_lon_edit.setReadOnly(True)
        self.detail_lon_edit.setStyleSheet(self._edit_style())
        detail_layout.addWidget(self.detail_lon_edit, 1, 1)
        detail_layout.addWidget(self._field_label("Altitude"), 2, 0)
        self.detail_alt_edit = QLineEdit()
        self.detail_alt_edit.setStyleSheet(self._edit_style())
        self.detail_alt_edit.editingFinished.connect(self._on_detail_alt_edited)
        detail_layout.addWidget(self.detail_alt_edit, 2, 1)
        right.addWidget(detail_frame)

        clear_row = QHBoxLayout()
        clear_row.addWidget(self._make_button("Clear All", self.clear_waypoints))
        right.addLayout(clear_row)

        # Vehicle mission Read/Write
        rw_row = QHBoxLayout()
        rw_row.addWidget(self._make_button("Read", self.read_mission))
        rw_row.addWidget(self._make_button("Write", self.write_mission))
        right.addLayout(rw_row)

        # File Load/Save
        file_row = QHBoxLayout()
        self.file_path_edit = QLineEdit()
        self.file_path_edit.setPlaceholderText("mission.json")
        self.file_path_edit.setStyleSheet(self._edit_style())
        browse_btn = self._make_button("...", self.browse_file)
        browse_btn.setFixedWidth(30)
        file_row.addWidget(self.file_path_edit, stretch=1)
        file_row.addWidget(browse_btn)
        right.addLayout(file_row)

        load_save_row = QHBoxLayout()
        load_save_row.addWidget(self._make_button("Load Mission", self.load_mission_file))
        load_save_row.addWidget(self._make_button("Save Mission", self.save_mission_file))
        right.addLayout(load_save_row)

        self.status_label = QLabel("No waypoints yet")
        self.status_label.setWordWrap(True)
        self.status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px;")
        right.addWidget(self.status_label)

        right_widget = QWidget()
        right_widget.setLayout(right)
        right_widget.setFixedWidth(320)
        layout.addWidget(right_widget)

        self.click_poll_timer = QTimer(self)
        self.click_poll_timer.timeout.connect(self._poll_map_click)
        self.click_poll_timer.start(400)

    # ----- small style helpers (mirroring the main window's look) --------
    def _field_label(self, text):
        lbl = QLabel(text)
        lbl.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px;")
        return lbl

    def _edit_style(self):
        return (
            f"QLineEdit {{ background-color: {PANEL}; color: {TEXT}; border: 1px solid {PANEL_EDGE};"
            f" border-radius: 4px; padding: 4px 6px; font-size: 12px; }}"
        )

    def _table_style(self):
        return (
            f"QTableWidget {{ background-color: {PANEL}; color: {TEXT}; border: 1px solid {PANEL_EDGE};"
            f" gridline-color: {PANEL_EDGE}; font-size: 11px; }}"
            f"QHeaderView::section {{ background-color: #17140F; color: {HIT_GOLD}; border: none;"
            f" padding: 5px; font-size: 10px; font-weight: bold; }}"
            f"QTableWidget::item:selected {{ background-color: {HIT_RED}; }}"
        )

    def _make_button(self, text, handler):
        btn = QPushButton(text)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.clicked.connect(handler)
        btn.setStyleSheet(
            f"QPushButton {{ background-color: {HIT_RED}; color: {TEXT};"
            f" padding: 8px; border-radius: 6px; font-size: 12px; font-weight: bold; }}"
            f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}"
            f"QPushButton:pressed {{ background-color: #8A1414; }}"
        )
        return btn

    # ----- map interaction --------------------------------------------------
    def _on_map_loaded(self, ok):
        self.map_ready = ok
        if ok and self.waypoints:
            for idx, wp in enumerate(self.waypoints, start=1):
                self.map_view.page().runJavaScript(f"addWaypointMarker({idx}, {wp['lat']}, {wp['lon']});")

    def _poll_map_click(self):
        if not self.map_ready or not self.isVisible():
            return
        self.map_view.page().runJavaScript("getLastClick();", self._handle_click_result)

    def _handle_click_result(self, result_json):
        if not result_json:
            return
        try:
            data = json.loads(result_json)
        except (TypeError, ValueError):
            return
        if data.get("seq", 0) != self._last_click_seq and data.get("seq", 0) > 0:
            self._last_click_seq = data["seq"]
            self.add_waypoint(data["lat"], data["lon"])

    # ----- waypoint list management ------------------------------------------
    def add_waypoint(self, lat, lon, alt=20.0):
        self.waypoints.append({"lat": lat, "lon": lon, "alt": alt})
        self._refresh_wp_table()
        if self.map_ready:
            idx = len(self.waypoints)
            self.map_view.page().runJavaScript(f"addWaypointMarker({idx}, {lat}, {lon});")
        self.status_label.setText(f"{len(self.waypoints)} waypoint(s)")

    def _refresh_wp_table(self):
        self.wp_table.blockSignals(True)
        self.wp_table.setRowCount(len(self.waypoints))
        for i, wp in enumerate(self.waypoints):
            idx_item = QTableWidgetItem(str(i + 1))
            idx_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
            self.wp_table.setItem(i, 0, idx_item)
            lat_item = QTableWidgetItem(f"{wp['lat']:.6f}")
            lat_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
            self.wp_table.setItem(i, 1, lat_item)
            lon_item = QTableWidgetItem(f"{wp['lon']:.6f}")
            lon_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
            self.wp_table.setItem(i, 2, lon_item)
            self.wp_table.setItem(i, 3, QTableWidgetItem(str(wp["alt"])))
        self.wp_table.blockSignals(False)

    def _on_wp_table_edited(self, item):
        if item.column() == 3:
            row = item.row()
            try:
                self.waypoints[row]["alt"] = float(item.text())
            except (ValueError, IndexError):
                pass

    def _on_wp_selected(self):
        rows = self.wp_table.selectionModel().selectedRows()
        if not rows:
            return
        row = rows[0].row()
        if 0 <= row < len(self.waypoints):
            wp = self.waypoints[row]
            self.detail_lat_edit.setText(f"{wp['lat']:.6f}")
            self.detail_lon_edit.setText(f"{wp['lon']:.6f}")
            self.detail_alt_edit.setText(str(wp["alt"]))
            self._selected_row = row

    def _on_detail_alt_edited(self):
        row = getattr(self, "_selected_row", None)
        if row is None or not (0 <= row < len(self.waypoints)):
            return
        try:
            self.waypoints[row]["alt"] = float(self.detail_alt_edit.text())
            self._refresh_wp_table()
        except ValueError:
            pass

    def clear_waypoints(self):
        self.waypoints = []
        self._refresh_wp_table()
        if self.map_ready:
            self.map_view.page().runJavaScript("clearWaypointMarkers();")
        self.status_label.setText("No waypoints yet")

    # ----- Read / Write mission to the vehicle -------------------------------
    def write_mission(self):
        mav_thread = self.main_app.mav_thread
        if mav_thread is None:
            self.status_label.setText("Not connected - cannot write")
            return
        if not self.waypoints:
            self.status_label.setText("Add at least one waypoint first")
            return
        reply = QMessageBox.question(
            self, "Confirm Write",
            f"Write {len(self.waypoints)} waypoint(s) to the vehicle?\n\n"
            f"This replaces any mission currently on the vehicle.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        )
        if reply != QMessageBox.StandardButton.Yes:
            return
        mav_thread.queue_mission_upload(list(self.waypoints))
        self.status_label.setText("Writing...")

    def read_mission(self):
        mav_thread = self.main_app.mav_thread
        if mav_thread is None:
            self.status_label.setText("Not connected - cannot read")
            return
        mav_thread.queue_mission_download()
        self.status_label.setText("Reading mission from vehicle...")

    def on_mission_status(self, text):
        self.status_label.setText(text)

    def on_mission_downloaded(self, waypoints):
        self.waypoints = waypoints
        self._refresh_wp_table()
        if self.map_ready:
            self.map_view.page().runJavaScript("clearWaypointMarkers();")
            for idx, wp in enumerate(self.waypoints, start=1):
                self.map_view.page().runJavaScript(f"addWaypointMarker({idx}, {wp['lat']}, {wp['lon']});")
        self.status_label.setText(f"{len(waypoints)} waypoint(s) read from vehicle")

    # ----- Load / Save mission file ------------------------------------------
    def browse_file(self):
        path, _ = QFileDialog.getOpenFileName(self, "Choose mission file", "", "Mission files (*.json);;All files (*)")
        if path:
            self.file_path_edit.setText(path)

    def load_mission_file(self):
        path = self.file_path_edit.text().strip()
        if not path:
            self.status_label.setText("Enter or browse a file path first")
            return
        try:
            with open(path, "r") as f:
                data = json.load(f)
            self.waypoints = [{"lat": wp["lat"], "lon": wp["lon"], "alt": wp["alt"]} for wp in data]
            self._refresh_wp_table()
            if self.map_ready:
                self.map_view.page().runJavaScript("clearWaypointMarkers();")
                for idx, wp in enumerate(self.waypoints, start=1):
                    self.map_view.page().runJavaScript(f"addWaypointMarker({idx}, {wp['lat']}, {wp['lon']});")
            self.status_label.setText(f"Loaded {len(self.waypoints)} waypoint(s) from file")
        except Exception as e:
            self.status_label.setText(f"Failed to load file: {e}")

    def save_mission_file(self):
        path = self.file_path_edit.text().strip()
        if not path:
            self.status_label.setText("Enter or browse a file path first")
            return
        if not self.waypoints:
            self.status_label.setText("No waypoints to save")
            return
        try:
            if not path.lower().endswith(".json"):
                path += ".json"
                self.file_path_edit.setText(path)
            with open(path, "w") as f:
                json.dump(self.waypoints, f, indent=2)
            self.status_label.setText(f"Saved {len(self.waypoints)} waypoint(s) to file")
        except Exception as e:
            self.status_label.setText(f"Failed to save file: {e}")


class GroundControlStation(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("HIT - Ground Control Station")
        self.resize(1300, 820)
        self.mav_thread = None
        self.map_ready = False
        self.current_layer = "street"
        self.armed = None
        self.mode_buttons = {}
        self.mission_planner_window = None
        self.param_rows = {}
        self.current_mode_name = None
        self.last_gps_sats = None
        self.last_hdop = None
        self.last_battery = None
        self.last_known_params = {}
        self.current_theme = "night"

        here = os.path.dirname(os.path.abspath(__file__))
        tiles_dir = os.path.join(here, "map_tiles")
        self.tile_server = LocalTileServer(here, LOCAL_TILE_PORT)
        self.tile_server.start()
        self.tiles_available = os.path.isdir(tiles_dir) and len(os.listdir(tiles_dir)) > 0
        self.leaflet_available = os.path.isfile(os.path.join(here, "leaflet", "leaflet.js")) and \
            os.path.isfile(os.path.join(here, "leaflet", "leaflet.css"))

        self._build_central_widget()

    def _build_central_widget(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_header())
        root.addWidget(self._build_tab_bar())

        self.main_stack = QStackedWidget()
        self.main_stack.addWidget(self._build_data_tab())
        self.main_stack.addWidget(self._build_plan_tab())
        self.main_stack.addWidget(self._build_parameter_tab())
        root.addWidget(self.main_stack, stretch=1)

        status_parts = ["Disconnected"]
        if self.tiles_available:
            status_parts.append("Offline map tiles loaded")
        else:
            status_parts.append("No offline map tiles - run download_tiles.py once")
        if not self.leaflet_available:
            status_parts.append("No offline map library - run download_leaflet.py once")
        self.statusBar().showMessage("  |  ".join(status_parts))
        self.setStyleSheet(f"background-color: {BG};")

    # ----- Header ------------------------------------------------------------
    def _build_header(self):
        header = QWidget()
        header.setFixedHeight(76)
        header.setStyleSheet(f"background-color: {PANEL};")
        layout = QHBoxLayout(header)
        layout.setContentsMargins(16, 8, 16, 8)

        logo_label = QLabel()
        pixmap = self._load_logo()
        if pixmap is not None:
            logo_label.setPixmap(pixmap.scaledToHeight(48, Qt.TransformationMode.SmoothTransformation))
        layout.addWidget(logo_label)

        title = QLabel("HEAVY INDUSTRIES TAXILA")
        title.setStyleSheet(f"color: {TEXT}; font-size: 17px; font-weight: bold; margin-left: 12px;")
        # Red rule under the company name: the accent now belongs to the
        # title lockup instead of running the whole width of the header.
        title_rule = QFrame()
        title_rule.setFixedHeight(3)
        title_rule.setStyleSheet(
            f"background-color: {HIT_RED}; border: none; margin-left: 12px;")
        subtitle = QLabel("Ground Control Station")
        subtitle.setStyleSheet(f"color: {HIT_GOLD}; font-size: 11px; margin-left: 12px;")
        text_box = QVBoxLayout()
        text_box.setSpacing(0)
        text_box.addWidget(title)
        text_box.addWidget(title_rule)
        text_box.addSpacing(3)
        text_box.addWidget(subtitle)
        layout.addLayout(text_box)
        layout.addStretch()

        # ---- connection cluster -------------------------------------
        # A single row, all controls 32 px tall so they share a baseline.
        # The middle slot swaps between two field sets via a QStackedWidget:
        #   Serial -> COM + Baud        (page 0)
        #   TCP/UDP -> IP + Port        (page 1)
        # so only the fields that apply to the chosen Type are ever shown.
        FIELD_H = 32
        vcenter = Qt.AlignmentFlag.AlignVCenter

        cluster = QHBoxLayout()
        cluster.setSpacing(6)
        cluster.setContentsMargins(0, 0, 0, 0)

        cluster.addWidget(self._field_label("Type"))
        self.conn_type_combo = QComboBox()
        self.conn_type_combo.addItems(
            ["Serial (COM + Baud)", "Network (TCP)", "Network (UDP)"])
        self.conn_type_combo.setCurrentIndex(1)
        self.conn_type_combo.setFixedHeight(FIELD_H)
        self.conn_type_combo.setStyleSheet(self._combo_style())
        self.conn_type_combo.currentIndexChanged.connect(
            self._on_conn_type_changed)
        cluster.addWidget(self.conn_type_combo)

        # --- page 0: Serial (COM + Baud) ---
        serial_page = QWidget()
        serial_row = QHBoxLayout(serial_page)
        serial_row.setContentsMargins(0, 0, 0, 0)
        serial_row.setSpacing(6)
        self.com_edit = QLineEdit("COM3")
        self.com_edit.setFixedWidth(90)
        self.com_edit.setFixedHeight(FIELD_H)
        self.com_edit.setStyleSheet(self._edit_style())
        serial_row.addWidget(self._field_label("COM"))
        serial_row.addWidget(self.com_edit)
        # Baud is a selection list (still editable for unusual radio rates)
        self.baud_combo = QComboBox()
        self.baud_combo.setEditable(True)
        self.baud_combo.addItems(["9600", "19200", "38400", "57600",
                                  "115200", "230400", "460800", "921600"])
        self.baud_combo.setCurrentText("57600")
        self.baud_combo.setFixedWidth(80)
        self.baud_combo.setFixedHeight(FIELD_H)
        self.baud_combo.setStyleSheet(self._combo_style())
        serial_row.addWidget(self._field_label("Baud"))
        serial_row.addWidget(self.baud_combo)

        # --- page 1: Network (IP + Port) ---
        net_page = QWidget()
        net_row = QHBoxLayout(net_page)
        net_row.setContentsMargins(0, 0, 0, 0)
        net_row.setSpacing(6)
        self.ip_edit = QLineEdit("127.0.0.1")
        self.ip_edit.setFixedWidth(120)
        self.ip_edit.setFixedHeight(FIELD_H)
        self.ip_edit.setStyleSheet(self._edit_style())
        net_row.addWidget(self._field_label("IP"))
        net_row.addWidget(self.ip_edit)
        self.port_edit = QLineEdit("5762")
        self.port_edit.setFixedWidth(70)
        self.port_edit.setFixedHeight(FIELD_H)
        self.port_edit.setStyleSheet(self._edit_style())
        net_row.addWidget(self._field_label("Port"))
        net_row.addWidget(self.port_edit)

        self.conn_fields_stack = QStackedWidget()
        self.conn_fields_stack.setFixedHeight(FIELD_H)
        self.conn_fields_stack.addWidget(serial_page)   # index 0
        self.conn_fields_stack.addWidget(net_page)      # index 1
        # size the stack to whichever page is wider so nothing clips
        self.conn_fields_stack.setMinimumWidth(
            max(serial_page.sizeHint().width(),
                net_page.sizeHint().width()))
        cluster.addWidget(self.conn_fields_stack)

        # Connect + Arm now live in the tab bar (in front of the Data /
        # Plan / Parameter buttons) - see _build_tab_bar. The header keeps
        # only the connection SETUP fields.

        # Street/satellite switching lives ON the map, under the zoom
        # buttons (see the LayerControl in build_map_html), so there is
        # only one control and it can never disagree with the map.
        theme_label = "Day Mode" if self.current_theme == "night" else "Night Mode"
        self.theme_toggle_btn = QPushButton(theme_label)
        self.theme_toggle_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.theme_toggle_btn.clicked.connect(self.toggle_theme)
        self.theme_toggle_btn.setFixedHeight(FIELD_H)
        self.theme_toggle_btn.setStyleSheet(self._tab_button_style(active=False))
        cluster.addWidget(self.theme_toggle_btn)

        layout.addLayout(cluster)
        self._on_conn_type_changed(self.conn_type_combo.currentIndex())
        return header

    def _field_label(self, text):
        lbl = QLabel(text)
        lbl.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px; margin-left: 8px;")
        return lbl

    def _combo_style(self):
        return (
            f"QComboBox {{ background-color: {PANEL}; color: {TEXT}; border: 1px solid {PANEL_EDGE};"
            f" border-radius: 4px; padding: 4px 6px; font-size: 12px; }}"
            f"QComboBox QAbstractItemView {{ background-color: {PANEL}; color: {TEXT};"
            f" selection-background-color: {HIT_RED}; selection-color: white;"
            f" border: 1px solid {PANEL_EDGE}; outline: none; }}"
        )

    def _edit_style(self):
        return (
            f"QLineEdit {{ background-color: {PANEL}; color: {TEXT}; border: 1px solid {PANEL_EDGE};"
            f" border-radius: 4px; padding: 4px 6px; font-size: 12px; }}"
        )

    def _table_style(self):
        return (
            f"QTableWidget {{ background-color: {PANEL}; color: {TEXT}; border: 1px solid {PANEL_EDGE};"
            f" gridline-color: {PANEL_EDGE}; font-size: 11px; }}"
            f"QHeaderView::section {{ background-color: #17140F; color: {HIT_GOLD}; border: none;"
            f" padding: 5px; font-size: 10px; font-weight: bold; }}"
            f"QTableWidget::item:selected {{ background-color: {HIT_RED}; }}"
        )

    def _on_conn_type_changed(self, index):
        """Show ONLY the fields for the chosen link:
        Serial -> COM + Baud (page 0); TCP/UDP -> IP + Port (page 1)."""
        self.conn_fields_stack.setCurrentIndex(0 if index == 0 else 1)

    def _load_logo(self):
        here = os.path.dirname(os.path.abspath(__file__))
        for path in [os.path.join(here, "assets", "hit_logo.png"),
                     os.path.join(here, "hit_logo.png")]:
            if os.path.exists(path):
                pm = QPixmap(path)
                if not pm.isNull():
                    return pm
        return None

    # ----- Tab bar -------------------------------------------------------------
    def _build_tab_bar(self):
        """Navigation on the LEFT (Data / Plan / Parameter - these switch
        tabs), flight ACTIONS on the RIGHT (Connect, Arm - these command
        the vehicle). Keeping the two groups on opposite sides stops an
        operator confusing a tab change with an arm command."""
        bar = QWidget()
        bar.setFixedHeight(44)
        bar.setStyleSheet("background-color: #17140F;")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(10, 4, 10, 4)
        layout.setSpacing(6)

        TAB_H = 32

        # ---- LEFT: tab labels ----
        self.tab_buttons = []
        for i, name in enumerate(["Data", "Plan", "Parameter"]):
            btn = QPushButton(name)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setStyleSheet(self._tab_button_style(active=(i == 0)))
            btn.clicked.connect(lambda checked, idx=i: self._switch_tab(idx))
            layout.addWidget(btn)
            self.tab_buttons.append(btn)

        # push the action buttons to the far right
        layout.addStretch()

        # ---- RIGHT: flight actions ----
        self.connect_status_label = QLabel("\u25CF Disconnected")
        self.connect_status_label.setStyleSheet(
            f"color: {TEXT_MUTED}; font-size: 9px;")
        layout.addWidget(self.connect_status_label)

        self.connect_btn = self._make_button("Connect", self.toggle_connection)
        self.connect_btn.setFixedSize(96, TAB_H)
        layout.addWidget(self.connect_btn)

        # ONE button: arms when disarmed, disarms when armed. Label and
        # colour always advertise the ACTION a click performs, driven by
        # the real armed state from HEARTBEAT (_refresh_arm_button).
        self.arm_btn = self._make_button("Arm", self.toggle_arm)
        self.arm_btn.setFixedSize(96, TAB_H)
        layout.addWidget(self.arm_btn)

        self.arm_status_label = QLabel("--")
        self.arm_status_label.setStyleSheet(
            f"color: {TEXT_MUTED}; font-size: 9px;")
        layout.addWidget(self.arm_status_label)

        return bar

    def _tab_button_style(self, active):
        if active:
            return (
                f"QPushButton {{ background-color: {HIT_RED}; color: white; border: none;"
                f" padding: 5px 16px; border-radius: 4px; font-size: 12px; font-weight: bold; }}"
            )
        return (
            f"QPushButton {{ background-color: transparent; color: {TEXT_MUTED}; border: none;"
            f" padding: 5px 16px; border-radius: 4px; font-size: 12px; }}"
            f"QPushButton:hover {{ background-color: {PANEL}; color: {TEXT}; }}"
        )

    def _switch_tab(self, index):
        self.main_stack.setCurrentIndex(index)
        for i, btn in enumerate(self.tab_buttons):
            btn.setStyleSheet(self._tab_button_style(active=(i == index)))

    def toggle_arm(self):
        """One button for both actions: what it does depends on the
        vehicle's real armed state, so the operator never has to pick
        between two buttons (or hit the wrong one)."""
        if self.armed:
            self.send_disarm()
        else:
            self.send_arm()

    def _refresh_arm_button(self):
        """Keep the single button showing what a click will DO next: an
        armed vehicle offers 'Disarm'. Colour follows too - gold while
        armed (the state that needs attention), red when it will arm."""
        if not hasattr(self, "arm_btn"):
            return
        if self.armed:
            self.arm_btn.setText("Disarm")
            self.arm_btn.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_GOLD}; color: #12100F;"
                f" padding: 8px; border-radius: 6px; font-size: 12px;"
                f" font-weight: bold; }}"
                f"QPushButton:hover {{ background-color: #E5C43A; }}")
        else:
            self.arm_btn.setText("Arm")
            self.arm_btn.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_RED}; color: {TEXT};"
                f" padding: 8px; border-radius: 6px; font-size: 12px;"
                f" font-weight: bold; }}"
                f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}"
                f"QPushButton:pressed {{ background-color: #8A1414; }}")

    def _poll_map_layer(self):
        """The map's own control can change the layer without Python
        knowing. Read it back so a Day/Night rebuild restores the layer
        the operator was actually looking at."""
        if not self.map_ready:
            return
        self.map_view.page().runJavaScript(
            "activeLayer;", self._store_map_layer)

    def _store_map_layer(self, name):
        if name in ("street", "satellite"):
            self.current_layer = name

    def set_map_layer(self, name):
        """Called by the map's own LayerControl (via the URL bridge) and
        on rebuild, so Python and the map stay in agreement."""
        self.current_layer = name
        if self.map_ready:
            self.map_view.page().runJavaScript(f"setLayer('{name}');")

    def toggle_theme(self):
        if self.current_theme == "night":
            self.current_theme = "day"
            apply_theme_palette(DAY_THEME)
        else:
            self.current_theme = "night"
            apply_theme_palette(NIGHT_THEME)
        self._rebuild_ui()

    def _rebuild_ui(self):
        """Rebuild the whole UI with the current color palette, without
        losing connection, waypoints, or entered field values. The
        connection thread (self.mav_thread) is untouched - only the visual
        widgets are recreated, so a live connection keeps working through
        a theme switch."""
        # Snapshot values that live inside widgets we're about to replace
        conn_type_idx = self.conn_type_combo.currentIndex()
        com_text = self.com_edit.text()
        baud_text = self.baud_combo.currentText()
        ip_text = self.ip_edit.text()
        port_text = self.port_edit.text()
        current_tab = self.main_stack.currentIndex()
        map_layer = self.current_layer

        self._build_central_widget()

        # Restore the snapshotted values into the freshly built widgets
        self.conn_type_combo.setCurrentIndex(conn_type_idx)
        self.com_edit.setText(com_text)
        self.baud_combo.setCurrentText(baud_text)
        self.ip_edit.setText(ip_text)
        self.port_edit.setText(port_text)
        self._switch_tab(current_tab)
        self.current_layer = map_layer

        # Restore connection-related status (thread itself never stopped)
        if self.mav_thread is not None:
            self.connect_btn.setText("Disconnect")
            self.connect_status_label.setText("\u25CF Connected")
            self.connect_status_label.setStyleSheet(f"color: {HIT_GOLD}; font-size: 9px;")

        # Re-populate the parameter table from the last known values
        self.param_rows = {}
        for name, value in self.last_known_params.items():
            self.on_param_received(name, value)

    # ----- Data tab --------------------------------------------------------
    def _build_data_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        self.map_view = QWebEngineView()
        self.map_view.setHtml(build_map_html())
        self.map_view.loadFinished.connect(self._on_map_loaded)

        self.hdop_box = OverlayBox(["HDOP", "Sat"])
        # Lat/Lon/Alt/Battery as a 4-cell grid across the map's bottom
        self.info_box = GridOverlayBox(
            ["Latitude", "Longitude", "Altitude", "Battery"], columns=4)

        # Camera lives ON the map area as a floating widget carrying its
        # own controls; click it to make it fullscreen (map becomes the
        # thumbnail). No sidebar: the map now uses the full width.
        self.camera_view = CameraView()
        self.camera_video_label = self.camera_view.video_label
        self.camera_status_label = self.camera_view.status_label
        self.camera_connect_btn = self.camera_view.connect_btn
        self.record_btn = self.camera_view.record_btn
        self.snapshot_btn = self.camera_view.photo_btn
        self.camera_view.connect_btn.clicked.connect(self.toggle_camera)
        self.camera_view.photo_btn.clicked.connect(self.take_photo)
        self.camera_view.record_btn.clicked.connect(self.toggle_recording)
        self.camera_view.settings_btn.clicked.connect(self.open_camera_settings)
        self._build_camera_settings_dialog()
        # Connect to whatever video source is available, without waiting
        # for the operator: probing happens on a worker thread shortly
        # after the window appears.
        self.camera_probe = None
        QTimer.singleShot(1200, self.start_camera_autodetect)
        # the artificial horizon floats over the map as a panel too
        self.horizon_widget = AttitudeIndicator()

        self.map_container = MapOverlayContainer(
            self.map_view, self.camera_view, self.horizon_widget,
            self.hdop_box, self.info_box)
        map_container = self.map_container
        map_container.setMinimumHeight(300)

        top_row = QHBoxLayout()
        top_row.setSpacing(8)
        left_column = QVBoxLayout()
        left_column.setSpacing(8)
        left_column.addWidget(self._build_actions_panel())
        left_column.addWidget(self._build_flight_modes_panel())
        top_row.addLayout(left_column)
        # map takes ALL remaining width - no right sidebar
        top_row.addWidget(map_container, stretch=1)

        layout.addLayout(top_row, stretch=1)
        return tab

    def _on_map_loaded(self, ok):
        self.map_ready = ok
        # keep Python's copy of the active layer in step with the map's
        # own SAT/MAP control (cheap: one property read per second)
        if ok:
            if getattr(self, "_layer_timer", None) is None:
                self._layer_timer = QTimer(self)
                self._layer_timer.timeout.connect(self._poll_map_layer)
                self._layer_timer.start(1000)
            self.set_map_layer(self.current_layer)

    def _panel_frame(self, title):
        frame = QFrame()
        frame.setStyleSheet(f"background-color: {PANEL}; border: 1px solid {PANEL_EDGE}; border-radius: 8px;")
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(10, 6, 10, 6)
        if title:
            heading = QLabel(title)
            heading.setStyleSheet(f"color: {HIT_RED}; font-size: 10px; font-weight: bold; letter-spacing: 1px; border: none;")
            layout.addWidget(heading)
        return frame, layout

    def _build_actions_panel(self):
        frame, layout = self._panel_frame("ACTIONS")
        frame.setFixedWidth(150)

        takeoff_row = QHBoxLayout()
        takeoff_row.setSpacing(3)
        takeoff_btn = QPushButton("Takeoff")
        takeoff_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        takeoff_btn.setStyleSheet(self._mode_button_style(active=False))
        takeoff_btn.clicked.connect(self.send_takeoff)
        self.takeoff_alt_edit = QLineEdit(DEFAULT_TAKEOFF_ALT_M)
        self.takeoff_alt_edit.setFixedWidth(36)
        self.takeoff_alt_edit.setStyleSheet(self._edit_style())
        takeoff_row.addWidget(takeoff_btn, stretch=1)
        takeoff_row.addWidget(self.takeoff_alt_edit)
        layout.addLayout(takeoff_row)
        layout.addSpacing(4)

        for mode_name in ("QLAND", "QRTL"):
            btn = QPushButton(MODE_DISPLAY_NAMES.get(mode_name, mode_name))
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setStyleSheet(self._mode_button_style(active=False))
            btn.clicked.connect(lambda checked, m=mode_name: self.set_flight_mode(m))
            layout.addWidget(btn)
            self.mode_buttons.setdefault(mode_name, []).append(btn)

        layout.addStretch()
        return frame

    def _build_flight_modes_panel(self):
        frame, layout = self._panel_frame("FLIGHT MODES")
        frame.setFixedWidth(150)
        for mode_name in MODE_LIST:
            btn = QPushButton(MODE_DISPLAY_NAMES.get(mode_name, mode_name))
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setStyleSheet(self._mode_button_style(active=False))
            btn.clicked.connect(lambda checked, m=mode_name: self.set_flight_mode(m))
            layout.addWidget(btn)
            self.mode_buttons.setdefault(mode_name, []).append(btn)
        layout.addStretch()
        return frame

    def _mode_button_style(self, active):
        if active:
            return (
                f"QPushButton {{ background-color: {HIT_RED}; color: white; border: none;"
                f" padding: 5px; border-radius: 4px; font-size: 10px; font-weight: bold; }}"
            )
        return (
            f"QPushButton {{ background-color: #2A2624; color: {TEXT}; border: none;"
            f" padding: 5px; border-radius: 4px; font-size: 10px; }}"
            f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}"
        )

    def _build_simple_panel(self, title, subtitle):
        frame, layout = self._panel_frame(title)
        label = QLabel(subtitle)
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px; border: none;")
        layout.addWidget(label, stretch=1)
        return frame

    def _build_camera_settings_dialog(self):
        """Small modal for choosing the video source. It lives here (not
        on the video widget) because it is only needed once per session,
        and the floating camera widget must stay compact."""
        self.camera_thread = None

        self.camera_settings_dialog = QDialog(self)
        self.camera_settings_dialog.setWindowTitle("Camera Source")
        self.camera_settings_dialog.setStyleSheet(
            f"QDialog {{ background-color: {PANEL}; }}"
            f"QLabel {{ color: {TEXT}; font-size: 11px; }}")
        dlg_lay = QVBoxLayout(self.camera_settings_dialog)
        dlg_lay.setContentsMargins(12, 12, 12, 12)
        dlg_lay.setSpacing(6)

        dlg_lay.addWidget(QLabel("Source type"))
        self.camera_type_combo = QComboBox()
        # Every option stays available; "Auto-detect" is the default and
        # picks whichever of the others is actually delivering frames.
        self.camera_type_combo.addItems([
            "Auto-detect (default)",
            "USB Camera",
            "Network (RTSP/HTTP)",
            "GStreamer pipeline (UDP)",
        ])
        self.camera_type_combo.setStyleSheet(self._combo_style())
        self.camera_type_combo.currentIndexChanged.connect(
            self._on_camera_type_changed)
        dlg_lay.addWidget(self.camera_type_combo)

        self.camera_source_stack = QStackedWidget()

        # page 0 - auto
        auto_page = QWidget()
        auto_lay = QVBoxLayout(auto_page)
        auto_lay.setContentsMargins(0, 0, 0, 0)
        auto_hint = QLabel(
            "Tries the aircraft's GStreamer feed first, then any network "
            "URL below, then local USB cameras. The first source sending "
            "frames wins.")
        auto_hint.setWordWrap(True)
        auto_hint.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        auto_lay.addWidget(auto_hint)
        self.camera_source_stack.addWidget(auto_page)

        # page 1 - USB index
        usb_page = QWidget()
        usb_lay = QVBoxLayout(usb_page)
        usb_lay.setContentsMargins(0, 0, 0, 0)
        usb_lay.addWidget(QLabel("Device index (0, 1, 2 ...)"))
        self.camera_index_edit = QLineEdit("0")
        self.camera_index_edit.setStyleSheet(self._edit_style())
        usb_lay.addWidget(self.camera_index_edit)
        self.camera_source_stack.addWidget(usb_page)

        # page 2 - network URL
        net_page = QWidget()
        net_lay = QVBoxLayout(net_page)
        net_lay.setContentsMargins(0, 0, 0, 0)
        net_lay.addWidget(QLabel("Stream URL"))
        self.camera_url_edit = QLineEdit()
        self.camera_url_edit.setPlaceholderText("rtsp://192.168.1.10:554/...")
        self.camera_url_edit.setStyleSheet(self._edit_style())
        net_lay.addWidget(self.camera_url_edit)
        self.camera_source_stack.addWidget(net_page)

        # page 3 - GStreamer
        gst_page = QWidget()
        gst_lay = QVBoxLayout(gst_page)
        gst_lay.setContentsMargins(0, 0, 0, 0)
        gst_lay.setSpacing(4)
        port_row = QHBoxLayout()
        port_row.addWidget(QLabel("UDP port"))
        self.gst_port_edit = QLineEdit("5600")
        self.gst_port_edit.setFixedWidth(64)
        self.gst_port_edit.setStyleSheet(self._edit_style())
        port_row.addWidget(self.gst_port_edit)
        port_row.addWidget(QLabel("Codec"))
        self.gst_codec_combo = QComboBox()
        self.gst_codec_combo.addItems(["H264", "H265"])
        self.gst_codec_combo.setStyleSheet(self._combo_style())
        port_row.addWidget(self.gst_codec_combo)
        gst_lay.addLayout(port_row)

        size_row = QHBoxLayout()
        size_row.addWidget(QLabel("Frame size"))
        self.gst_width_edit = QLineEdit("1280")
        self.gst_width_edit.setFixedWidth(56)
        self.gst_width_edit.setStyleSheet(self._edit_style())
        self.gst_height_edit = QLineEdit("720")
        self.gst_height_edit.setFixedWidth(56)
        self.gst_height_edit.setStyleSheet(self._edit_style())
        size_row.addWidget(self.gst_width_edit)
        size_row.addWidget(QLabel("x"))
        size_row.addWidget(self.gst_height_edit)
        size_row.addStretch()
        gst_lay.addLayout(size_row)

        gst_lay.addWidget(QLabel("Pipeline (blank = build from port/codec)"))
        self.gst_pipeline_edit = QLineEdit()
        self.gst_pipeline_edit.setPlaceholderText(
            "udpsrc port=5600 caps=... ! rtph264depay ! ... ! appsink")
        self.gst_pipeline_edit.setStyleSheet(self._edit_style())
        gst_lay.addWidget(self.gst_pipeline_edit)

        self.gst_status_label = QLabel("")
        self.gst_status_label.setWordWrap(True)
        self.gst_status_label.setStyleSheet(
            f"color: {TEXT_MUTED}; font-size: 10px;")
        gst_lay.addWidget(self.gst_status_label)
        self.camera_source_stack.addWidget(gst_page)

        dlg_lay.addWidget(self.camera_source_stack)

        done = self._make_button("Done", self.camera_settings_dialog.accept)
        dlg_lay.addWidget(done)
        self.camera_settings_dialog.setFixedWidth(330)
        self._refresh_gst_capability()

    def _refresh_gst_capability(self):
        """Tell the operator which GStreamer route is actually available -
        this is the difference between a working feed and a black panel."""
        if not hasattr(self, "gst_status_label"):
            return
        if cv2_has_gstreamer():
            msg = "OpenCV has GStreamer support: pipeline runs in-process."
        elif gst_launch_path():
            msg = ("OpenCV lacks GStreamer, but the GStreamer runtime was "
                   "found: frames will be read from gst-launch-1.0 "
                   "(set the frame size above to match the stream).")
        else:
            msg = ("No GStreamer available. Install the GStreamer runtime "
                   "(gst-launch-1.0 on PATH) or a GStreamer-enabled "
                   "OpenCV build.")
        self.gst_status_label.setText(msg)

    def camera_source_spec(self):
        """The source the operator has configured, as a spec dict."""
        idx = self.camera_type_combo.currentIndex()
        if idx == 1:
            text = self.camera_index_edit.text().strip()
            return {"kind": "usb", "label": "USB camera",
                    "value": int(text) if text.isdigit() else 0}
        if idx == 2:
            url = self.camera_url_edit.text().strip()
            if not url:
                return None
            return {"kind": "network", "label": "network stream",
                    "value": url}
        if idx == 3:
            pipeline = self.gst_pipeline_edit.text().strip()
            port = self.gst_port_edit.text().strip() or "5600"
            codec = self.gst_codec_combo.currentText().lower()
            if not pipeline:
                pipeline = default_gst_pipeline(
                    int(port) if port.isdigit() else 5600, codec)
            w = self.gst_width_edit.text().strip()
            h = self.gst_height_edit.text().strip()
            return {"kind": "gst", "label": f"GStreamer UDP {port}",
                    "value": pipeline,
                    "width": int(w) if w.isdigit() else 1280,
                    "height": int(h) if h.isdigit() else 720}
        return None            # index 0 = auto-detect

    def camera_candidates(self):
        """Every plausible source, best first, for auto-detect."""
        candidates = []
        port = "5600"
        if hasattr(self, "gst_port_edit"):
            port = self.gst_port_edit.text().strip() or "5600"
        port_num = int(port) if port.isdigit() else 5600
        w = h = None
        if hasattr(self, "gst_width_edit"):
            wt, ht = (self.gst_width_edit.text().strip(),
                      self.gst_height_edit.text().strip())
            w = int(wt) if wt.isdigit() else 1280
            h = int(ht) if ht.isdigit() else 720
        # 1. the aircraft's own downlink, both common codecs
        if cv2_has_gstreamer() or gst_launch_path():
            custom = ""
            if hasattr(self, "gst_pipeline_edit"):
                custom = self.gst_pipeline_edit.text().strip()
            if custom:
                candidates.append({"kind": "gst", "value": custom,
                                   "label": "configured GStreamer pipeline",
                                   "width": w or 1280, "height": h or 720})
            for codec in ("h264", "h265"):
                candidates.append({
                    "kind": "gst",
                    "value": default_gst_pipeline(port_num, codec),
                    "label": f"GStreamer {codec.upper()} on UDP {port_num}",
                    "width": w or 1280, "height": h or 720})
        # 2. a configured network URL
        if hasattr(self, "camera_url_edit"):
            url = self.camera_url_edit.text().strip()
            if url:
                candidates.append({"kind": "network", "value": url,
                                   "label": "network stream"})
        # 3. local cameras
        for index in range(3):
            candidates.append({"kind": "usb", "value": index,
                               "label": f"USB camera {index}"})
        return candidates

    def open_camera_settings(self):
        self.camera_settings_dialog.exec()

    def _on_camera_type_changed(self, index):
        self.camera_source_stack.setCurrentIndex(index)
        if index == 3:
            self._refresh_gst_capability()

    def stop_camera_probe(self):
        probe = getattr(self, "camera_probe", None)
        if probe is not None:
            self.camera_probe = None
            probe.stop()

    def toggle_camera(self):
        if self.camera_thread is None:
            if getattr(self, "camera_probe", None) is not None:
                return                      # auto-detect already running
            spec = self.camera_source_spec()
            if spec is None:
                if self.camera_type_combo.currentIndex() == 2:
                    self.camera_view.set_status(
                        "Enter a network stream URL first")
                    return
                self.start_camera_autodetect()   # Auto-detect selected
                return
            self.start_camera(spec)
        else:
            # Mark disconnected FIRST so any video frame still queued in the
            # event loop is dropped by on_camera_frame's guard (otherwise that
            # late frame repaints the last image right after we clear it, and
            # the picture appears frozen on screen).
            thread = self.camera_thread
            self.camera_thread = None
            try:
                thread.frame_ready.disconnect(self.on_camera_frame)
            except (TypeError, RuntimeError):
                pass
            thread.stop()
            self.camera_connect_btn.setText("Connect Camera")
            self._clear_camera_view()
            self.camera_view.set_status("")

    def start_camera(self, spec):
        """Open one specific source (spec dict from camera_source_spec or
        from auto-detect) and stream it into the camera widget."""
        if self.camera_thread is not None:
            return
        self.camera_connect_btn.setText("Connecting...")
        self.camera_view.set_status(f"Connecting to {spec.get('label', 'video')}...")
        self.camera_thread = CameraThread(spec.get("value"), spec=spec)
        self.camera_thread.frame_ready.connect(self.on_camera_frame)
        self.camera_thread.status.connect(self.on_camera_status)
        self.camera_thread.start()

    def start_camera_autodetect(self):
        """Probe every plausible source and connect to the first one that
        is actually sending frames. Runs off the GUI thread."""
        if self.camera_thread is not None or \
                getattr(self, "camera_probe", None) is not None:
            return
        self.camera_connect_btn.setText("Searching...")
        self.camera_view.set_status("Searching for a video source...")
        self.camera_probe = CameraProbeThread(self.camera_candidates())
        self.camera_probe.progress.connect(self.camera_view.set_status)
        self.camera_probe.found.connect(self._on_camera_found)
        self.camera_probe.none_found.connect(self._on_camera_none_found)
        self.camera_probe.start()

    @pyqtSlot(dict)
    def _on_camera_found(self, spec):
        self.camera_probe = None
        # reflect the winning source in the settings dialog so the
        # operator can see what was picked (and tweak it)
        kind = spec.get("kind")
        if kind == "usb":
            self.camera_type_combo.setCurrentIndex(1)
            self.camera_index_edit.setText(str(spec["value"]))
        elif kind == "network":
            self.camera_type_combo.setCurrentIndex(2)
        elif kind == "gst":
            self.camera_type_combo.setCurrentIndex(3)
            self.gst_pipeline_edit.setText(spec["value"])
        self.start_camera(spec)

    @pyqtSlot(str)
    def _on_camera_none_found(self, message):
        self.camera_probe = None
        self.camera_connect_btn.setText("Connect")
        self.camera_view.set_status(
            f"{message} - use the gear button to set a source")

    def _clear_camera_view(self):
        """Blank the video area (remove the last frame)."""
        self.camera_video_label.setPixmap(QPixmap())
        self.camera_video_label.setText("Camera\nnot connected")
        # if the dead camera was fullscreen, give the map back
        if self.map_container.camera_is_main:
            self.map_container.swap_views()

    def on_camera_status(self, text):
        self.camera_view.set_status(text)
        if text == "Connected":
            self.camera_connect_btn.setText("Disconnect Camera")
            # first frames incoming: surface the video fullscreen once;
            # the operator clicks the floating map thumbnail to go back
            if not self.map_container.camera_is_main:
                self.map_container.swap_views()
        elif text.startswith("Failed") or text.startswith("OpenCV not installed") or text == "Camera feed lost":
            self.camera_connect_btn.setText("Connect Camera")
            self.camera_thread = None
            self._clear_camera_view()

    @pyqtSlot(QImage)
    def on_camera_frame(self, qimg):
        # Drop frames that arrive after the camera was disconnected — a stale
        # queued frame would otherwise re-freeze the last image on the panel.
        if self.camera_thread is None:
            return
        pixmap = QPixmap.fromImage(qimg)
        # Scales to whatever the label currently is: the small floating
        # thumbnail or the fullscreen view after a swap. Fast transform
        # for the thumbnail (cheap), smooth for fullscreen (pretty).
        full = self.map_container.camera_is_main
        pixmap = pixmap.scaled(
            self.camera_video_label.width(), self.camera_video_label.height(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation if full
            else Qt.TransformationMode.FastTransformation,
        )
        self.camera_video_label.setPixmap(pixmap)

    def take_photo(self):
        if self.camera_thread is None:
            self.camera_view.set_status("Not connected - cannot take photo")
            return
        here = os.path.dirname(os.path.abspath(__file__))
        out_dir = os.path.join(here, "camera_captures", "photos")
        os.makedirs(out_dir, exist_ok=True)
        filename = f"photo_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
        self.camera_thread.request_snapshot(os.path.join(out_dir, filename))

    def toggle_recording(self):
        if self.camera_thread is None:
            self.camera_view.set_status("Not connected - cannot record")
            return
        if self.camera_thread.recording:
            self.camera_thread.request_recording_stop()
            self.record_btn.setText("Record")
        else:
            here = os.path.dirname(os.path.abspath(__file__))
            out_dir = os.path.join(here, "camera_captures", "videos")
            os.makedirs(out_dir, exist_ok=True)
            filename = f"video_{time.strftime('%Y%m%d_%H%M%S')}.mp4"
            self.camera_thread.request_recording_start(os.path.join(out_dir, filename))
            self.record_btn.setText("Stop Rec")

    def _make_button(self, text, handler):
        btn = QPushButton(text)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.clicked.connect(handler)
        btn.setStyleSheet(
            f"QPushButton {{ background-color: {HIT_RED}; color: {TEXT};"
            f" padding: 8px; border-radius: 6px; font-size: 12px; font-weight: bold; }}"
            f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}"
            f"QPushButton:pressed {{ background-color: #8A1414; }}"
        )
        return btn

    # ----- Plan tab: click-to-add waypoints + upload ------------------------
    def _build_plan_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        label = QLabel("Mission Planning")
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        label.setStyleSheet(f"color: {TEXT}; font-size: 18px; font-weight: bold;")
        hint = QLabel("Opens in its own window - map, waypoints, and Read/Write/Load/Save.")
        hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        hint.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 12px;")
        open_btn = self._make_button("Open Mission Planner", self.open_mission_planner)
        open_btn.setFixedWidth(220)
        layout.addStretch()
        layout.addWidget(label)
        layout.addWidget(hint)
        btn_row = QHBoxLayout()
        btn_row.addStretch()
        btn_row.addWidget(open_btn)
        btn_row.addStretch()
        layout.addLayout(btn_row)
        layout.addStretch()
        return tab

    def open_mission_planner(self):
        if self.mission_planner_window is None:
            self.mission_planner_window = MissionPlannerWindow(self)
        self.mission_planner_window.show()
        self.mission_planner_window.raise_()
        self.mission_planner_window.activateWindow()

    # ----- Parameter tab: live vehicle parameters ---------------------------
    def _build_parameter_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        top = QHBoxLayout()
        top.addWidget(self._make_button("Refresh Parameters", self.refresh_parameters))
        self.param_count_label = QLabel("0 parameters loaded")
        self.param_count_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px; margin-left: 10px;")
        top.addWidget(self.param_count_label)
        top.addStretch()
        layout.addLayout(top)

        hint = QLabel("Double-click a value to edit it, then press Enter to send the new value to the vehicle.")
        hint.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        layout.addWidget(hint)

        self.param_table = QTableWidget(0, 2)
        self.param_table.setHorizontalHeaderLabels(["Parameter", "Value"])
        self.param_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.param_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        self.param_table.setStyleSheet(self._table_style())
        self.param_table.itemChanged.connect(self._on_param_table_edited)
        layout.addWidget(self.param_table, stretch=1)
        return tab

    def refresh_parameters(self):
        if self.mav_thread is None:
            self.statusBar().showMessage("Not connected")
            return
        self.param_table.blockSignals(True)
        self.param_table.setRowCount(0)
        self.param_table.blockSignals(False)
        self.param_rows = {}
        self.mav_thread.queue_param_refresh()
        self.statusBar().showMessage("Requesting parameters from vehicle...")

    def on_param_received(self, name, value):
        self.last_known_params[name] = value
        self.param_table.blockSignals(True)
        if name in self.param_rows:
            row = self.param_rows[name]
        else:
            row = self.param_table.rowCount()
            self.param_table.insertRow(row)
            name_item = QTableWidgetItem(name)
            name_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
            self.param_table.setItem(row, 0, name_item)
            self.param_rows[name] = row
        self.param_table.setItem(row, 1, QTableWidgetItem(str(value)))
        self.param_table.blockSignals(False)
        self.param_count_label.setText(f"{len(self.param_rows)} parameters loaded")

    def _on_param_table_edited(self, item):
        if item.column() != 1:
            return
        row = item.row()
        name_item = self.param_table.item(row, 0)
        if name_item is None:
            return
        name = name_item.text()
        try:
            value = float(item.text())
        except ValueError:
            self.statusBar().showMessage(f"Invalid value for {name} - must be a number")
            return
        if self.mav_thread is not None:
            self.mav_thread.queue_param_set(name, value)
            self.statusBar().showMessage(f"Setting {name} = {value} ...")
        else:
            self.statusBar().showMessage("Not connected - cannot set parameter")

    # ----- Connection lifecycle ----------------------------------------------
    def _build_connection_string(self):
        idx = self.conn_type_combo.currentIndex()
        if idx == 0:
            port = self.com_edit.text().strip()
            baud_text = self.baud_combo.currentText().strip()
            if not baud_text.isdigit():
                raise ValueError(f"Invalid baud rate: '{baud_text}' - must be a number")
            return port, int(baud_text)
        else:
            proto = "tcp" if idx == 1 else "udp"
            ip = self.ip_edit.text().strip()
            port_text = self.port_edit.text().strip()
            if not port_text.isdigit():
                raise ValueError(f"Invalid port: '{port_text}' - must be a number")
            return f"{proto}:{ip}:{port_text}", None

    def toggle_connection(self):
        if self.mav_thread is None:
            try:
                conn_string, baud = self._build_connection_string()
            except ValueError as e:
                self.statusBar().showMessage(str(e))
                return
            self.connect_btn.setText("Connecting...")
            self.connect_status_label.setText("\u25CF Connecting...")
            self.connect_status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 9px;")
            if self.map_ready:
                self.map_view.page().runJavaScript("clearPath();")
            self.mav_thread = MavlinkThread(conn_string, baud=baud)
            self.mav_thread.telemetry.connect(self.update_telemetry)
            self.mav_thread.position.connect(self.update_position)
            self.mav_thread.status.connect(self.on_status)
            self.mav_thread.mission_status.connect(self.on_mission_status)
            self.mav_thread.mission_downloaded.connect(self.on_mission_downloaded)
            self.mav_thread.param_received.connect(self.on_param_received)
            self.mav_thread.start()
        else:
            self.mav_thread.stop()
            self.mav_thread = None
            self._reset_connection_ui()
            self.statusBar().showMessage("Disconnected")

    def _reset_connection_ui(self):
        self.connect_btn.setText("Connect")
        self.connect_status_label.setText("\u25CF Disconnected")
        self.connect_status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 9px;")
        self.armed = None
        self.arm_status_label.setText("--")
        self.arm_status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 9px;")
        for box in (self.hdop_box, self.info_box):
            for lbl in box.value_labels.values():
                lbl.setText("--")
        self.horizon_widget.clear_all()
        self.current_mode_name = None
        self.last_gps_sats = None
        self.last_hdop = None
        self.last_battery = None
        for name, btns in self.mode_buttons.items():
            for btn in btns:
                btn.setStyleSheet(self._mode_button_style(active=False))

    def on_status(self, text):
        self.statusBar().showMessage(text)
        if text == "Connected":
            self.connect_btn.setText("Disconnect")
            self.connect_status_label.setText("\u25CF Connected")
            self.connect_status_label.setStyleSheet(f"color: {HIT_GOLD}; font-size: 9px;")
        elif text.startswith("Connection failed") or text.startswith("Connection lost"):
            self._reset_connection_ui()
            self.mav_thread = None

    def on_mission_status(self, text):
        self.statusBar().showMessage(text)
        if self.mission_planner_window is not None:
            self.mission_planner_window.on_mission_status(text)

    def on_mission_downloaded(self, waypoints):
        if self.mission_planner_window is not None:
            self.mission_planner_window.on_mission_downloaded(waypoints)

    def _get_arm_safety_warnings(self):
        # Telemetry values can be the placeholder "--" (a string) when there
        # is no fix / no data / disconnected. Only compare real numbers, or a
        # str < int comparison raises TypeError and crashes the app.
        warnings = []
        if isinstance(self.last_gps_sats, (int, float)) \
                and self.last_gps_sats < MIN_SATS_FOR_ARM:
            warnings.append(f"Low GPS satellite count: {self.last_gps_sats} (recommended \u2265 {MIN_SATS_FOR_ARM})")
        if isinstance(self.last_hdop, (int, float)) \
                and self.last_hdop > MAX_HDOP_FOR_ARM:
            warnings.append(f"Poor GPS accuracy (HDOP {self.last_hdop}, recommended \u2264 {MAX_HDOP_FOR_ARM})")
        if isinstance(self.last_battery, (int, float)) \
                and self.last_battery < MIN_BATTERY_FOR_ARM:
            warnings.append(f"Low battery: {self.last_battery}% (recommended \u2265 {MIN_BATTERY_FOR_ARM}%)")
        return warnings

    def send_arm(self):
        if self.mav_thread is None:
            self.statusBar().showMessage("Cannot arm: not connected")
            return
        if self.armed:
            self.statusBar().showMessage("Vehicle is already armed")
            return
        warnings = self._get_arm_safety_warnings()
        if warnings:
            msg = "Pre-arm safety check found issues:\n\n" + "\n".join(f"\u2022 {w}" for w in warnings)
            msg += "\n\nArm anyway?"
            reply = QMessageBox.warning(
                self, "Pre-Arm Safety Check", msg,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
        else:
            reply = QMessageBox.question(
                self, "Confirm Arm", "All pre-arm checks passed.\n\nArm the vehicle now?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
        if reply != QMessageBox.StandardButton.Yes:
            return
        self.mav_thread.queue_arm(True)
        self.statusBar().showMessage("Sending Arm command...")

    def send_disarm(self):
        if self.mav_thread is None:
            self.statusBar().showMessage("Cannot disarm: not connected")
            return
        if not self.armed:
            self.statusBar().showMessage("Vehicle is already disarmed")
            return
        reply = QMessageBox.question(
            self, "Confirm Disarm", "Disarm the vehicle now?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        )
        if reply != QMessageBox.StandardButton.Yes:
            return
        self.mav_thread.queue_arm(False)
        self.statusBar().showMessage("Sending Disarm command...")

    def update_telemetry(self, data):
        if "hdop" in data:
            self.hdop_box.set_value("HDOP", data["hdop"])
            self.last_hdop = data["hdop"] if isinstance(data["hdop"], (int, float)) else None
        if "gps" in data:
            self.hdop_box.set_value("Sat", data["gps"])
            self.last_gps_sats = data["gps"] if isinstance(data["gps"], (int, float)) else None
        if "gps_fix" in data:
            self.horizon_widget.update_field(gps_text=data["gps_fix"])
        if "lat" in data:
            self.info_box.set_value("Latitude", data["lat"])
        if "lon" in data:
            self.info_box.set_value("Longitude", data["lon"])
        if "alt" in data:
            self.info_box.set_value("Altitude", f'{data["alt"]} m')
            self.horizon_widget.update_field(altitude=data["alt"])
        if "speed" in data:
            self.horizon_widget.update_field(speed=data["speed"])
        if "battery" in data:
            self.info_box.set_value("Battery", f'{data["battery"]} %')
            self.last_battery = data["battery"] if isinstance(data["battery"], (int, float)) else None
            self.horizon_widget.update_field(battery=data["battery"])
        if "roll" in data and "pitch" in data:
            self.horizon_widget.update_field(roll=data["roll"], pitch=data["pitch"])
        if "heading" in data:
            self.horizon_widget.update_field(heading=data["heading"])
        if "vtol_state" in data:
            self.horizon_widget.update_field(vtol_state=data["vtol_state"])
        if "airspeed" in data:
            self.horizon_widget.update_field(airspeed=data["airspeed"])
        if "wind_speed" in data:
            self.horizon_widget.update_field(wind_speed=data["wind_speed"])
        if "wind_dir" in data:
            self.horizon_widget.update_field(wind_dir=data["wind_dir"])
        if "mode" in data:
            self.current_mode_name = data["mode"]
            self.horizon_widget.update_field(mode=data["mode"])
            for name, btns in self.mode_buttons.items():
                for btn in btns:
                    btn.setStyleSheet(self._mode_button_style(active=(name == data["mode"])))
        if "armed" in data:
            self.armed = data["armed"]
            self.horizon_widget.update_field(armed=data["armed"])
            self._refresh_arm_button()
            if self.armed:
                self.arm_status_label.setText("\u25CF Armed")
                self.arm_status_label.setStyleSheet(f"color: {HIT_GOLD}; font-size: 9px; font-weight: bold;")
            else:
                self.arm_status_label.setText("\u25CF Disarmed")
                self.arm_status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 9px;")

    @pyqtSlot(float, float)
    def update_position(self, lat, lon):
        if self.map_ready:
            self.map_view.page().runJavaScript(f"updateDrone({lat}, {lon});")

    def set_flight_mode(self, mode_name):
        if self.mav_thread is None:
            self.statusBar().showMessage(f"Cannot set {mode_name}: not connected")
            return
        mode_number = FLIGHT_MODE_NUMBERS.get(mode_name)
        if mode_number is None:
            return
        self.mav_thread.queue_set_mode(mode_number)
        self.statusBar().showMessage(f"Requesting mode: {mode_name}...")

    def send_takeoff(self):
        if self.mav_thread is None:
            self.statusBar().showMessage("Cannot takeoff: not connected")
            return
        try:
            alt = float(self.takeoff_alt_edit.text().strip())
        except ValueError:
            self.statusBar().showMessage("Invalid takeoff altitude")
            return
        if alt <= 0 or alt > 120:
            self.statusBar().showMessage("Takeoff altitude should be between 1 and 120 m")
            return

        warnings = []
        if not self.armed:
            warnings.append("Vehicle is not armed yet.")
        if self.current_mode_name and self.current_mode_name != "GUIDED":
            warnings.append(f"Vehicle is in {self.current_mode_name} mode, not GUIDED.")

        if warnings:
            msg = "Pre-takeoff check found issues:\n\n" + "\n".join(f"\u2022 {w}" for w in warnings)
            msg += "\n\nSend takeoff command anyway?"
            reply = QMessageBox.warning(
                self, "Pre-Takeoff Safety Check", msg,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
        else:
            reply = QMessageBox.question(
                self, "Confirm Takeoff",
                f"All pre-takeoff checks passed.\n\nSend takeoff command to {alt} m?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
        if reply != QMessageBox.StandardButton.Yes:
            return
        self.mav_thread.queue_takeoff(alt)
        self.statusBar().showMessage(f"Sending takeoff to {alt} m...")

    def send_command(self, name):
        if self.mav_thread is None:
            self.statusBar().showMessage(f"Cannot {name}: not connected")
        else:
            self.statusBar().showMessage(f"{name}: (real command sending comes in a later phase)")

    def closeEvent(self, event):
        if self.mav_thread is not None:
            self.mav_thread.stop()
        # a probe may still be scanning sources - stop it first, or the
        # app lingers waiting on its worker thread
        self.stop_camera_probe()
        if self.camera_thread is not None:
            self.camera_thread.stop()
        self.tile_server.stop()
        event.accept()


def _install_crash_guard():
    """Keep a stray exception in any callback from silently killing the app.

    By default an unhandled exception in a Qt slot tears the whole GCS down -
    dangerous mid-flight. This logs it and shows a dialog, and the window
    stays open so the operator can react (e.g. hit RTL) instead of losing
    the ground station entirely.
    """
    import traceback

    def hook(exc_type, exc, tb):
        if issubclass(exc_type, KeyboardInterrupt):
            sys.__excepthook__(exc_type, exc, tb)
            return
        text = "".join(traceback.format_exception(exc_type, exc, tb))
        print("UNHANDLED EXCEPTION (app kept alive):\n" + text,
              file=sys.stderr)
        try:
            from PyQt6.QtWidgets import QMessageBox
            QMessageBox.critical(
                None, "Unexpected error",
                f"An unexpected error occurred but the app is still running.\n\n"
                f"{exc_type.__name__}: {exc}")
        except Exception:
            pass

    sys.excepthook = hook


def main():
    app = QApplication(sys.argv)
    _install_crash_guard()
    window = GroundControlStation()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()