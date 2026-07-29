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
    QMessageBox, QHeaderView, QFileDialog,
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
MODE_LIST = ["QSTABILIZE", "QHOVER", "QLOITER", "QRTL", "QLAND", "CRUISE", "AUTO"]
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
    }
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


class CameraThread(QThread):
    """Captures real video from a USB camera or a network (RTSP/HTTP)
    stream using OpenCV. Snapshot/recording requests are simple flags set
    from the main thread and consumed inside the capture loop, so only
    this one thread ever touches the OpenCV capture/writer objects."""
    frame_ready = pyqtSignal(QImage)
    status = pyqtSignal(str)

    def __init__(self, source):
        super().__init__()
        self.source = source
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

        cap = cv2.VideoCapture(self.source)
        if not cap.isOpened():
            self.status.emit(f"Failed to open camera source: {self.source}")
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


class MapOverlayContainer(QWidget):
    """Map fills the whole area; hdop_box + info_box float, bottom-left / bottom-center."""
    def __init__(self, map_view, hdop_box, info_box):
        super().__init__()
        self.map_view = map_view
        self.map_view.setParent(self)
        self.hdop_box = hdop_box
        self.hdop_box.setParent(self)
        self.info_box = info_box
        self.info_box.setParent(self)
        self.hdop_box.raise_()
        self.info_box.raise_()

    def resizeEvent(self, event):
        self.map_view.setGeometry(0, 0, self.width(), self.height())
        self.hdop_box.adjustSize()
        self.hdop_box.move(10, self.height() - self.hdop_box.height() - 10)
        self.info_box.adjustSize()
        info_x = (self.width() - self.info_box.width()) // 2
        self.info_box.move(info_x, self.height() - self.info_box.height() - 10)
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
        header.setStyleSheet(f"background-color: {PANEL}; border-bottom: 3px solid {HIT_RED};")
        layout = QHBoxLayout(header)
        layout.setContentsMargins(16, 8, 16, 8)

        logo_label = QLabel()
        pixmap = self._load_logo()
        if pixmap is not None:
            logo_label.setPixmap(pixmap.scaledToHeight(48, Qt.TransformationMode.SmoothTransformation))
        layout.addWidget(logo_label)

        title = QLabel("HEAVY INDUSTRIES TAXILA")
        title.setStyleSheet(f"color: {TEXT}; font-size: 17px; font-weight: bold; margin-left: 12px;")
        subtitle = QLabel("Ground Control Station")
        subtitle.setStyleSheet(f"color: {HIT_GOLD}; font-size: 11px; margin-left: 12px;")
        text_box = QVBoxLayout()
        text_box.setSpacing(0)
        text_box.addWidget(title)
        text_box.addWidget(subtitle)
        layout.addLayout(text_box)
        layout.addStretch()

        layout.addWidget(self._field_label("Type"))
        self.conn_type_combo = QComboBox()
        self.conn_type_combo.addItems(["Serial (COM + Baud)", "Network (TCP)", "Network (UDP)"])
        self.conn_type_combo.setCurrentIndex(1)
        self.conn_type_combo.setStyleSheet(self._combo_style())
        self.conn_type_combo.currentIndexChanged.connect(self._on_conn_type_changed)
        layout.addWidget(self.conn_type_combo)

        self.com_edit = QLineEdit("COM3")
        self.com_edit.setFixedWidth(65)
        self.com_edit.setStyleSheet(self._edit_style())
        self.baud_edit = QLineEdit("57600")
        self.baud_edit.setFixedWidth(65)
        self.baud_edit.setStyleSheet(self._edit_style())
        self.ip_edit = QLineEdit("127.0.0.1")
        self.ip_edit.setFixedWidth(100)
        self.ip_edit.setStyleSheet(self._edit_style())
        self.port_edit = QLineEdit("5762")
        self.port_edit.setFixedWidth(55)
        self.port_edit.setStyleSheet(self._edit_style())

        self.conn_fields_stack = QStackedWidget()
        self.conn_fields_stack.setFixedHeight(32)
        serial_widget = QWidget()
        serial_layout = QHBoxLayout(serial_widget)
        serial_layout.setContentsMargins(0, 0, 0, 0)
        serial_layout.addWidget(self._field_label("Port"))
        serial_layout.addWidget(self.com_edit)
        serial_layout.addWidget(self._field_label("Baud"))
        serial_layout.addWidget(self.baud_edit)
        network_widget = QWidget()
        network_layout = QHBoxLayout(network_widget)
        network_layout.setContentsMargins(0, 0, 0, 0)
        network_layout.addWidget(self._field_label("IP"))
        network_layout.addWidget(self.ip_edit)
        network_layout.addWidget(self._field_label("Port"))
        network_layout.addWidget(self.port_edit)
        self.conn_fields_stack.addWidget(serial_widget)
        self.conn_fields_stack.addWidget(network_widget)
        self.conn_fields_stack.setCurrentIndex(1)
        layout.addWidget(self.conn_fields_stack)

        self.connect_btn = self._make_button("Connect", self.toggle_connection)
        self.connect_btn.setFixedWidth(100)
        connect_col = QVBoxLayout()
        connect_col.setSpacing(2)
        connect_col.addWidget(self.connect_btn)
        self.connect_status_label = QLabel("\u25CF Disconnected")
        self.connect_status_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.connect_status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 9px;")
        connect_col.addWidget(self.connect_status_label)
        layout.addLayout(connect_col)

        arm_col = QVBoxLayout()
        arm_col.setSpacing(2)
        arm_row = QHBoxLayout()
        arm_row.setSpacing(4)
        self.arm_btn = self._make_button("Arm", self.send_arm)
        self.arm_btn.setFixedWidth(65)
        self.disarm_btn = self._make_button("Disarm", self.send_disarm)
        self.disarm_btn.setFixedWidth(65)
        arm_row.addWidget(self.arm_btn)
        arm_row.addWidget(self.disarm_btn)
        arm_col.addLayout(arm_row)
        self.arm_status_label = QLabel("--")
        self.arm_status_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.arm_status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 9px;")
        arm_col.addWidget(self.arm_status_label)
        layout.addLayout(arm_col)

        layout.addSpacing(16)
        self.map_toggle_btn = QPushButton("Satellite View")
        self.map_toggle_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.map_toggle_btn.clicked.connect(self.toggle_map_layer)
        self.map_toggle_btn.setStyleSheet(self._tab_button_style(active=False))
        layout.addWidget(self.map_toggle_btn)

        layout.addSpacing(8)
        theme_label = "Day Mode" if self.current_theme == "night" else "Night Mode"
        self.theme_toggle_btn = QPushButton(theme_label)
        self.theme_toggle_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.theme_toggle_btn.clicked.connect(self.toggle_theme)
        self.theme_toggle_btn.setStyleSheet(self._tab_button_style(active=False))
        layout.addWidget(self.theme_toggle_btn)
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
        bar = QWidget()
        bar.setFixedHeight(40)
        bar.setStyleSheet(f"background-color: #17140F; border-bottom: 1px solid {PANEL_EDGE};")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(10, 4, 10, 4)
        layout.setSpacing(6)

        self.tab_buttons = []
        for i, name in enumerate(["Data", "Plan", "Parameter"]):
            btn = QPushButton(name)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setStyleSheet(self._tab_button_style(active=(i == 0)))
            btn.clicked.connect(lambda checked, idx=i: self._switch_tab(idx))
            layout.addWidget(btn)
            self.tab_buttons.append(btn)

        layout.addStretch()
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

    def toggle_map_layer(self):
        if self.current_layer == "street":
            self.current_layer = "satellite"
            self.map_toggle_btn.setText("Street View")
        else:
            self.current_layer = "street"
            self.map_toggle_btn.setText("Satellite View")
        if self.map_ready:
            self.map_view.page().runJavaScript(f"setLayer('{self.current_layer}');")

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
        baud_text = self.baud_edit.text()
        ip_text = self.ip_edit.text()
        port_text = self.port_edit.text()
        current_tab = self.main_stack.currentIndex()
        map_layer = self.current_layer

        self._build_central_widget()

        # Restore the snapshotted values into the freshly built widgets
        self.conn_type_combo.setCurrentIndex(conn_type_idx)
        self.com_edit.setText(com_text)
        self.baud_edit.setText(baud_text)
        self.ip_edit.setText(ip_text)
        self.port_edit.setText(port_text)
        self._switch_tab(current_tab)
        self.current_layer = map_layer
        self.map_toggle_btn.setText("Street View" if map_layer == "satellite" else "Satellite View")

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
        self.info_box = OverlayBox(["Latitude", "Longitude", "Altitude", "Battery"])
        map_container = MapOverlayContainer(self.map_view, self.hdop_box, self.info_box)
        map_container.setMinimumHeight(300)

        top_row = QHBoxLayout()
        top_row.setSpacing(8)
        left_column = QVBoxLayout()
        left_column.setSpacing(8)
        left_column.addWidget(self._build_actions_panel())
        left_column.addWidget(self._build_flight_modes_panel())
        top_row.addLayout(left_column)
        top_row.addWidget(map_container, stretch=1)

        right_sidebar = QVBoxLayout()
        right_sidebar.setSpacing(8)
        camera_panel = self._build_camera_panel()
        camera_panel.setFixedWidth(220)
        horizon_panel = self._build_horizon_panel()
        horizon_panel.setFixedWidth(220)
        right_sidebar.addWidget(camera_panel, stretch=1)
        right_sidebar.addWidget(horizon_panel, stretch=1)
        top_row.addLayout(right_sidebar)

        layout.addLayout(top_row, stretch=1)
        return tab

    def _on_map_loaded(self, ok):
        self.map_ready = ok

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

    def _build_camera_panel(self):
        frame, layout = self._panel_frame("CAMERA")
        layout.setSpacing(4)

        self.camera_thread = None

        src_row = QHBoxLayout()
        src_row.setSpacing(3)
        self.camera_type_combo = QComboBox()
        self.camera_type_combo.addItems(["USB Camera", "Network (RTSP/HTTP)"])
        self.camera_type_combo.setStyleSheet(self._combo_style())
        self.camera_type_combo.currentIndexChanged.connect(self._on_camera_type_changed)
        src_row.addWidget(self.camera_type_combo)
        layout.addLayout(src_row)

        self.camera_source_stack = QStackedWidget()
        self.camera_source_stack.setFixedHeight(28)
        self.camera_index_edit = QLineEdit("0")
        self.camera_index_edit.setStyleSheet(self._edit_style())
        self.camera_url_edit = QLineEdit()
        self.camera_url_edit.setPlaceholderText("rtsp://...")
        self.camera_url_edit.setStyleSheet(self._edit_style())
        self.camera_source_stack.addWidget(self.camera_index_edit)
        self.camera_source_stack.addWidget(self.camera_url_edit)
        layout.addWidget(self.camera_source_stack)

        self.camera_connect_btn = self._make_button("Connect Camera", self.toggle_camera)
        layout.addWidget(self.camera_connect_btn)

        self.camera_video_label = QLabel("Not connected")
        self.camera_video_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.camera_video_label.setStyleSheet(
            f"background-color: #000; color: {TEXT_MUTED}; font-size: 11px; border-radius: 4px;"
        )
        self.camera_video_label.setMinimumHeight(120)
        layout.addWidget(self.camera_video_label, stretch=1)

        action_row = QHBoxLayout()
        action_row.setSpacing(4)
        self.snapshot_btn = self._make_button("Photo", self.take_photo)
        self.record_btn = self._make_button("Record", self.toggle_recording)
        action_row.addWidget(self.snapshot_btn)
        action_row.addWidget(self.record_btn)
        layout.addLayout(action_row)

        self.camera_status_label = QLabel("")
        self.camera_status_label.setWordWrap(True)
        self.camera_status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 9px; border: none;")
        layout.addWidget(self.camera_status_label)

        return frame

    def _on_camera_type_changed(self, index):
        self.camera_source_stack.setCurrentIndex(index)

    def toggle_camera(self):
        if self.camera_thread is None:
            source_type = self.camera_type_combo.currentIndex()
            if source_type == 0:
                source_text = self.camera_index_edit.text().strip()
                source = int(source_text) if source_text.isdigit() else 0
            else:
                source = self.camera_url_edit.text().strip()
                if not source:
                    self.camera_status_label.setText("Enter a network stream URL first")
                    return
            self.camera_connect_btn.setText("Connecting...")
            self.camera_thread = CameraThread(source)
            self.camera_thread.frame_ready.connect(self.on_camera_frame)
            self.camera_thread.status.connect(self.on_camera_status)
            self.camera_thread.start()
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
            self.camera_status_label.setText("")

    def _clear_camera_view(self):
        """Blank the video area (remove the last frame)."""
        self.camera_video_label.setPixmap(QPixmap())
        self.camera_video_label.setText("Not connected")

    def on_camera_status(self, text):
        self.camera_status_label.setText(text)
        if text == "Connected":
            self.camera_connect_btn.setText("Disconnect Camera")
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
        pixmap = pixmap.scaled(
            self.camera_video_label.width(), self.camera_video_label.height(),
            Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation,
        )
        self.camera_video_label.setPixmap(pixmap)

    def take_photo(self):
        if self.camera_thread is None:
            self.camera_status_label.setText("Not connected - cannot take photo")
            return
        here = os.path.dirname(os.path.abspath(__file__))
        out_dir = os.path.join(here, "camera_captures", "photos")
        os.makedirs(out_dir, exist_ok=True)
        filename = f"photo_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
        self.camera_thread.request_snapshot(os.path.join(out_dir, filename))

    def toggle_recording(self):
        if self.camera_thread is None:
            self.camera_status_label.setText("Not connected - cannot record")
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

    def _build_horizon_panel(self):
        frame = QFrame()
        frame.setStyleSheet(f"background-color: {PANEL}; border: 1px solid {PANEL_EDGE}; border-radius: 8px;")
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(4, 4, 4, 4)
        self.horizon_widget = AttitudeIndicator()
        layout.addWidget(self.horizon_widget, stretch=1)
        return frame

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
            baud_text = self.baud_edit.text().strip()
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
