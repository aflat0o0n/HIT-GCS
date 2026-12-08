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
import hashlib
import queue
import re
import time
import zlib
import functools
import threading
import concurrent.futures
import http.server
import urllib.request
import urllib.error
import struct

from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout, QGridLayout, QFrame, QComboBox,
    QLineEdit, QStackedWidget, QTableWidget, QTableWidgetItem,
    QMessageBox, QHeaderView, QFileDialog, QDialog,
    QCheckBox, QPlainTextEdit, QRadioButton, QButtonGroup, QProgressDialog,
    QAbstractItemView, QSizePolicy, QProgressBar, QScrollArea, 
    QFormLayout, QGroupBox, QDoubleSpinBox,
)
from PyQt6.QtCore import (Qt, QThread, pyqtSignal, pyqtSlot, QTimer,
                          QPointF, QRect, QRectF, QSize, QEvent)
from PyQt6.QtGui import QPixmap, QPainter, QColor, QPen, QBrush, QFont, QPainterPath, QPolygonF, QImage, QLinearGradient, QRadialGradient, QIcon, QShortcut, QKeySequence
from PyQt6.QtWebEngineWidgets import QWebEngineView
from pod_features import MT11Features
from pod_panel import PodSideDock
from pod_reticle import ReticleDrag

from pymavlink import mavutil

# UniPod MT11 gimbal support is optional: run.py imports this module at
# startup, so a missing pod_thread.py must not stop the GCS from opening.
try:
    from pod_thread import (PodTelemetryThread, pod_stream_reachable,
                            POD_RTSP_URL, pod_axis_index)
except ImportError:
    PodTelemetryThread = None
    POD_RTSP_URL = ""

    def pod_stream_reachable(*_args, **_kwargs):
        return False

    def pod_axis_index(axis):
        return {"yaw": 0, "pitch": 1, "roll": 2}.get(axis, 0)

try:
    from pod_calibrate_dialog import PodCalibrationDialog
except ImportError:
    PodCalibrationDialog = None

# Aerial-survey ground-target geolocation (roll/pitch/yaw of aircraft +
# gimbal -> lat/lon marker on the map). Lives in its own module so the GCS
# still opens if aerial_survey.py / aerial_survey_marker.py are missing.
try:
    from aerial_survey_marker import AerialSurveyDialog
    AERIAL_SURVEY_AVAILABLE = True
except ImportError as _aerial_survey_import_error:
    AERIAL_SURVEY_AVAILABLE = False
    _AERIAL_SURVEY_IMPORT_ERROR = str(_aerial_survey_import_error)
    AerialSurveyDialog = None


# Zoom range the map UI allows. There is no pre-downloaded coverage box any
# more - tiles are cached on demand (see TileCache) - so this is simply the
# useful range of a slippy map rather than "whatever happens to be on disk".
TILE_MIN_ZOOM = 3
TILE_MAX_ZOOM = 18

MAP_CENTER_LAT = 33.675   # Taxila/Rawalpindi area (Pakistan)
MAP_CENTER_LON = 72.95
LOCAL_TILE_PORT = 8765

# ---------------------------------------------------------------------------
# Where tiles come from
# ---------------------------------------------------------------------------
# Used both by the on-demand cache and by the "download this area" job, so the
# two can never disagree about which server a tile came from.
TILE_SOURCES = {
    "MapTiler (API key required)": {
        # The /256/ segment is REQUIRED. Without it MapTiler serves 512 px
        # tiles, which Leaflet - configured for the standard 256 px grid -
        # renders at the wrong scale.
        "street": "https://api.maptiler.com/maps/streets-v2/256/{z}/{x}/{y}.png?key={key}",
        "satellite": "https://api.maptiler.com/maps/satellite/256/{z}/{x}/{y}.jpg?key={key}",
        "needs_key": True,
        "note": "Keyed service that permits caching - the right choice for "
                "downloading an area.",
    },
    "OpenStreetMap + Esri (no key)": {
        "street": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
        # NOTE: Esri's World Imagery puts Y BEFORE X in its path.
        "satellite": "https://server.arcgisonline.com/ArcGIS/rest/services/"
                     "World_Imagery/MapServer/tile/{z}/{y}/{x}",
        "needs_key": False,
        # Do NOT make this the default. OSM's tile usage policy forbids bulk
        # downloading, and enforcement is to serve an "Access blocked" image -
        # with HTTP 200, so it looks like a perfectly good tile - to the whole
        # IP, browsing included. See TILE_REJECT_MD5 below.
        "note": "Casual browsing only. Bulk downloading gets the IP blocked.",
    },
}
# MapTiler by default: an area download is exactly the bulk fetching OSM's
# policy forbids. The key below is the one already used by download_tiles.py.
ACTIVE_TILE_SOURCE = "MapTiler (API key required)"
TILE_API_KEY = "uH9JsnUvohtqQczY3jsG"
TILE_USER_AGENT = "HIT-GCS/1.0 (offline map cache for ground control station)"

# The two base layers, and the file extension each one is stored under.
TILE_LAYERS = (("street", "png"), ("satellite", "jpg"))

# ---------------------------------------------------------------------------
# On-demand tile caching
# ---------------------------------------------------------------------------
# Every tile the map asks for is served from map_tiles/ when it is there. When
# it is not, it is fetched from the tile server, WRITTEN INTO map_tiles/ and
# then served - so panning over an area while online caches it for the next
# sortie with no internet. A tile that cannot be had is answered with a plain
# grey square, never a broken image.
TILE_FETCH_TIMEOUT = 3            # seconds - the map has to stay responsive
# Once this many fetches in a row fail there is no usable link. Stop trying for
# a while rather than stalling every single tile request on a timeout.
TILE_OFFLINE_AFTER_FAILURES = 6
TILE_OFFLINE_BACKOFF_SECONDS = 20
TILE_PLACEHOLDER_COLOR = (0x2A, 0x26, 0x24)   # dark grey, reads as "no data"

# A tile server that is refusing to serve does not necessarily say so in the
# HTTP status: OpenStreetMap answers a blocked client with 200 OK and a valid
# PNG that has "Access blocked" painted on it. Cached, that poisons the
# offline map permanently - the GCS would show it in the field with no way to
# tell it from real terrain. So tiles are checked on the way in.
#
# The give-away is that the bytes are IDENTICAL for every coordinate, which a
# real map tile never is. Known offenders are listed by MD5; anything else
# that repeats across this many DIFFERENT coordinates is caught at runtime.
TILE_REJECT_MD5 = {
    "c069a15b2cc2d6b6f527ad09eb93c61a":
        "OpenStreetMap 'Access blocked' tile - the IP has been blocked for "
        "bulk downloading",
}
TILE_REJECT_REPEATS = 12
# ...but only for tiles big enough to CARRY a refusal notice. Open sea, empty
# desert and unmapped land are legitimately the same picture tile after tile,
# and those come back tiny - a flat colour compresses to about a hundred
# bytes, while an "Access blocked" notice has text and artwork in it and runs
# to several kilobytes. Without this cut the detector eats real map data:
# this repo's own cache holds 100 identical 103-byte blank tiles.
TILE_REPEAT_MIN_BYTES = 1000
TILE_MIN_BYTES = 100          # below this it is an error page, not an image

# ---------------------------------------------------------------------------
# "Download this area"
# ---------------------------------------------------------------------------
# The map's SAVE control downloads the area currently on screen. Presets are
# (label, min_zoom, max_zoom).
AREA_DOWNLOAD_PRESETS = [
    ("City view", 12, 15),
    ("Street view  -  recommended", 12, 17),
    ("Detailed  -  small area only", 15, 18),
]
AREA_DOWNLOAD_DEFAULT = 1
# Refuse anything larger: at roughly 15 kB a tile this is already a few hundred
# megabytes, fetched from someone else's tile server.
AREA_DOWNLOAD_MAX_TILES = 20000
# Tiles are fetched in small parallel batches with a breath between them. The
# reference app uses 20 at a time; that is kept well down here because OSM's
# usage policy treats heavy parallel bulk fetching as abuse and blocks the IP.
AREA_DOWNLOAD_CONCURRENCY = 8
AREA_DOWNLOAD_BATCH_PAUSE = 0.1   # seconds


HIT_RED        = "#A81818"
HIT_RED_HOVER  = "#C41E1E"
HIT_GOLD       = "#D4B02E"
BG             = "#12100F"
PANEL          = "#1E1B1A"
PANEL_EDGE     = "#3A302E"
TEXT           = "#F0EDE8"
TEXT_MUTED     = "#9A938C"
# Link-up green. Deliberately desaturated: it has to read as green at
# a glance on a dark bar without competing with the red on Arm.
LINK_GREEN     = "#3FA85F"
# Leaflet's top-left control column used to hold zoom, SAVE and SAT, and
# overlays at the map's left edge had to start below it. Those controls
# now sit bottom-right, so this is just breathing room - kept as a named
# constant because it is the hook to raise again if anything returns to
# that corner.
LEAFLET_TOPLEFT_STACK_H = 12

# The one palette. A Day (light) theme used to sit beside this and swap in
# at runtime, but a ground station is read outdoors through a hood or
# indoors in a darkened room, never off a bright white panel - and the swap
# forced every widget to be rebuilt mid-flight to pick up new colours.
# Dark only now; these names stay because the whole file styles itself
# from them.
NIGHT_THEME = {
    "red": "#A81818", "red_hover": "#C41E1E", "gold": "#D4B02E",
    "bg": "#12100F", "panel": "#1E1B1A", "panel_edge": "#3A302E",
    "text": "#F0EDE8", "text_muted": "#9A938C",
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
# Ordered as the operator descends through them: the three VTOL modes
# first (hover-capable, lowest workload), then the fixed-wing ones.
# QHover holds altitude only; QLoiter also holds POSITION, so it is the
# one to reach for when the operator needs both hands free.
MODE_LIST = ["QSTABILIZE", "QHOVER", "QLOITER",
             "MANUAL", "GUIDED", "CRUISE", "AUTO"]
MODE_DISPLAY_NAMES = {
    "QSTABILIZE": "QStabilize", "QHOVER": "QHover", "QLOITER": "QLoiter",
    "QRTL": "QRTL", "QLAND": "QLand", "CRUISE": "Cruise", "AUTO": "Auto",
    # Without these two, MODE_LIST falls back to the raw MAVLink name
    # and the column reads "QStabilize / QHover / QLoiter / MANUAL /
    # GUIDED / Cruise / Auto" - two of seven shouting for no reason.
    "MANUAL": "Manual", "GUIDED": "Guided",
}

# MAV_VTOL_STATE enum: 0=undefined, 1=transition to fixed-wing,
# 2=transition to multicopter/VTOL, 3=VTOL/hover, 4=fixed-wing/cruise
VTOL_STATE_LABELS = {
    0: "", 1: "TRANSITIONING", 2: "TRANSITIONING",
    3: "VTOL MODE", 4: "FIXED-WING",
}
DEFAULT_TAKEOFF_ALT_M = "10"

# ArduCopter flight modes (custom_mode numbers). A separate table on
# purpose: the numbers overlap Plane's with different meanings (Plane 20 is
# QLAND, Copter 20 is GUIDED_NOGPS), so a mode is only ever resolved
# through the table of the interface the operator pressed it in - and that
# interface is only allowed to send when it matches the connected vehicle.
COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
    5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT",
    13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE",
    18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS", 21: "SMART_RTL",
    22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG", 25: "SYSTEMID",
    26: "AUTOROTATE", 27: "AUTO_RTL", 28: "TURTLE",
}
COPTER_MODE_NUMBERS = {name: num for num, name in COPTER_MODES.items()}
# Same ordering idea as MODE_LIST: lowest-workload hold modes first, then
# the ones that fly somewhere on their own.
COPTER_MODE_LIST = ["STABILIZE", "ALT_HOLD", "LOITER", "POSHOLD",
                    "GUIDED", "AUTO", "SMART_RTL"]
COPTER_MODE_DISPLAY_NAMES = {
    "STABILIZE": "Stabilize", "ALT_HOLD": "AltHold", "LOITER": "Loiter",
    "POSHOLD": "PosHold", "GUIDED": "Guided", "AUTO": "Auto",
    "SMART_RTL": "Smart RTL", "LAND": "Land", "RTL": "RTL",
    "BRAKE": "Brake",
}

# One entry per GCS interface. Everything that differs between flying a
# QuadPlane and flying a multirotor hangs off this, so the two interfaces
# cannot end up sharing a table by accident.
#   modes    name -> custom_mode number, for THIS firmware
#   actions  (mode, icon) rows under Takeoff in the Actions pane
#   glyph    assets/<glyph>.svg, the aircraft drawn on both maps
VEHICLE_PROFILES = {
    "vtol": {
        "label": "VTOL", "modes": FLIGHT_MODE_NUMBERS,
        "mode_list": MODE_LIST, "display": MODE_DISPLAY_NAMES,
        "actions": [("QLAND", "land"), ("QRTL", "home")],
        "glyph": "vtol",
    },
    "copter": {
        "label": "Copter", "modes": COPTER_MODE_NUMBERS,
        "mode_list": COPTER_MODE_LIST, "display": COPTER_MODE_DISPLAY_NAMES,
        "actions": [("LAND", "land"), ("RTL", "home"), ("BRAKE", "brake")],
        "glyph": "copter",
    },
}
# Warning colour for "the interface on screen is not the vehicle on the
# link". Not red: red in the header means Arm, and this is a caution about
# what the controls will do, not a control. Not gold either: gold already
# means "this is the one that is up".
INTERFACE_WARN = "#E8892B"

# Safety thresholds - checked before Arm and Takeoff
MIN_SATS_FOR_ARM = 6
MAX_HDOP_FOR_ARM = 2.0
MIN_BATTERY_FOR_ARM = 20  # percent

MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_CMD_NAV_WAYPOINT = 16
HEARTBEAT_TIMEOUT_SECONDS = 5

# ---------------------------------------------------------------------------
# Mission commands offered by the Plan screen's Command dropdown
# ---------------------------------------------------------------------------
# Listed in the same order Mission Planner shows them, so an operator who
# plans in MP finds them where they expect. The numbers are NEVER written out
# here: each entry names its MAV_CMD constant and the value is read from the
# pymavlink dialect the rest of the GCS talks. A hand-typed enum that drifts
# from the dialect would upload a command the aircraft does something ELSE
# with, which is the one failure mode this screen cannot have.
#
# A constant missing from an older pymavlink is dropped from the list rather
# than guessed at - the dropdown then simply does not offer it.
_PLAN_COMMAND_SPEC = [
    ("WAYPOINT", "MAV_CMD_NAV_WAYPOINT"),
    ("TAKEOFF", "MAV_CMD_NAV_TAKEOFF"),
    ("RETURN_TO_LAUNCH", "MAV_CMD_NAV_RETURN_TO_LAUNCH"),
    ("ATTITUDE_TIME", "MAV_CMD_NAV_ATTITUDE_TIME"),
    ("DELAY", "MAV_CMD_NAV_DELAY"),
    ("GUIDED_ENABLE", "MAV_CMD_NAV_GUIDED_ENABLE"),
    ("LAND", "MAV_CMD_NAV_LAND"),
    ("LOITER_TIME", "MAV_CMD_NAV_LOITER_TIME"),
    ("LOITER_TURNS", "MAV_CMD_NAV_LOITER_TURNS"),
    ("LOITER_UNLIM", "MAV_CMD_NAV_LOITER_UNLIM"),
    ("LOITER_TO_ALT", "MAV_CMD_NAV_LOITER_TO_ALT"),
    ("PAYLOAD_PLACE", "MAV_CMD_NAV_PAYLOAD_PLACE"),
    ("SCRIPT_TIME", "MAV_CMD_NAV_SCRIPT_TIME"),
    ("DO_SEND_SCRIPT_MESSAGE", "MAV_CMD_DO_SEND_SCRIPT_MESSAGE"),
    ("SPLINE_WAYPOINT", "MAV_CMD_NAV_SPLINE_WAYPOINT"),
    ("VTOL_TAKEOFF", "MAV_CMD_NAV_VTOL_TAKEOFF"),
    ("VTOL_LAND", "MAV_CMD_NAV_VTOL_LAND"),
    ("IMAGE_START_CAPTURE", "MAV_CMD_IMAGE_START_CAPTURE"),
    ("IMAGE_STOP_CAPTURE", "MAV_CMD_IMAGE_STOP_CAPTURE"),
    ("SET_CAMERA_ZOOM", "MAV_CMD_SET_CAMERA_ZOOM"),
    ("SET_CAMERA_FOCUS", "MAV_CMD_SET_CAMERA_FOCUS"),
    ("SET_CAMERA_SOURCE", "MAV_CMD_SET_CAMERA_SOURCE"),
    ("VIDEO_START_CAPTURE", "MAV_CMD_VIDEO_START_CAPTURE"),
    ("VIDEO_STOP_CAPTURE", "MAV_CMD_VIDEO_STOP_CAPTURE"),
    ("DO_AUX_FUNCTION", "MAV_CMD_DO_AUX_FUNCTION"),
    ("DO_CHANGE_SPEED", "MAV_CMD_DO_CHANGE_SPEED"),
    ("DO_DIGICAM_CONFIGURE", "MAV_CMD_DO_DIGICAM_CONFIGURE"),
    ("DO_DIGICAM_CONTROL", "MAV_CMD_DO_DIGICAM_CONTROL"),
    ("DO_ENGINE_CONTROL", "MAV_CMD_DO_ENGINE_CONTROL"),
    ("DO_GIMBAL_MANAGER_PITCHYAW", "MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW"),
    ("DO_GRIPPER", "MAV_CMD_DO_GRIPPER"),
    ("DO_GUIDED_LIMITS", "MAV_CMD_DO_GUIDED_LIMITS"),
    ("DO_JUMP", "MAV_CMD_DO_JUMP"),
    ("JUMP_TAG", "MAV_CMD_JUMP_TAG"),
    ("DO_JUMP_TAG", "MAV_CMD_DO_JUMP_TAG"),
    ("DO_LAND_START", "MAV_CMD_DO_LAND_START"),
    ("DO_MOUNT_CONTROL", "MAV_CMD_DO_MOUNT_CONTROL"),
    ("DO_PARACHUTE", "MAV_CMD_DO_PARACHUTE"),
    ("DO_REPEAT_RELAY", "MAV_CMD_DO_REPEAT_RELAY"),
    ("DO_REPEAT_SERVO", "MAV_CMD_DO_REPEAT_SERVO"),
    ("DO_SET_CAM_TRIGG_DIST", "MAV_CMD_DO_SET_CAM_TRIGG_DIST"),
    ("DO_SET_HOME", "MAV_CMD_DO_SET_HOME"),
    ("DO_SET_RELAY", "MAV_CMD_DO_SET_RELAY"),
    ("DO_SET_RESUME_REPEAT_DIST", "MAV_CMD_DO_SET_RESUME_REPEAT_DIST"),
    ("DO_SET_ROI", "MAV_CMD_DO_SET_ROI"),
    ("DO_SET_ROI_LOCATION", "MAV_CMD_DO_SET_ROI_LOCATION"),
    ("DO_SET_ROI_NONE", "MAV_CMD_DO_SET_ROI_NONE"),
    ("DO_SET_SERVO", "MAV_CMD_DO_SET_SERVO"),
    ("DO_SPRAYER", "MAV_CMD_DO_SPRAYER"),
    ("DO_WINCH", "MAV_CMD_DO_WINCH"),
    ("CONDITION_DELAY", "MAV_CMD_CONDITION_DELAY"),
    ("CONDITION_DISTANCE", "MAV_CMD_CONDITION_DISTANCE"),
    ("CONDITION_YAW", "MAV_CMD_CONDITION_YAW"),
]


def _build_plan_commands():
    """(ordered [(label, cmd_id)], {cmd_id: label}) for the Command dropdown."""
    ordered, by_id = [], {}
    for label, const in _PLAN_COMMAND_SPEC:
        cmd = getattr(mavutil.mavlink, const, None)
        if cmd is None:
            continue
        ordered.append((label, int(cmd)))
        by_id.setdefault(int(cmd), label)
    return ordered, by_id


PLAN_COMMANDS, PLAN_COMMAND_LABELS = _build_plan_commands()

# Commands that carry a real latitude/longitude, so the table shows their
# coordinates. Everything else (RTL, most of the DO_* and CONDITION_*
# families) is an instruction that happens wherever the aircraft already is;
# those rows show "-" instead of whatever stale or zero coordinate the item
# happens to hold.
PLAN_POSITIONAL_CMDS = {
    cmd for label, cmd in PLAN_COMMANDS
    if label in {"WAYPOINT", "TAKEOFF", "LAND", "LOITER_TIME", "LOITER_TURNS",
                 "LOITER_UNLIM", "LOITER_TO_ALT", "SPLINE_WAYPOINT",
                 "PAYLOAD_PLACE", "VTOL_TAKEOFF", "VTOL_LAND",
                 "DO_SET_HOME", "DO_LAND_START", "DO_SET_ROI",
                 "DO_SET_ROI_LOCATION"}
}

# Of those, the ones the aircraft actually FLIES TO. Only these get a marker
# and a leg on the flight path. The difference matters: a DO_SET_ROI carries a
# coordinate, but it is where the camera points, not somewhere the vehicle
# goes - threading the path line through it would draw a route that is never
# flown, and the same goes for a DO_SET_HOME or a DO_LAND_START. Their
# coordinates are still shown in the table, which is where they are true.
PLAN_PATH_CMDS = {
    cmd for label, cmd in PLAN_COMMANDS
    if label in {"WAYPOINT", "TAKEOFF", "LAND", "LOITER_TIME", "LOITER_TURNS",
                 "LOITER_UNLIM", "LOITER_TO_ALT", "SPLINE_WAYPOINT",
                 "PAYLOAD_PLACE", "VTOL_TAKEOFF", "VTOL_LAND"}
}

# Commands whose param1 really is a time in seconds. The Plan table's "Delay"
# column edits param1, so it is live only for these - param1 on a TAKEOFF is
# the pitch angle and on a DO_JUMP the target sequence number, and typing a
# hold time into either is how a mission ends up flying something nobody
# planned. Their param1 is left exactly as loaded, just not shown as a delay.
# Verified against the dialect's own parameter descriptions - param1 reads
# "Hold time" / "Loiter time" / "Delay" for exactly these, and "Minimum pitch"
# (TAKEOFF), "Number of turns" (LOITER_TURNS) or "Maximum distance to descend"
# (PAYLOAD_PLACE) for the near misses.
# ---------------------------------------------------------------------------
# What param1..param4 MEAN, per command
# ---------------------------------------------------------------------------
# A mission item carries four bare floats. What they mean depends entirely on
# the command: param2 is an acceptance radius on a WAYPOINT, a front
# transition heading on a VTOL_TAKEOFF, a precision-land mode on a LAND and
# the hour of the day on a DELAY. Mission Planner renames its four param
# columns to match the selected row, and this screen now does the same.
#
# WHICH params a command uses, and the long text behind each one, come from
# the pymavlink dialect at runtime - the same source the Command dropdown is
# built from, so it cannot drift from the aircraft's own definition. What is
# hand-written here is only the SHORT NAME shown in a narrow column, because
# the dialect's descriptions are sentences ("Acceptance radius (if the sphere
# with this radius is hit, the waypoint counts as reached)") and a column
# header has room for two words. Anything missing from this table falls back
# to the dialect's own wording, shortened; nothing is invented.
# Names are kept to about nine characters: that is what the column has
# room for, and a header that elides tells the operator less than a
# short one. The cell's own tooltip always spells the parameter out.
PLAN_PARAM_NAMES = {
    "WAYPOINT": ("Delay", "Acc radius", "Pass by", "Yaw angle"),
    "SPLINE_WAYPOINT": ("Delay", None, None, None),
    "TAKEOFF": ("Min pitch", None, None, "Yaw angle"),
    "VTOL_TAKEOFF": (None, "Trans hdg", None, "Yaw angle"),
    "LAND": ("Abort alt", "Prec land", None, "Yaw angle"),
    "VTOL_LAND": ("Land opts", None, "Apch alt", "Yaw angle"),
    "LOITER_TIME": ("Time", None, "Radius", "Xtrack"),
    "LOITER_TURNS": ("Turns", None, "Radius", "Xtrack"),
    "LOITER_UNLIM": (None, None, "Radius", "Yaw angle"),
    "LOITER_TO_ALT": ("Head req", "Radius", None, "Xtrack"),
    "PAYLOAD_PLACE": ("Max desc", None, None, None),
    "ATTITUDE_TIME": ("Time", "Roll", "Pitch", "Yaw"),
    "DELAY": ("Delay", "Hour", "Minute", "Second"),
    "GUIDED_ENABLE": ("Enable", None, None, None),
    "SCRIPT_TIME": ("Cmd #", "Timeout", "arg1", "arg2"),
    "DO_SEND_SCRIPT_MESSAGE": ("ID", "Value 1", "Value 2", "Value 3"),
    "CONDITION_DELAY": ("Delay", None, None, None),
    "CONDITION_DISTANCE": ("Distance", None, None, None),
    "CONDITION_YAW": ("Angle", "Speed", "Direction", "Relative"),
    "DO_JUMP": ("WP num", "Repeat", None, None),
    "JUMP_TAG": ("Tag", None, None, None),
    "DO_JUMP_TAG": ("Tag", "Repeat", None, None),
    "DO_CHANGE_SPEED": ("Speed type", "Speed", "Throttle", None),
    "DO_SET_ROI": ("ROI mode", "WP index", "ROI index", None),
    "DO_SET_HOME": ("Use curr", None, None, None),
    "DO_SET_SERVO": ("Servo #", "PWM", None, None),
    "DO_SET_RELAY": ("Relay #", "Setting", None, None),
    "DO_REPEAT_SERVO": ("Servo #", "PWM", "Count", "Cycle time"),
    "DO_REPEAT_RELAY": ("Relay #", "Count", "Cycle time", None),
    "DO_SET_CAM_TRIGG_DIST": ("Distance", "Shutter", "Trig now", None),
    "DO_SET_RESUME_REPEAT_DIST": ("Distance", None, None, None),
    "DO_GRIPPER": ("Gripper #", "Action", None, None),
    "DO_WINCH": ("Winch #", "Action", "Length", "Rate"),
    "DO_PARACHUTE": ("Action", None, None, None),
    "DO_SPRAYER": ("Enable", None, None, None),
    "DO_AUX_FUNCTION": ("Function", "Level", None, None),
    "DO_ENGINE_CONTROL": ("Start", "Cold start", "Ht delay", "Options"),
    "DO_GUIDED_LIMITS": ("Timeout", "Min alt", "Max alt", "Horiz limit"),
    "DO_MOUNT_CONTROL": ("Pitch", "Roll", "Yaw", None),
    "DO_GIMBAL_MANAGER_PITCHYAW": ("Pitch", "Yaw", "Pitch rate", "Yaw rate"),
    "DO_DIGICAM_CONFIGURE": ("Mode", "Shutter", "Aperture", "ISO"),
    "DO_DIGICAM_CONTROL": ("Session", "Zoom pos", "Zoom step", "Focus lock"),
    "IMAGE_START_CAPTURE": ("Camera ID", "Interval", "Count", "Sequence"),
    "IMAGE_STOP_CAPTURE": ("Camera ID", None, None, None),
    "SET_CAMERA_ZOOM": ("Zoom type", "Zoom val", None, None),
    "SET_CAMERA_FOCUS": ("Focus type", "Focus val", None, None),
    "SET_CAMERA_SOURCE": ("Camera ID", "Primary", "Secondary", None),
    "VIDEO_START_CAPTURE": ("Stream ID", "Status freq", None, None),
    "VIDEO_STOP_CAPTURE": ("Stream ID", None, None, None),
}

# Dialect wording that means "this command does not use this parameter".
_PARAM_UNUSED = ("", "empty", "reserved", "user defined", "user-defined")


def _dialect_params(cmd):
    """{1..4: description} for a command, straight from the dialect."""
    entry = mavutil.mavlink.enums.get("MAV_CMD", {}).get(int(cmd))
    return (getattr(entry, "param", None) or {}) if entry is not None else {}


def _shorten(desc):
    """First clause of a dialect description, for a command with no name here."""
    text = re.split(r"[.(,;:]| - | if | in degrees", desc)[0].strip()
    text = re.sub(r"\s+", " ", text)
    return text[:18] if text else None


def plan_param_spec(cmd):
    """[(short name or None, full description or None)] for param1..param4.

    A name of None means this command does not use that parameter: the cell
    shows "-", cannot be edited, and the stored value is left exactly as
    loaded. That is the rule that stops a number typed under one command
    reaching the aircraft as something else entirely under another."""
    label = PLAN_COMMAND_LABELS.get(int(cmd))
    names = PLAN_PARAM_NAMES.get(label, (None, None, None, None))
    described = _dialect_params(cmd)
    spec = []
    for i in range(4):
        desc = (described.get(i + 1) or "").strip()
        used = desc and desc.lower().rstrip(".") not in _PARAM_UNUSED \
            and not desc.lower().startswith("reserved")
        if not used:
            spec.append((None, None))
            continue
        spec.append((names[i] or _shorten(desc) or "param%d" % (i + 1), desc))
    return spec


def plan_command_label(cmd):
    """Human name for a MAV_CMD, falling back to the raw number for a command
    this build does not know - never a silent 'WAYPOINT'."""
    return PLAN_COMMAND_LABELS.get(int(cmd), f"CMD {int(cmd)}")


def waypoint_has_position(wp):
    """The item carries a lat/lon worth showing in the table."""
    return int(wp.get("command", MAV_CMD_NAV_WAYPOINT)) in PLAN_POSITIONAL_CMDS


def waypoint_on_path(wp):
    """The aircraft flies to this item, so it belongs on the map and on the
    flight-path line."""
    return int(wp.get("command", MAV_CMD_NAV_WAYPOINT)) in PLAN_PATH_CMDS


def waypoint_drawn(wp):
    """On the flight path AND placed somewhere: what gets a marker.

    A copter TAKEOFF normally carries no position - lat/lon 0, 0, which
    ArduPilot ignores because the aircraft climbs where it stands (the swarm
    upload adds one like that, and missions read back from a drone carry
    one). Drawn at 0, 0 it put marker 1 off West Africa and ran the dashed
    path line from there to waypoint 2, right across the map. Such items
    stay in the table; they just have nothing to show on the map. Same
    0/0 rule as mission_path_points uses for the distance."""
    if not waypoint_on_path(wp):
        return False
    lat, lon = wp.get("lat"), wp.get("lon")
    if lat is None or lon is None:
        return False
    return not (float(lat) == 0.0 and float(lon) == 0.0)


def haversine_m(lat1, lon1, lat2, lon2):
    """Great-circle distance between two coordinates, in metres.

    Ground distance, not slant range: the climb over a leg is a rounding
    error against its length at any range a mission covers, and ground
    distance is what an operator is checking the number against.
    """
    radius = 6371008.8                  # IUGG mean Earth radius
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi = p2 - p1
    dlam = math.radians(lon2 - lon1)
    a = (math.sin(dphi / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dlam / 2) ** 2)
    return 2 * radius * math.asin(min(1.0, math.sqrt(a)))


def mission_path_points(waypoints, home=None):
    """The coordinates the aircraft actually flies through, in order.

    Only items it flies TO are counted (`waypoint_on_path`) - a DO_ or
    CONDITION_ command carries no position and adds no distance. 0/0 is
    dropped as well: it is the "never placed" value a positioned row holds
    before anything is put on the map, and treating Null Island as a real
    waypoint would add several thousand kilometres to the total.

    Home leads the list when it is known, because the leg out to the first
    waypoint is flown - leaving it out understates a mission that starts
    some way from the launch point.
    """
    points = []
    for wp in waypoints:
        if not waypoint_on_path(wp):
            continue
        lat, lon = wp.get("lat"), wp.get("lon")
        if lat is None or lon is None:
            continue
        lat, lon = float(lat), float(lon)
        if lat == 0.0 and lon == 0.0:
            continue
        points.append((lat, lon))
    if home is not None and points:
        points.insert(0, (float(home["lat"]), float(home["lon"])))
    return points


def mission_length_m(waypoints, home=None):
    """Total ground distance flown through the plan.

    Returns (metres, legs, started_from_home). The return leg after the last
    waypoint is NOT included - what RTL costs depends on the mode the
    aircraft ends in, which the plan does not fix.
    """
    points = mission_path_points(waypoints, home)
    total = sum(haversine_m(points[i][0], points[i][1],
                            points[i + 1][0], points[i + 1][1])
                for i in range(len(points) - 1))
    from_home = home is not None and bool(points)
    return total, max(0, len(points) - 1), from_home


# ---------------------------------------------------------------------------
# Parameter metadata (the Parameter screen's Options column)
# ---------------------------------------------------------------------------
# ArduPilot publishes what each parameter accepts - the enumerated choices, the
# numeric range, the bitmask labels - as apm.pdef.json, about 2 MB per vehicle.
# tools/build_param_meta.py distils the four vehicle types down to just those
# three things and writes param_meta.json next to this file, which is read from
# DISK: an operator on a runway has no internet, and a parameter screen that
# only explains itself when online is no use where it is actually needed.
#
# Shape, per parameter name:
#   {"v": [[value, label], ...],   # enumerated choices -> a dropdown
#    "r": [low, high],             # numeric range      -> shown as "low high"
#    "b": [[bit, label], ...],     # bitmask labels
#    "u": "deg/s"}                 # units
PARAM_META_FILE = "param_meta.json"
_PARAM_META = None


def param_metadata():
    """The whole table, loaded once on first use.

    Lazily, and never fatally: a missing or damaged file costs the Options
    column and nothing else. The GCS still connects, still reads and writes
    parameters, and still flies."""
    global _PARAM_META
    if _PARAM_META is None:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            PARAM_META_FILE)
        try:
            with open(path, "r", encoding="utf-8") as f:
                _PARAM_META = json.load(f)
        except (OSError, ValueError):
            _PARAM_META = {}
    return _PARAM_META


def param_options(name):
    """What this parameter accepts, or {} if the table has never heard of it."""
    entry = param_metadata().get(name)
    return entry if isinstance(entry, dict) else {}


def param_option_label(choice, label):
    """'0: Disabled' - the value first, because that is what gets written to
    the aircraft and what every ArduPilot document refers to."""
    return f"{choice}: {label}"

def _option_number(value):
    """0.0 reads as '0'. The value is what gets written to the aircraft, and
    ArduPilot's own documents write these as whole numbers."""
    return int(value) if float(value).is_integer() else value


def _option_pairs(spec):
    """[(value, label)] from either shape param_meta.json has carried: a list
    of pairs, or an object keyed by value. A malformed entry costs one line in
    the dialog rather than the whole Parameter screen."""
    if isinstance(spec, dict):
        spec = list(spec.items())
    pairs = []
    for entry in spec or ():
        try:
            value, label = entry
            pairs.append((float(value), str(label)))
        except (TypeError, ValueError):
            continue
    return pairs

def param_option_list(meta):
    """Every setting a parameter accepts, or None when it has none named.

    Static: it lists what is on offer and never marks which is in force. The
    Value column already says that, and a marker here only invited the reading
    that value 0 means "the option labelled 0 is selected" - true for an enum,
    false for a bitmask, where 0 means no bits are set at all.

    Both kinds print the number the flight controller actually stores, so
    anything on this line can be typed straight into the Value cell. For an
    enum that is the setting's own value; for a bitmask it is the bit's
    decimal weight, and the parameter's value is the sum of the ones wanted.
    """
    choices = _option_pairs(meta.get("v"))
    if choices:
        return "   ".join(param_option_label(_option_number(c), l)
                          for c, l in choices)
    bits = _option_pairs(meta.get("b"))
    if bits:
        return "   ".join(f"{int(bit)} : {label}"
                          for bit, label in bits)
    
GPS_FIX_TYPES = {0: "No GPS", 1: "No Fix", 2: "2D Fix", 3: "3D Fix", 4: "DGPS", 5: "RTK Float", 6: "RTK Fixed"}


def _solid_png(rgb, size=256):
    """A single-colour PNG assembled by hand.

    Used for the placeholder tile. Written out byte by byte rather than with
    an imaging library so the GCS keeps its short dependency list - it is
    only a header, one deflated scanline block and a terminator."""
    red, green, blue = rgb
    raw = b"".join(b"\x00" + bytes((red, green, blue)) * size for _ in range(size))

    def chunk(tag, payload):
        body = tag + payload
        return (struct.pack(">I", len(payload)) + body
                + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF))

    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6))
            + chunk(b"IEND", b""))


TILE_PATH_RE = re.compile(
    r"^/map_tiles/(street|satellite)/(\d+)/(\d+)/(\d+)\.(png|jpg)$")
TILE_CONTENT_TYPES = {"png": "image/png", "jpg": "image/jpeg"}


class TileValidator:
    """Keeps error tiles out of the offline cache.

    A blocked or rate-limited tile server may answer with HTTP 200 and a
    valid image that reads 'Access blocked' - indistinguishable from a real
    tile to anything that only checks the status code. Stored, it becomes
    permanent: the GCS would show it in the field, over the operating area,
    with nothing to mark it as bogus.

    Two checks. Known offenders are matched by content hash outright. Anything
    else that comes back byte-identical for TILE_REJECT_REPEATS different
    coordinates is treated as an error tile from then on - a real map tile is
    never the same picture in a dozen places. Shared by the live cache and the
    area downloader, so one blocked response teaches both."""

    def __init__(self):
        self._lock = threading.Lock()
        self._seen = {}               # md5 -> set of coordinates it arrived for
        self._rejected = {}           # md5 -> why
        self.rejections = 0
        self.last_reason = None

    def _reject(self, digest, reason):
        self._rejected[digest] = reason
        self.rejections += 1
        self.last_reason = reason

    def accepts(self, data, layer, z, x, y):
        """True if this payload should be cached."""
        if not data or len(data) < TILE_MIN_BYTES:
            return False              # an error page, or nothing at all
        digest = hashlib.md5(data).hexdigest()
        with self._lock:
            known = TILE_REJECT_MD5.get(digest)
            if known is not None:
                self._reject(digest, known)
                return False
            if digest in self._rejected:
                self.rejections += 1
                return False
            if len(data) < TILE_REPEAT_MIN_BYTES:
                return True       # too small to be a notice; blank map tile
            coords = self._seen.setdefault(digest, set())
            coords.add((layer, z, x, y))
            if len(coords) >= TILE_REJECT_REPEATS:
                self._reject(
                    digest,
                    f"identical image returned for {len(coords)} different "
                    f"tiles - the server is refusing, not mapping")
                return False
        return True


class TileCache:
    """The offline tile store, and the rule for filling gaps in it.

    Disk first, network second - and anything fetched from the network is
    KEPT, so flying or panning over an area while there is a link caches it
    for the next sortie without one. A tile that can be had from neither is
    answered with a flat grey square: an operator sees an obviously empty
    area rather than a broken-image icon or a hole in the map.

    Shared by every tile-server thread, so the counters are taken under a
    lock. The on-disk layout is unchanged - map_tiles/<layer>/<z>/<x>/<y>.ext
    - which is what download_tiles.py writes and what the pre-packed tiles
    already shipping with the repo use."""

    def __init__(self, root, validator=None):
        self.root = root                  # .../GCS_Project/map_tiles
        self.validator = validator or TileValidator()
        self._lock = threading.Lock()
        self._failures = 0                # consecutive network failures
        self._offline_until = 0.0
        self.hits = 0
        self.fetched = 0
        self.placeholders = 0
        self._last_placeholder = 0.0
        self._placeholder_png = None

    # ----- disk -----------------------------------------------------------
    def path_for(self, layer, z, x, y, ext):
        return os.path.join(self.root, layer, str(z), str(x), f"{y}.{ext}")

    @staticmethod
    def read(path):
        try:
            if os.path.getsize(path) > 0:
                with open(path, "rb") as handle:
                    return handle.read()
        except OSError:
            pass                          # missing, unreadable, or empty
        return None

    @staticmethod
    def store(path, data):
        """Write a tile via a temp file, so a reader can never pick up a
        half-written one - the download thread and the map are both looking
        at this folder at the same time."""
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = f"{path}.{os.getpid()}.{threading.get_ident()}.part"
        try:
            with open(tmp, "wb") as handle:
                handle.write(data)
            os.replace(tmp, path)
        except OSError:
            try:
                os.remove(tmp)
            except OSError:
                pass

    def count_tiles(self):
        """How many tiles are cached. Walks the tree, so call it off the
        back of an operator action rather than on a timer."""
        total = 0
        for _dirpath, _dirnames, filenames in os.walk(self.root):
            total += sum(1 for name in filenames if not name.endswith(".part"))
        return total

    # ----- network --------------------------------------------------------
    def offline(self):
        return time.monotonic() < self._offline_until

    def _note_failure(self):
        with self._lock:
            self._failures += 1
            if self._failures >= TILE_OFFLINE_AFTER_FAILURES:
                self._offline_until = (time.monotonic()
                                       + TILE_OFFLINE_BACKOFF_SECONDS)
                self._failures = 0

    def fetch(self, layer, z, x, y):
        """One tile from upstream, or None if it cannot be had."""
        if self.offline():
            return None                   # backing off; do not stall the map
        source = TILE_SOURCES.get(ACTIVE_TILE_SOURCE)
        if source is None or layer not in source:
            return None
        url = source[layer].replace("{key}", TILE_API_KEY).format(z=z, x=x, y=y)
        request = urllib.request.Request(
            url, headers={"User-Agent": TILE_USER_AGENT})
        try:
            with urllib.request.urlopen(request, timeout=TILE_FETCH_TIMEOUT) as resp:
                data = resp.read()
        except Exception:
            self._note_failure()
            return None
        if not self.validator.accepts(data, layer, z, x, y):
            # A refusal dressed up as a tile. Treat it as a failure so the
            # backoff engages instead of asking again for every tile on
            # screen, and never let it reach the disk.
            self._note_failure()
            return None
        with self._lock:
            self._failures = 0
            self.fetched += 1
        return data

    # ----- placeholder ----------------------------------------------------
    def placeholder(self):
        if self._placeholder_png is None:
            self._placeholder_png = _solid_png(TILE_PLACEHOLDER_COLOR)
        with self._lock:
            self.placeholders += 1
            self._last_placeholder = time.monotonic()
        return self._placeholder_png

    def serving_placeholders(self, within=4.0):
        """True if a grey tile went out just now - i.e. the operator is
        looking at an area that is neither cached nor reachable. Drives the
        map's 'no offline map data' hint."""
        return (self._last_placeholder > 0.0
                and time.monotonic() - self._last_placeholder < within)

    # ----- the one call the tile server makes ------------------------------
    def get(self, layer, z, x, y, ext):
        """(bytes, content_type, is_placeholder) for a single tile."""
        path = self.path_for(layer, z, x, y, ext)
        data = self.read(path)
        if data is not None:
            with self._lock:
                self.hits += 1
            return data, TILE_CONTENT_TYPES[ext], False
        data = self.fetch(layer, z, x, y)
        if data is not None:
            self.store(path, data)
            return data, TILE_CONTENT_TYPES[ext], False
        return self.placeholder(), "image/png", True


class _SmartTileHandler(http.server.SimpleHTTPRequestHandler):
    """Serves the GCS_Project folder to the map, but answers tile URLs
    through the TileCache instead of straight off disk."""

    def __init__(self, *args, tile_cache=None, **kwargs):
        # Must be set BEFORE super().__init__ - the base class handles the
        # whole request from inside its own constructor.
        self.tile_cache = tile_cache
        super().__init__(*args, **kwargs)

    def do_GET(self):
        match = TILE_PATH_RE.match(self.path.split("?", 1)[0])
        if match is None or self.tile_cache is None:
            return super().do_GET()       # leaflet/, assets/, everything else
        layer, z, x, y, ext = match.groups()
        data, content_type, placeholder = self.tile_cache.get(
            layer, int(z), int(x), int(y), ext)
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        # A grey square must never be cached by the web view, or the area
        # stays grey for the rest of the session once the link comes back.
        self.send_header("Cache-Control",
                         "no-store" if placeholder else "max-age=86400")
        self.end_headers()
        try:
            self.wfile.write(data)
        except OSError:
            # The map panned or zoomed away and cancelled the request
            # mid-write. Routine, and noisy if left to reach stderr - on
            # Windows it arrives as ConnectionAbortedError (WinError 10053),
            # not the BrokenPipeError the same thing raises elsewhere.
            pass

    def log_message(self, *args, **kwargs):
        pass                              # every tile would print a line


class LocalTileServer:
    def __init__(self, directory, port=LOCAL_TILE_PORT, tile_cache=None):
        self.directory = directory
        self.port = port
        self.tile_cache = tile_cache
        self.httpd = None
        self.thread = None

    def start(self):
        handler = functools.partial(
            _SmartTileHandler, directory=self.directory,
            tile_cache=self.tile_cache,
        )
        self.httpd = http.server.ThreadingHTTPServer(("127.0.0.1", self.port), handler)
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()

    def stop(self):
        if self.httpd is not None:
            self.httpd.shutdown()


# Top-down VTOL quadplane, nose-UP at 0 deg so the CSS rotation angle is the
# compass heading directly. Defined once and injected into both map templates
# by _fill_map_template, so the Data and Plan maps cannot drift apart.
#
# The artwork is assets/vtol.svg - the traced airframe drawing, used as-is and
# served over the local tile server rather than inlined, because it is ~750 kB
# of path data and both maps would otherwise carry a copy in their HTML.
#
# Two caveats operators should know about, both inherent to a photo trace:
#   - It is a grey aircraft with no high-contrast nose marker, so heading is
#     read from the silhouette alone. The drop-shadow below is the only thing
#     separating it from the tiles; without it the airframe disappears against
#     dark satellite imagery. Drop that filter and the icon is pixel-exact.
#   - At the 42-44 px it renders, much of the traced detail is still below
#     the resolution of the marker.
#
# setDroneGlyph('vtol' | 'copter') swaps the artwork in place (assets/<name>.svg)
# when the operator changes between the VTOL and Copter interfaces; the
# marker, its trail and its heading are kept.
DRONE_GLYPH_JS = """
    var droneGlyphName = 'vtol';
    function droneGlyphSrc() {
        return 'http://127.0.0.1:__PORT__/assets/' + droneGlyphName + '.svg';
    }
    // The copter drawing fills its whole square while the VTOL is mostly thin
    // wing, so the copter is drawn smaller to take about the same space.
    function droneGlyphScale() { return droneGlyphName === 'copter' ? 'scale(0.78)' : 'none'; }
    // The arrow keeps the same small gap ahead of the (scaled) nose.
    function droneArrowTop(size) { return (droneGlyphName === 'copter' ? Math.round(size * 0.11) : 0) - 11; }
    function setDroneGlyph(name) {
        droneGlyphName = name;
        var imgs = document.querySelectorAll('.drone-rot img');
        for (var i = 0; i < imgs.length; i++) {
            imgs[i].src = droneGlyphSrc();
            imgs[i].style.transform = droneGlyphScale();
            var a = imgs[i].parentNode.querySelector('.drone-arrow');
            if (a) a.style.top = droneArrowTop(imgs[i].width) + 'px';
        }
    }
    // The heading arrow (HIT gold) sits just ahead of the nose, outside the
    // drawing, and turns with it: the artwork alone does not show which way
    // the nose points at marker size.
    function droneGlyph(size) {
        var h = size / 2;
        return '<div class="drone-rot" style="position:relative;width:' + size + 'px;height:' + size + 'px;' +
               'transform:rotate(0deg);transform-origin:50% 50%;' +
               'transition:transform 120ms linear;">' +
          '<img src="' + droneGlyphSrc() + '" ' +
               'width="' + size + '" height="' + size + '" ' +
               'style="display:block;width:' + size + 'px;height:' + size + 'px;' +
               'transform:' + droneGlyphScale() + ';' +
               'filter:drop-shadow(0 0 1px #14110D) drop-shadow(0 0 2px #14110D);"/>' +
          '<svg class="drone-arrow" width="16" height="12" viewBox="0 0 16 12" ' +
               'style="position:absolute;left:' + (h - 8) + 'px;top:' + droneArrowTop(size) + 'px;overflow:visible;">' +
               '<path d="M8 0 L15 11 L1 11 Z" fill="#D4B02E" stroke="#14110D" stroke-width="1.3" ' +
               'stroke-linejoin="round"/></svg>' +
          '</div>';
    }
"""


# Map furniture shared by BOTH maps, injected by _fill_map_template so the
# Data and Plan screens cannot drift apart:
#
#   - the SAVE control, which downloads the area currently on screen. It only
#     RECORDS the request; Python polls getDownloadRequest(), asks the
#     operator for a detail level and runs the download. Same record-and-poll
#     shape as the click / goto handlers, so no QWebChannel is needed.
#   - the offline hint. Tiles that cannot be fetched now come back as flat
#     grey squares (see TileCache), so Leaflet's 'tileerror' never fires any
#     more - Python watches the cache and calls setOfflineHint() instead.
MAP_TOOLS_JS = """
    var dlSeq = 0, dlBounds = null;
    var DownloadControl = L.Control.extend({
        options: { position: 'bottomright' },
        onAdd: function () {
            // 34x34, matching the SAT icon above and the Actions/Modes
            // toggles elsewhere on the map - one consistent square-icon
            // size for every button that floats over it.
            var wrap = L.DomUtil.create('div', 'leaflet-bar leaflet-control');
            wrap.style.marginTop = '4px';
            wrap.style.border = '1px solid #D4B02E';
            wrap.style.borderRadius = '6px';
            wrap.style.overflow = 'hidden';
            var link = L.DomUtil.create('a', '', wrap);
            link.href = '#';
            link.title = 'Download the visible area for offline use';
            link.style.width = '34px';
            link.style.height = '34px';
            link.style.display = 'flex';
            link.style.alignItems = 'center';
            link.style.justifyContent = 'center';
            link.style.background = 'rgba(30,27,26,0.92)';
            link.style.textDecoration = 'none';
            link.innerHTML =
                '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" ' +
                'stroke="#D4B02E" stroke-width="2" stroke-linecap="round" ' +
                'stroke-linejoin="round">' +
                '<path d="M21 15v4a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-4"/>' +
                '<polyline points="7 10 12 15 17 10"/>' +
                '<line x1="12" y1="15" x2="12" y2="3"/></svg>';
            L.DomEvent.on(link, 'click', function (e) {
                L.DomEvent.stop(e);
                var b = map.getBounds();
                dlBounds = {south: b.getSouth(), north: b.getNorth(),
                            west: b.getWest(), east: b.getEast()};
                dlSeq += 1;
            });
            L.DomEvent.disableClickPropagation(wrap);
            return wrap;
        }
    });
    map.addControl(new DownloadControl());
    // Reposition zoom AFTER every other bottom-right control exists.
    // setPosition detaches and re-appends, so whichever call runs last
    // ends up rightmost in the flex row.
    map.zoomControl.setPosition('bottomright');
    function getDownloadRequest() {
        return JSON.stringify({seq: dlSeq, bounds: dlBounds});
    }

    var offlineHint = document.createElement('div');
    offlineHint.style.cssText = 'position:absolute; top:50%; left:50%;' +
        'transform:translate(-50%,-50%); background:rgba(30,27,26,0.92); color:#9A938C;' +
        'padding:10px 18px; border-radius:8px; font-family:sans-serif; font-size:13px;' +
        'display:none; z-index:1500; border:1px solid #3A302E; pointer-events:none; text-align:center;';
    offlineHint.innerText = 'No map data here yet - connect to the internet, ' +
                            'or use SAVE to download this area';
    document.body.appendChild(offlineHint);
    function setOfflineHint(show) {
        offlineHint.style.display = show ? 'block' : 'none';
    }
"""


DATA_MAP_HTML_TEMPLATE = """
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <link rel="stylesheet" href="http://127.0.0.1:__PORT__/leaflet/leaflet.css" />
  <script src="http://127.0.0.1:__PORT__/leaflet/leaflet.js"></script>
  <style> html, body, #map { height: 100%; margin: 0; background: #16130F; }
    /* The bottom-right corner runs as a ROW rather than Leaflet's
       default vertical stack: SAVE, then SAT, then zoom at the far
       right. Leaflet floats controls and clears them, so both have
       to be undone for flex to take effect. */
    .leaflet-bottom.leaflet-right { display: flex; flex-direction: row;
      align-items: flex-end; }
    .leaflet-bottom.leaflet-right .leaflet-control { float: none;
      clear: none; margin: 0 0 10px 8px; }
  </style>
</head>
<body>
  <div id="map"></div>
  <script>
    var map = L.map('map', { attributionControl: false }).setView([__CENTER_LAT__, __CENTER_LON__], 13);
    var streetLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/street/{z}/{x}/{y}.png', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__
    });
    var satelliteLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/satellite/{z}/{x}/{y}.jpg', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__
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
        options: { position: 'bottomright' },
        onAdd: function () {
            // 34x34: matched to the Actions/Modes toggle icons on the map
            // overlay, so every square icon button on screen is the same
            // size. That means no room for the old SAT/MAP text label -
            // the icon itself now swaps (a satellite dish going TO
            // satellite view, a grid going TO street view) and the target
            // is named in the tooltip instead.
            var wrap = L.DomUtil.create('div', 'leaflet-bar leaflet-control');
            wrap.style.border = '1px solid #D4B02E';
            wrap.style.borderRadius = '6px';
            wrap.style.overflow = 'hidden';
            var link = L.DomUtil.create('a', '', wrap);
            link.href = '#';
            link.style.width = '34px';
            link.style.height = '34px';
            link.style.display = 'flex';
            link.style.alignItems = 'center';
            link.style.justifyContent = 'center';
            link.style.background = 'rgba(30,27,26,0.92)';
            link.style.textDecoration = 'none';
            var SAT_ICON =
                '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" ' +
                'stroke="#D4B02E" stroke-width="2" stroke-linecap="round" ' +
                'stroke-linejoin="round">' +
                '<path d="M12 2 2 7l10 5 10-5-10-5z"/>' +
                '<path d="M2 17l10 5 10-5"/><path d="M2 12l10 5 10-5"/></svg>';
            var STREET_ICON =
                '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" ' +
                'stroke="#D4B02E" stroke-width="2" stroke-linecap="round" ' +
                'stroke-linejoin="round">' +
                '<path d="M4 19V9l8-5 8 5v10"/><path d="M4 19h16"/>' +
                '<path d="M9 19v-6h6v6"/></svg>';
            window.__syncLayerBtn = function () {
                var goingToSat = (activeLayer === 'street');
                link.innerHTML = goingToSat ? SAT_ICON : STREET_ICON;
                link.title = goingToSat ? 'Switch to satellite view'
                                        : 'Switch to street view';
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
    /* Heading-aware drone marker. The glyph is an SVG dart drawn pointing
       NORTH at 0 deg, so the CSS rotation angle IS the compass heading -
       no guessing which way a given font renders the nose of an emoji.
       Leaflet writes its own transform on the marker's ROOT element to
       position it, so the rotation must go on an inner div or Leaflet
       would overwrite it on the next pan. */
__DRONE_GLYPH_FN__
    var droneIcon = L.divIcon({
        html: droneGlyph(44), className: '', iconSize: [44,44], iconAnchor: [22,22]
    });
    var marker = L.marker([__CENTER_LAT__, __CENTER_LON__], {icon: droneIcon}).addTo(map);
    var droneHeading = 0;
    function applyDroneHeading(mk) {
        if (!mk) return;
        var el = mk.getElement();
        if (!el) return;                     /* not attached to the DOM yet */
        var rot = el.querySelector('.drone-rot');
        if (rot) rot.style.transform = 'rotate(' + droneHeading + 'deg)';
    }
    function setDroneHeading(hdg) {
        droneHeading = hdg;
        applyDroneHeading(marker);
    }
    var pathLine = L.polyline([], {color: '#D4B02E', weight: 3}).addTo(map);
    var pathPoints = [];
    var firstFix = true;
    function updateDrone(lat, lon, hdg) {
        var pos = [lat, lon];
        marker.setLatLng(pos);
        /* null/undefined heading (no ATTITUDE yet) leaves the last angle */
        if (typeof hdg === 'number') setDroneHeading(hdg);
        pathPoints.push(pos);
        pathLine.setLatLngs(pathPoints);
        // Tiles are cached on demand wherever the aircraft goes, so there is
        // no fixed "covered area" to stay inside any more - always follow.
        if (firstFix) { map.setView(pos, 16); firstFix = false; }
        else { map.panTo(pos); }
    }
    function clearPath() { pathPoints = []; pathLine.setLatLngs(pathPoints); firstFix = true; }

    // --- Mission waypoints mirrored from the Plan screen -------------------
    var missionMarkers = [];
    var missionLine = L.polyline([], {color:'#A81818', weight:2, dashArray:'5,5'}).addTo(map);
    function addMissionWaypoint(index, lat, lon) {
        var icon = L.divIcon({
            html: '<div style="background:#A81818;color:white;border-radius:50%;width:20px;height:20px;' +
                  'display:flex;align-items:center;justify-content:center;font-size:10px;font-weight:bold;' +
                  'border:2px solid white;">' + index + '</div>',
            className:'', iconSize:[20,20], iconAnchor:[10,10]
        });
        var m = L.marker([lat, lon], {icon: icon}).addTo(map);
        missionMarkers.push(m);
        missionLine.setLatLngs(missionMarkers.map(function(mk){ return mk.getLatLng(); }));
    }
    function clearMissionWaypoints() {
        missionMarkers.forEach(function(m){ map.removeLayer(m); });
        missionMarkers = [];
        missionLine.setLatLngs([]);
    }

    // --- "Go to this position" target ------------------------------------
    // A map pin, not the numbered disc mission waypoints use - a goto is
    // NOT part of the mission, it is one GUIDED command the numbered
    // sequence knows nothing about, and needed a shape that does not read
    // as belonging to that list.
    //
    // The path is the Lucide "MapPin" glyph - a cubic-bezier teardrop
    // rather than the hand-built one this used before, which was larger
    // than it needed to be and had a visibly uneven curve where the arcs
    // met the body. Gold, to match SAT/SAVE and the rest of the theme's
    // "look here" colour, with a dark centre hole standing in for the
    // waypoint markers' number.
    //
    // iconAnchor is the pin's TIP, not its centre - a pin points at the
    // coordinate from below, so the tip is what has to sit exactly on
    // (lat, lon). Getting this wrong is the classic pin bug: the marker
    // looks like it is floating above the actual target.
    var GOTO_PIN_SVG =
        '<svg width="24" height="24" viewBox="0 0 24 24" xmlns="http://www.w3.org/2000/svg">' +
        '<path d="M21 10c0 7-9 13-9 13s-9-6-9-13a9 9 0 0 1 18 0z" ' +
        'fill="#D4B02E" stroke="#8A6F1A" stroke-width="1"/>' +
        '<circle cx="12" cy="10" r="3.4" fill="#12100F"/>' +
        '</svg>';
    var gotoMarker = null;
    function setGotoMarker(lat, lon) {
        var icon = L.divIcon({
            html: GOTO_PIN_SVG, className: '',
            iconSize: [24, 24], iconAnchor: [12, 23]
        });
        if (gotoMarker) { gotoMarker.setLatLng([lat, lon]); gotoMarker.setIcon(icon); }
        else { gotoMarker = L.marker([lat, lon], {icon: icon}).addTo(map); }
        gotoMarker.bindTooltip('Go to here', {direction: 'top', offset: [0, -20]});
    }
    function clearGotoMarker() {
        if (gotoMarker) { map.removeLayer(gotoMarker); gotoMarker = null; }
    }

    // --- Aerial Survey computed ground target ------------------------------
    var aerialSurveyMarker = null;

    function aerialSurveyIcon() {
        return L.divIcon({
            html: '<div style="width:26px;height:26px;position:relative;">' +
                  '<div style="position:absolute;left:11px;top:0;width:4px;height:26px;' +
                  'background:#D4B02E;"></div>' +
                  '<div style="position:absolute;top:11px;left:0;width:26px;height:4px;' +
                  'background:#D4B02E;"></div>' +
                  '<div style="position:absolute;left:6px;top:6px;width:14px;height:14px;' +
                  'border-radius:50%;border:3px solid #A81818;background:rgba(168,24,24,0.35);' +
                  '"></div></div>',
            className: '', iconSize: [26, 26], iconAnchor: [13, 13]
        });
    }

    function showAerialSurveyMarker(lat, lon, popupHtml) {
        if (aerialSurveyMarker) {
            aerialSurveyMarker.setLatLng([lat, lon]);
            aerialSurveyMarker.setPopupContent(popupHtml);
        } else {
            aerialSurveyMarker = L.marker([lat, lon], {icon: aerialSurveyIcon()}).addTo(map);
            aerialSurveyMarker.bindPopup(popupHtml);
        }
        aerialSurveyMarker.openPopup();
    }

    function clearAerialSurveyMarker() {
        if (aerialSurveyMarker) { map.removeLayer(aerialSurveyMarker); aerialSurveyMarker = null; }
    }

    // --- Right-click context menu: "Go to this position" ---
    var contextMenu = document.createElement('div');
    contextMenu.style.cssText = 'position:absolute; display:none; background:#1E1B1A;' +
        'border:1px solid #3A302E; border-radius:6px; padding:4px; z-index:2000;' +
        'font-family:sans-serif; font-size:12px; box-shadow:0 2px 8px rgba(0,0,0,0.5);';
    contextMenu.innerHTML = '<div id="ctx-goto" style="padding:8px 14px; color:#F0EDE8;' +
        'cursor:pointer; border-radius:4px; white-space:nowrap;">Go to this position</div>';
    document.body.appendChild(contextMenu);
    var contextLatLng = null;
    var gotoSeq = 0, gotoLat = 0, gotoLon = 0;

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
        // Record a goto request for Python to pick up (it sends the
        // actual GUIDED command to the vehicle). Do NOT move the map view.
        if (contextLatLng) {
            gotoSeq += 1;
            gotoLat = contextLatLng.lat;
            gotoLon = contextLatLng.lng;
            // Drop the marker immediately rather than waiting for Python's
            // 300 ms poll: the operator asked for a point on the map and
            // should see it acknowledged on the click, not a third of a
            // second later.
            setGotoMarker(gotoLat, gotoLon);
        }
        contextMenu.style.display = 'none';
    });
    // Python polls this to detect a new "go to this position" request.
    function getGotoRequest() {
        return JSON.stringify({seq: gotoSeq, lat: gotoLat, lon: gotoLon});
    }

__MAP_TOOLS__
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
  <style>
    html, body, #map { height: 100%; margin: 0; background: #16130F; }
    /* The bottom-right corner runs as a ROW rather than Leaflet's
       default vertical stack: SAVE, then SAT, then zoom at the far
       right. Leaflet floats controls and clears them, so both have
       to be undone for flex to take effect. */
    .leaflet-bottom.leaflet-right { display: flex; flex-direction: row;
      align-items: flex-end; }
    .leaflet-bottom.leaflet-right .leaflet-control { float: none;
      clear: none; margin: 0 0 10px 8px; }
    /* The HOME row and the mission list lie OVER this map, so anything
       Leaflet pins to an edge ends up under the chrome unless it is
       pushed clear. The bottom matters most: SAVE, SAT and zoom are all
       in that corner, and the list covers it. --chrome-bottom is set from
       _place_panel() because the list's height is the operator's to drag. */
    .leaflet-top { margin-top: 38px; }
    .leaflet-bottom { margin-bottom: var(--chrome-bottom, 30px); }
  </style>
</head>
<body>
  <div id="map"></div>
  <script>
    var map = L.map('map', { attributionControl: false }).setView([__CENTER_LAT__, __CENTER_LON__], 13);
    var streetLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/street/{z}/{x}/{y}.png', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__
    }).addTo(map);
    var satelliteLayer = L.tileLayer('http://127.0.0.1:__PORT__/map_tiles/satellite/{z}/{x}/{y}.jpg', {
        maxZoom: 19, maxNativeZoom: __MAX_ZOOM__, minZoom: __MIN_ZOOM__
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
        options: { position: 'bottomright' },
        onAdd: function () {
            // 34x34: matched to the Actions/Modes toggle icons on the map
            // overlay, so every square icon button on screen is the same
            // size. That means no room for the old SAT/MAP text label -
            // the icon itself now swaps (a satellite dish going TO
            // satellite view, a grid going TO street view) and the target
            // is named in the tooltip instead.
            var wrap = L.DomUtil.create('div', 'leaflet-bar leaflet-control');
            wrap.style.border = '1px solid #D4B02E';
            wrap.style.borderRadius = '6px';
            wrap.style.overflow = 'hidden';
            var link = L.DomUtil.create('a', '', wrap);
            link.href = '#';
            link.style.width = '34px';
            link.style.height = '34px';
            link.style.display = 'flex';
            link.style.alignItems = 'center';
            link.style.justifyContent = 'center';
            link.style.background = 'rgba(30,27,26,0.92)';
            link.style.textDecoration = 'none';
            var SAT_ICON =
                '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" ' +
                'stroke="#D4B02E" stroke-width="2" stroke-linecap="round" ' +
                'stroke-linejoin="round">' +
                '<path d="M12 2 2 7l10 5 10-5-10-5z"/>' +
                '<path d="M2 17l10 5 10-5"/><path d="M2 12l10 5 10-5"/></svg>';
            var STREET_ICON =
                '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" ' +
                'stroke="#D4B02E" stroke-width="2" stroke-linecap="round" ' +
                'stroke-linejoin="round">' +
                '<path d="M4 19V9l8-5 8 5v10"/><path d="M4 19h16"/>' +
                '<path d="M9 19v-6h6v6"/></svg>';
            window.__syncLayerBtn = function () {
                var goingToSat = (activeLayer === 'street');
                link.innerHTML = goingToSat ? SAT_ICON : STREET_ICON;
                link.title = goingToSat ? 'Switch to satellite view'
                                        : 'Switch to street view';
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
    var lastDragSeq = 0, dragIndex = -1, dragLat = 0, dragLon = 0;
    var lastDelSeq = 0, delIndex = -1;

    map.on('click', function(e) {
        hideCtx();
        lastClickSeq += 1;
        lastClickLat = e.latlng.lat;
        lastClickLon = e.latlng.lng;
    });

    // Which row of the Plan table a marker belongs to. NOT the marker's slot
    // in waypointMarkers: rows whose command has no position (RTL, DO_*) are
    // never drawn, so from the first one onwards the two stop matching and a
    // drag or a delete would land on the wrong waypoint.
    function markerIndex(m) { return m.wpIndex; }

    function makeIcon(index) {
        return L.divIcon({
            html: '<div style="background:#A81818;color:white;border-radius:50%;width:22px;height:22px;' +
                  'display:flex;align-items:center;justify-content:center;font-size:11px;font-weight:bold;' +
                  'border:2px solid white;">' + index + '</div>',
            className:'', iconSize:[22,22], iconAnchor:[11,11]
        });
    }

    function addWaypointMarker(index, lat, lon) {
        // index is the 1-based row number shown in the Plan table, so the
        // label on the map and the row an operator reads always agree.
        // draggable so waypoints can be repositioned by hand
        var m = L.marker([lat, lon], {icon: makeIcon(index), draggable: true}).addTo(map);
        m.wpIndex = index - 1;
        m.on('drag', function() { redrawLine(); });
        m.on('dragend', function() {
            var i = markerIndex(m);
            var ll = m.getLatLng();
            lastDragSeq += 1; dragIndex = i; dragLat = ll.lat; dragLon = ll.lng;
            redrawLine();
        });
        // right-click a waypoint -> show a Delete menu
        m.on('contextmenu', function(e) {
            L.DomEvent.stop(e);
            showCtx(e, m);
        });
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

    // --- right-click "Delete waypoint" context menu ---
    var ctx = document.createElement('div');
    ctx.style.cssText = 'position:absolute; display:none; background:#1E1B1A;' +
        'border:1px solid #3A302E; border-radius:6px; padding:4px; z-index:2000;' +
        'font-family:sans-serif; font-size:12px; box-shadow:0 2px 8px rgba(0,0,0,0.5);';
    ctx.innerHTML = '<div id="ctx-del" style="padding:8px 14px; color:#F0EDE8;' +
        'cursor:pointer; border-radius:4px; white-space:nowrap;">Delete waypoint</div>';
    document.body.appendChild(ctx);
    var ctxMarker = null;
    function showCtx(e, m) {
        ctxMarker = m;
        ctx.style.left = e.containerPoint.x + 'px';
        ctx.style.top = e.containerPoint.y + 'px';
        ctx.style.display = 'block';
    }
    function hideCtx() { ctx.style.display = 'none'; }
    var delItem = document.getElementById('ctx-del');
    delItem.addEventListener('mouseenter', function(){ this.style.background = '#A81818'; });
    delItem.addEventListener('mouseleave', function(){ this.style.background = 'transparent'; });
    delItem.addEventListener('click', function() {
        if (ctxMarker) { lastDelSeq += 1; delIndex = markerIndex(ctxMarker); }
        hideCtx();
    });

    // Python polls this for click / drag / delete events in one call.
    function getPlanEvents() {
        return JSON.stringify({
            clickSeq: lastClickSeq, clickLat: lastClickLat, clickLon: lastClickLon,
            dragSeq: lastDragSeq, dragIndex: dragIndex, dragLat: dragLat, dragLon: dragLon,
            delSeq: lastDelSeq, delIndex: delIndex
        });
    }
    function getLastClick() {
        return JSON.stringify({seq: lastClickSeq, lat: lastClickLat, lon: lastClickLon});
    }
    // Move the planning map to the drone's real position (first GPS fix),
    // so waypoints are planned around the vehicle.
    function recenter(lat, lon) {
        map.setView([lat, lon], 16);
    }
    // --- Live drone marker (same as the Data map) ---
__DRONE_GLYPH_FN__
    var planDroneIcon = L.divIcon({
        html: droneGlyph(42), className: '', iconSize: [42,42], iconAnchor: [21,21]
    });
    /* Created up front at the map centre, exactly like the Data map, rather
       than lazily on the first GPS fix - otherwise the Plan screen shows no
       aircraft at all until the vehicle has a fix, and an operator opening
       Plan while disconnected sees an empty map and assumes it is broken. */
    var droneMarker = L.marker([__CENTER_LAT__, __CENTER_LON__],
                               {icon: planDroneIcon, interactive: false,
                                zIndexOffset: 1000}).addTo(map);
    var droneHeading = 0;
    function applyDroneHeading(mk) {
        if (!mk) return;
        var el = mk.getElement();
        if (!el) return;
        var rot = el.querySelector('.drone-rot');
        if (rot) rot.style.transform = 'rotate(' + droneHeading + 'deg)';
    }
    function setDroneHeading(hdg) {
        droneHeading = hdg;
        applyDroneHeading(droneMarker);
    }
    /* Home marker: a green house, deliberately unlike the gold aircraft
       and the red numbered waypoints so it cannot be misread at a glance. */
    var homeMarker = null;
    function setHomeMarker(lat, lon) {
        if (homeMarker === null) {
            var icon = L.divIcon({
                html: '<div style="width:26px;height:26px;">' +
                      '<svg viewBox="0 0 26 26" width="26" height="26">' +
                      '<path d="M13 2.5 L23.5 11.5 L20.5 11.5 L20.5 22.5 L5.5 22.5 ' +
                      'L5.5 11.5 L2.5 11.5 Z" fill="#37C871" stroke="#0E2B18" ' +
                      'stroke-width="1.7" stroke-linejoin="round"/>' +
                      '<text x="13" y="20" text-anchor="middle" font-size="9.5" ' +
                      'font-weight="bold" fill="#0E2B18">H</text>' +
                      '</svg></div>',
                className: '', iconSize: [26,26], iconAnchor: [13,22]
            });
            homeMarker = L.marker([lat, lon], {icon: icon, interactive: false,
                                               zIndexOffset: 900}).addTo(map);
        } else {
            homeMarker.setLatLng([lat, lon]);
        }
    }
    function clearHomeMarker() {
        if (homeMarker !== null) { map.removeLayer(homeMarker); homeMarker = null; }
    }
    function updateDrone(lat, lon, hdg) {
        if (typeof hdg === 'number') droneHeading = hdg;
        droneMarker.setLatLng([lat, lon]);
        applyDroneHeading(droneMarker);
    }
__MAP_TOOLS__
  </script>
</body>
</html>
"""


def _fill_map_template(template):
    html = template
    # Injected fragments first: they carry __PORT__ placeholders of their own,
    # which the substitution below has to see.
    html = html.replace("__DRONE_GLYPH_FN__", DRONE_GLYPH_JS)
    html = html.replace("__MAP_TOOLS__", MAP_TOOLS_JS)
    html = html.replace("__CENTER_LAT__", str(MAP_CENTER_LAT))
    html = html.replace("__CENTER_LON__", str(MAP_CENTER_LON))
    html = html.replace("__PORT__", str(LOCAL_TILE_PORT))
    html = html.replace("__MAX_ZOOM__", str(TILE_MAX_ZOOM))
    html = html.replace("__MIN_ZOOM__", str(TILE_MIN_ZOOM))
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
from mavlink_thread import (MavlinkThread, TAKEOFF_CMDS,
                            expand_takeoff_legs, interface_for_vehicle)
import mavlink_bridge          # importable once mavlink_thread set the path




def _blend_color(c1, c2, t):
    """Mix two QColors. t=0 -> c1, t=1 -> c2."""
    r = int(c1.red() + (c2.red() - c1.red()) * t)
    g = int(c1.green() + (c2.green() - c1.green()) * t)
    b = int(c1.blue() + (c2.blue() - c1.blue()) * t)
    return QColor(r, g, b)


class AttitudeIndicator(QWidget):
    """Compact combined HUD (Mission-Planner style): horizon + heading +
    speed/altitude tapes + armed status + flight mode + battery/GPS text.
    All values come from real MAVLink messages - nothing here is fake.

    With no background camera connected the ball is deliberately blank -
    flat sky and ground, no scenery - so nothing competes with the
    symbology. When a second ("background") camera is connected its live
    video fills the backdrop and the instrument becomes a real HUD
    painted over the view from the aircraft."""
    SKY_COLOR = QColor(40, 105, 175)     # natural sky blue
    GROUND_COLOR = QColor(87, 74, 40)    # natural earthy green-brown
    MARKER_COLOR = QColor(212, 176, 46)  # gold aircraft symbol - standard on real ADIs too
    # Armed state is the most consequential thing on this panel, so it is a
    # filled badge, not a line of text: ARMED red (the state that can hurt
    # someone), DISARMED green (safe). Both are opaque and outlined so they
    # stay readable over sky, ground and live camera video alike.
    ARMED_FILL = QColor(196, 30, 30)
    ARMED_EDGE = QColor(255, 225, 225)
    ARMED_TEXT = QColor(255, 255, 255)
    DISARMED_FILL = QColor(20, 46, 26, 225)
    DISARMED_EDGE = QColor(96, 186, 112)
    DISARMED_TEXT = QColor(216, 245, 220)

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
        # Live video backdrop (second camera). None = plain sky/ground.
        self.live_frame = None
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
        self.climb = 0.0
        self.wind_speed = 0.0
        self.wind_dir = 0.0
        self.has_attitude = False
        # "vtol" or "copter": which interface the instrument is drawn for.
        # Copter has no airspeed worth flying by and no VTOL state, so the
        # speed tape's third row shows vertical speed and the VTOL-state
        # label stays off.
        self.profile = "vtol"
        self.setMinimumSize(140, 140)

    def update_field(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)
        if "roll" in kwargs or "pitch" in kwargs:
            self.has_attitude = True
        self.update()

    def set_live_background(self, qimg):
        """Show one frame of the background camera behind the horizon.

        The frame is scaled here, once per frame, instead of inside
        paintEvent: the widget repaints on every telemetry update too, and
        rescaling a 1280x720 image on each of those would cost far more
        than this instrument is worth. KeepAspectRatioByExpanding fills
        the panel and crops the overflow, so no letterbox bars appear
        behind the ball."""
        if qimg is None or qimg.isNull():
            return
        pixmap = QPixmap.fromImage(qimg)
        if self.width() > 0 and self.height() > 0:
            pixmap = pixmap.scaled(
                self.size(),
                Qt.AspectRatioMode.KeepAspectRatioByExpanding,
                Qt.TransformationMode.FastTransformation)
        self.live_frame = pixmap
        self.update()

    def clear_live_background(self):
        """Drop the video backdrop and fall back to plain sky/ground."""
        if self.live_frame is None:
            return
        self.live_frame = None
        self.update()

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
        self.climb = 0.0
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
        # 22 -> 36. At 22 px, "AS 25.0" rendered wider than the column and
        # its leading "A" bled past the widget's own left edge - past x=0 -
        # where Qt's default paint clip cut it off outright, not just
        # crowded it. Measured with QFontMetrics against worst-case
        # strings ("AS 199.9" at 33 px, a 4-digit altitude like "1245.3"
        # at 34 px) rather than guessed: 36 px clears both with a little
        # margin instead of clearing only the specific value in the bug
        # report and clipping again at the next digit.
        tape_w = 36
        horizon_rect = QRectF(0, compass_h, w, h - compass_h - bottom_h)
        cx = horizon_rect.center().x()
        cy = horizon_rect.center().y()

        live = self.live_frame if (self.live_frame is not None and
                                   not self.live_frame.isNull()) else None

        # --- Background camera video, if one is connected ---
        # Drawn upright, NOT rotated with the ball: the camera is bolted to
        # the airframe, so the picture already banks with the aircraft.
        # Rotating it again would double the roll the operator sees.
        if live is not None:
            painter.save()
            painter.setClipRect(horizon_rect)
            scale = max(horizon_rect.width() / live.width(),
                        horizon_rect.height() / live.height())
            draw_w, draw_h = live.width() * scale, live.height() * scale
            painter.drawPixmap(
                QRectF(cx - draw_w / 2, cy - draw_h / 2, draw_w, draw_h),
                live, QRectF(live.rect()))
            painter.restore()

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

        if live is not None:
            # Video is already on screen underneath: sky and ground become
            # a thin tint over it, enough to read attitude at a glance
            # without hiding what the camera is looking at.
            sky_tint = QColor(self.SKY_COLOR)
            sky_tint.setAlpha(70)
            ground_tint = QColor(self.GROUND_COLOR)
            ground_tint.setAlpha(70)
            painter.setBrush(QBrush(sky_tint))
            painter.drawPath(sky_path)
            painter.setBrush(QBrush(ground_tint))
            painter.drawPath(ground_path)
        else:
            # No camera: a blank ball - flat sky and ground, no scenery,
            # nothing moving behind the symbology.
            painter.setBrush(QBrush(self.SKY_COLOR))
            painter.drawPath(sky_path)
            painter.setBrush(QBrush(self.GROUND_COLOR))
            painter.drawPath(ground_path)

        # Horizon line. Over live video it is a hairline only: anything
        # thicker or brighter draws the eye away from what the camera is
        # actually showing.
        if live is not None:
            painter.setPen(QPen(QColor(255, 255, 255, 110), 1))
        else:
            painter.setPen(QPen(QColor(235, 240, 245), 1.5))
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

        vtol_label = (VTOL_STATE_LABELS.get(self.vtol_state, "")
                      if self.profile == "vtol" else "")
        if vtol_label:
            # One colour for all three status labels (this one, GUIDED,
            # and the RTK/fix readout below) rather than a colour per VTOL
            # state as before - three different colour codings across one
            # small instrument was part of why nothing stood out. Gold is
            # the theme's own "pay attention" colour everywhere else in
            # the app (tab underline, open-pane icons), so it does that
            # job here too.
            painter.setPen(QPen(QColor(HIT_GOLD)))
            painter.setFont(QFont("Arial", 9, QFont.Weight.Bold))
            painter.drawText(QRectF(4, 0, w * 0.7, compass_h),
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
        # Three rows, each given its own band. They used to be laid out
        # at cy-9/h14, cy+4/h12 and cy+15/h12 - every box ran a pixel into
        # the next, so the groundspeed digits, the unit and the airspeed
        # readout all touched. Bands now abut instead of overlapping.
        painter.drawText(QRectF(0, cy - 14, tape_w, 14), Qt.AlignmentFlag.AlignCenter, f"{self.speed:.1f}")
        painter.setFont(QFont("Arial", 6))
        painter.drawText(QRectF(0, cy + 1, tape_w, 9), Qt.AlignmentFlag.AlignCenter, "m/s")
        painter.setPen(QPen(self.MARKER_COLOR))
        painter.setFont(QFont("Arial", 6, QFont.Weight.Bold))
        if self.profile == "copter":
            third = f"VS {self.climb:+.1f}"
        else:
            third = f"AS {self.airspeed:.1f}"
        painter.drawText(QRectF(0, cy + 11, tape_w, 11), Qt.AlignmentFlag.AlignCenter, third)

        # --- Altitude tape (right): real relative altitude ---
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(self.TAPE_BG))
        painter.drawRect(QRectF(w - tape_w, compass_h, tape_w, horizon_rect.height()))
        painter.setPen(QPen(self.LINE_COLOR))
        painter.setFont(QFont("Arial", 8, QFont.Weight.Bold))
        painter.drawText(QRectF(w - tape_w, cy - 9, tape_w, 14), Qt.AlignmentFlag.AlignCenter, f"{self.altitude:.1f}")
        painter.setFont(QFont("Arial", 6))
        painter.drawText(QRectF(w - tape_w, cy + 4, tape_w, 12), Qt.AlignmentFlag.AlignCenter, "m")

        # --- Armed / Disarmed badge, real from HEARTBEAT base_mode ---
        # Sits at the bottom of the ball, clear of the aircraft marker and
        # the roll pointer, and scales with the panel so it stays legible
        # whether the horizon is a 150 px thumbnail or filling the screen.
        if self.armed is not None:
            armed = bool(self.armed)
            badge_text = "ARMED" if armed else "DISARMED"
            pt = max(9, min(17, int(horizon_rect.height() * 0.085)))
            badge_font = QFont("Arial", pt, QFont.Weight.Bold)
            badge_font.setLetterSpacing(
                QFont.SpacingType.AbsoluteSpacing, 1.0)
            painter.setFont(badge_font)
            metrics = painter.fontMetrics()
            badge_w = min(metrics.horizontalAdvance(badge_text) + pt * 1.8,
                          max(40, w - 2 * tape_w - 4))
            badge_h = metrics.height() + 6
            badge = QRectF(cx - badge_w / 2,
                           horizon_rect.bottom() - badge_h - 5,
                           badge_w, badge_h)
            painter.setBrush(QBrush(self.ARMED_FILL if armed
                                    else self.DISARMED_FILL))
            painter.setPen(QPen(self.ARMED_EDGE if armed
                                else self.DISARMED_EDGE, 2))
            painter.drawRoundedRect(badge, 5, 5)
            painter.setPen(QPen(self.ARMED_TEXT if armed
                                else self.DISARMED_TEXT))
            painter.drawText(badge, Qt.AlignmentFlag.AlignCenter, badge_text)

        # --- Bottom strip: real flight mode + battery/GPS fix ---
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(self.TAPE_BG))
        painter.drawRect(QRectF(0, h - bottom_h, w, bottom_h))
        # Flight mode and GPS fix quality are two of the first things an
        # operator checks before arming, and both were 6 pt in the plain
        # tape colour - close to unreadable at the size this strip renders
        # at. Bumped a size, bold, and gold to match the VTOL label above.
        painter.setPen(QPen(QColor(HIT_GOLD)))
        painter.setFont(QFont("Arial", 8, QFont.Weight.Bold))
        painter.drawText(QRectF(4, h - bottom_h, w / 2, bottom_h),
                          Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, self.mode or "--")
        batt_text = (f"{self.battery}%"
                     if isinstance(self.battery, (int, float)) else "--")
        gps_short = self.gps_text if self.gps_text and self.gps_text != "--" else ""
        right_text = f"{batt_text} {gps_short}".strip()
        painter.drawText(QRectF(w / 2, h - bottom_h, w / 2 - 4, bottom_h),
                          Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, right_text)

        # --- Outer border: red while armed, so the state is visible from
        # the corner of the eye even when the operator is reading the map ---
        painter.setPen(QPen(self.ARMED_FILL, 3) if self.armed
                       else QPen(self.BORDER_COLOR, 1))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(QRectF(1, 1, w - 2, h - 2) if self.armed
                         else QRectF(0, 0, w - 1, h - 1))

        if not self.has_attitude:
            # Drawn last, but text alone is transparent - the pitch ladder
            # and the horizon line showed straight through the letters and
            # made the message unreadable. Lay an opaque plate down first.
            painter.setFont(QFont("Arial", 8))
            msg = "No attitude data"
            tw = painter.fontMetrics().horizontalAdvance(msg)
            plate = QRectF((w - tw) / 2 - 10, h / 2 - 11, tw + 20, 22)
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QBrush(QColor(18, 16, 15, 225)))
            painter.drawRoundedRect(plate, 4, 4)
            painter.setPen(QPen(QColor(154, 147, 140)))
            painter.drawText(plate, Qt.AlignmentFlag.AlignCenter, msg)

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


def _force_rtsp_tcp(source):
    """Make FFmpeg carry RTSP over TCP instead of UDP.

    A lost UDP packet in H.265 costs not just its own frame but every
    later frame that references it, which FFmpeg reports as "Could not
    find ref with POC" and shows as smearing or a brief freeze. TCP
    retransmits instead, trading a little latency for an intact picture.

    This is an environment variable read by FFmpeg when the capture is
    opened, not a property of the object, so it MUST be set before
    cv2.VideoCapture() rather than after.
    """
    if "rtsp" not in str(source).lower():
        return
    os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
        "rtsp_transport;tcp|max_delay;500000|buffer_size;2097152")


# ---- analog camera through a CVBS-to-IP video encoder ---------------------
# An analog camera (e.g. a TVF 1500) has only a CVBS output. A small video
# encoder digitises it and serves it as RTSP, usually H.264. The stream
# then plays like any IP camera, with two leftovers from analog video:
#   - the picture is interlaced. Unless the encoder deinterlaces, every
#     moving edge shows "combing" (alternate lines from two moments);
#   - its pixels are not square. PAL is 720x576 (NTSC 720x480) for a 4:3
#     picture, so shown pixel-for-pixel everything is stretched sideways.
CVBS_ENCODER_RTSP_PORT = 554
CVBS_ASPECTS = (("4:3 (analog camera)", 4 / 3),
                ("16:9 (wide analog camera)", 16 / 9),
                ("As sent by encoder", None))


def cvbs_encoder_url(host, port=CVBS_ENCODER_RTSP_PORT, path="",
                     user="", password=""):
    """RTSP URL of a CVBS encoder, or None without a host. A full URL
    typed into the host field is used as it is, since encoders disagree
    about paths and the operator may have the exact URL from the manual."""
    from urllib.parse import quote
    host = (host or "").strip()
    if not host:
        return None
    if "://" in host:
        return host
    auth = ""
    if user:
        auth = f"{quote(user, safe='')}:{quote(password or '', safe='')}@"
    path = (path or "").strip()
    if path and not path.startswith("/"):
        path = "/" + path
    return f"rtsp://{auth}{host}:{int(port)}{path}"


class AnalogFrameFixer:
    """Undo what analog video does to a frame: combing and stretched pixels.

    Deinterlacing is a vertical [1 2 1]/4 blend (FFmpeg's "linear blend"):
    the two fields are averaged, which removes combing for one filter pass
    per frame. It costs a little vertical sharpness, which is why it can be
    switched off for an encoder that already deinterlaces.

    The aspect fix resizes the width so the frame shows the camera's real
    shape: 720x576 becomes 768x576, 720x480 becomes 640x480, and an
    encoder that stretched 4:3 video to 1920x1080 becomes 1440x1080. It is
    applied before snapshots and recording, so they look the same."""

    def __init__(self, deinterlace=True, aspect=4 / 3):
        import numpy as np
        self.deinterlace = bool(deinterlace)
        self.aspect = aspect
        self.kernel = np.array([[0.25], [0.5], [0.25]], dtype=np.float32)

    def __call__(self, frame):
        import cv2
        if self.deinterlace:
            frame = cv2.filter2D(frame, -1, self.kernel)
        if self.aspect:
            h, w = frame.shape[:2]
            target_w = int(round(h * self.aspect / 2)) * 2
            if abs(target_w - w) > 2:
                frame = cv2.resize(frame, (target_w, h),
                                   interpolation=cv2.INTER_LINEAR)
        return frame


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
                _force_rtsp_tcp(spec["value"])
                reader = cv2.VideoCapture(spec["value"])
                if not reader.isOpened():
                    return False
                try:
                    reader.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                except Exception:
                    pass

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
            _force_rtsp_tcp(self.source)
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

        # Keep only the newest frame: without this, network streams drift
        # seconds behind the aircraft. Applies to the network branch too,
        # which is the one this was written for - it previously ran only
        # for USB cameras because of where it sat.
        if kind != "gst":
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
        # A single failed read is not a dead camera. Panning the gimbal
        # changes the whole scene at once, which spikes the H.265 bitrate
        # and costs a few frames; breaking on the first False turned that
        # brief glitch into a permanent disconnect that only Connect could
        # undo. Tolerate a run of failures and only give up once the feed
        # has really stopped.
        MAX_READ_FAILURES = 30          # ~1 s of genuine silence
        read_failures = 0
        analog = self.spec.get("analog")
        fix_frame = AnalogFrameFixer(**analog) if analog else None
        while self.running:
            ret, frame = cap.read()
            if not ret or frame is None:
                read_failures += 1
                if read_failures >= MAX_READ_FAILURES:
                    self.status.emit("Camera feed lost")
                    break
                time.sleep(0.02)
                continue
            read_failures = 0
            if fix_frame is not None:
                frame = fix_frame(frame)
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


def _refit_overlay(box):
    """Grow a map overlay to fit the value that was just written into it.

    Both overlay boxes size themselves to their contents, and the only
    thing that ever ran that layout was MapOverlayContainer._apply(), on a
    resize. They are therefore sized while every value is still the "--"
    placeholder, and nothing re-sizes them when real telemetry arrives -
    so for the whole flight the readout stays clipped to placeholder
    width. Measured: the box is laid out at 300 px, the live values need
    439 px, and Latitude gets 55 px of the 76 px it needs. The operator
    reads "3.679483" for a latitude of 33.679483 - a leading digit gone,
    silently - and altitude keeps about a third of its text.

    Only ever grow. Shrinking back when a value gets shorter would make
    the readout twitch and re-centre under the operator's eye in flight.
    """
    # Ask the LABELS, not the box: setText invalidates a label's own size
    # hint immediately, while the box's hint is still the cached one from
    # the last layout pass and would report that everything still fits.
    if not any(lab.sizeHint().width() > lab.width()
               for lab in box.value_labels.values()):
        return
    if getattr(box, "_refit_pending", False):
        return
    # Do the resize on the next turn of the event loop, not here. Qt has
    # only *queued* a layout request at this point; the box's own size
    # hint - and, in the grid box, its cells' - are still the pre-setText
    # values, so adjusting now just re-applies the width we are trying to
    # grow past. One turn later the layout pass has run and the hint is
    # real.
    box._refit_pending = True
    QTimer.singleShot(0, lambda: _apply_overlay_refit(box))


def _apply_overlay_refit(box):
    box._refit_pending = False
    box.adjustSize()
    replace = getattr(box, "on_resized", None)
    if replace is not None:
        replace()


def _vector_icon(kind, color=None, size=18):
    """Draw the small glyphs used on the map-overlay buttons.

    Painted rather than loaded, because shipping PNGs means an assets
    folder that can go missing on another machine, and drawn rather than
    typed as unicode, because glyph coverage for arrows and house shapes
    varies between the fonts installed on Windows and Linux - a missing
    glyph renders as a replacement box on the one control that launches
    or lands the aircraft.

    Every icon is drawn on a baseline where relevant, so takeoff and land
    read as movement relative to the ground rather than as bare arrows.
    """
    color = color or TEXT
    pm = QPixmap(size, size)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    pen = QPen(QColor(color))
    pen.setWidthF(1.6)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    p.setPen(pen)
    s = size

    if kind in ("takeoff", "land"):
        up = kind == "takeoff"
        # ground line
        p.drawLine(int(s * 0.15), int(s * 0.84),
                   int(s * 0.85), int(s * 0.84))
        # shaft
        y0, y1 = (s * 0.70, s * 0.18) if up else (s * 0.18, s * 0.70)
        p.drawLine(int(s * 0.5), int(y0), int(s * 0.5), int(y1))
        # head, pointing the way the aircraft is going
        head = QPolygonF([
            QPointF(s * 0.5, y1 + (-s * 0.02 if up else s * 0.02)),
            QPointF(s * 0.5 - s * 0.17, y1 + (s * 0.20 if up else -s * 0.20)),
            QPointF(s * 0.5 + s * 0.17, y1 + (s * 0.20 if up else -s * 0.20)),
        ])
        p.setBrush(QBrush(QColor(color)))
        p.drawPolygon(head)

    elif kind == "home":
        # roof + walls: return-to-launch reads as a place, not a heading
        p.setBrush(Qt.BrushStyle.NoBrush)
        roof = QPolygonF([
            QPointF(s * 0.12, s * 0.50), QPointF(s * 0.5, s * 0.16),
            QPointF(s * 0.88, s * 0.50)])
        p.drawPolyline(roof)
        p.drawRect(QRectF(s * 0.26, s * 0.50, s * 0.48, s * 0.34))

    elif kind == "modes":
        # A labelled plate with a finger tapping it: "pick a mode".
        # Modelled on the flat-icon convention rather than on sliders,
        # which read as continuous settings rather than a choice from a
        # list. The word itself cannot survive at this size, so the plate
        # carries three short bars standing in for the label - the
        # silhouette is what has to be recognisable, not the text.
        pen.setWidthF(max(1.1, s * 0.075))
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)

        # the plate
        plate = QRectF(s * 0.06, s * 0.03, s * 0.88, s * 0.30)
        p.drawRoundedRect(plate, s * 0.09, s * 0.09)
        bar = QPen(QColor(color))
        bar.setWidthF(max(1.0, s * 0.065))
        bar.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(bar)
        by = plate.center().y()
        for x0, x1 in ((0.20, 0.31), (0.38, 0.55), (0.62, 0.79)):
            p.drawLine(QPointF(s * x0, by), QPointF(s * x1, by))

        # two contact arcs, as in the reference
        arc = QPen(QColor(color))
        arc.setWidthF(max(1.0, s * 0.07))
        arc.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(arc)
        for r in (0.24, 0.13):
            p.drawArc(QRectF(s * (0.5 - r), s * (0.62 - r),
                             s * r * 2, s * r * 2),
                      25 * 16, 130 * 16)

        # the tapping finger: a capsule for the digit on a rounded palm
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(QColor(color)))
        p.drawRoundedRect(QRectF(s * 0.43, s * 0.58, s * 0.14, s * 0.24),
                          s * 0.07, s * 0.07)
        p.drawRoundedRect(QRectF(s * 0.33, s * 0.74, s * 0.34, s * 0.24),
                          s * 0.11, s * 0.11)

    elif kind == "actions":
        # lightning bolt: things that happen NOW, as against the modes
        # sliders which are states you sit in
        p.setBrush(QBrush(QColor(color)))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawPolygon(QPolygonF([
            QPointF(s * 0.58, s * 0.10), QPointF(s * 0.26, s * 0.55),
            QPointF(s * 0.46, s * 0.55), QPointF(s * 0.40, s * 0.90),
            QPointF(s * 0.74, s * 0.44), QPointF(s * 0.53, s * 0.44)]))

    elif kind == "brake":
        # an octagon with a bar through it: stop and hold, here, now
        p.setBrush(Qt.BrushStyle.NoBrush)
        pts = []
        for i in range(8):
            a = math.radians(22.5 + 45 * i)
            pts.append(QPointF(s * 0.5 + s * 0.38 * math.cos(a),
                               s * 0.5 + s * 0.38 * math.sin(a)))
        p.drawPolygon(QPolygonF(pts))
        p.drawLine(QPointF(s * 0.32, s * 0.5), QPointF(s * 0.68, s * 0.5))

    elif kind == "close":
        p.drawLine(int(s * 0.26), int(s * 0.26),
                   int(s * 0.74), int(s * 0.74))
        p.drawLine(int(s * 0.74), int(s * 0.26),
                   int(s * 0.26), int(s * 0.74))

    p.end()
    return QIcon(pm)


def _fmt_distance(metres):
    """Distances for the flight box, switching to km past 1000 m.

    The point is width, not elegance: GridOverlayBox re-lays itself out
    whenever a value outgrows the cell it was drawn in, so a raw metre
    count climbing 940 -> 12480 would visibly resize and re-centre the
    whole strip mid-flight. Three or four characters at every range keeps
    it still.
    """
    if metres is None or not isinstance(metres, (int, float)):
        return "--"
    # Compare the ROUNDED value: 999.6 would otherwise print as the
    # four-digit "1000 m" instead of crossing over to "1.00 km".
    if round(metres) >= 1000:
        return f"{metres / 1000:.2f} km"
    return f"{metres:.0f} m"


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
            _refit_overlay(self)


class OverlayBox(QFrame):
    """Small telemetry box. Rows stack vertically by default; pass
    horizontal=True to lay the fields out on one line, which keeps a
    two-field box short enough to sit beside another along the bottom
    edge instead of stealing height from the map."""

    def __init__(self, labels, horizontal=False):
        super().__init__()
        self.setStyleSheet(
            f"background-color: rgba(30,27,26,235); border: 1px solid {PANEL_EDGE}; border-radius: 6px;"
        )
        self.horizontal = horizontal
        layout = QHBoxLayout(self) if horizontal else QVBoxLayout(self)
        layout.setContentsMargins(10, 6 if horizontal else 8, 10,
                                  6 if horizontal else 8)
        layout.setSpacing(12 if horizontal else 3)
        self.value_labels = {}
        for name in labels:
            title = QLabel(name + ":")
            title.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px; border: none;")
            value = QLabel("--")
            value.setStyleSheet(f"color: {HIT_GOLD}; font-size: 12px; font-weight: bold; border: none;")
            if horizontal:
                # No stretch between the pairs: a stretch would let the box
                # grow with the window instead of hugging its contents.
                layout.addWidget(title)
                layout.addWidget(value)
            else:
                row = QHBoxLayout()
                row.setSpacing(14)
                row.addWidget(title)
                row.addStretch()
                row.addWidget(value)
                layout.addLayout(row)
            self.value_labels[name] = value

    def set_value(self, name, value):
        if name in self.value_labels:
            self.value_labels[name].setText(str(value))
            _refit_overlay(self)


class StatusFields(QWidget):
    """Compact telemetry fields for the status bar.

    Same set_value(name, value) / value_labels API as OverlayBox, so the
    call sites in update_telemetry and _reset_connection_ui are unchanged
    - only where the widget LIVES has moved.

    GPS quality belongs here rather than floating on the map: the boxes
    overlapped whenever the window was short, and these two numbers are
    read before takeoff, not during it. Sitting beside the link state also
    puts every "can I fly?" fact on one line.
    """

    def __init__(self, labels, thresholds=None):
        super().__init__()
        # name -> (compare, limit); compare(value, limit) True means BAD.
        self.thresholds = thresholds or {}
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 6, 0)
        row.setSpacing(4)
        self.value_labels = {}
        for name in labels:
            title = QLabel(name + ":")
            title.setStyleSheet(
                f"color: {TEXT_MUTED}; font-size: 10px; border: none;")
            value = QLabel("--")
            value.setStyleSheet(
                f"color: {TEXT_MUTED}; font-size: 11px; font-weight: bold;"
                f" border: none;")
            value.setMinimumWidth(26)
            row.addWidget(title)
            row.addWidget(value)
            self.value_labels[name] = value

    def set_value(self, name, value):
        label = self.value_labels.get(name)
        if label is None:
            return
        label.setText(str(value))
        # Colour against the same limits the pre-arm check uses, so the
        # status bar and the Arm dialog can never disagree about whether
        # the GPS is good enough. A non-numeric placeholder stays grey.
        colour = TEXT_MUTED
        rule = self.thresholds.get(name)
        if rule is not None and isinstance(value, (int, float)):
            compare, limit = rule
            colour = "#FF6B6B" if compare(value, limit) else "#37C871"
        label.setStyleSheet(
            f"color: {colour}; font-size: 11px; font-weight: bold;"
            f" border: none;")


class CameraSourceForm(QWidget):
    """The 'which video source?' picker: a type combo plus the fields that
    type needs. Both cameras use one of these - the main video panel and
    the background camera behind the artificial horizon - so a source
    configured for one behaves exactly like a source configured for the
    other, and there is only one place to fix if a source type changes.

    It only describes a source (`spec()` / `candidates()`); opening it is
    CameraThread's job."""

    def __init__(self, combo_style, edit_style, usb_default="0",
                 auto_hint=None, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)

        lay.addWidget(QLabel("Source type"))
        self.type_combo = QComboBox()
        # Every option stays available; "Auto-detect" is the default and
        # picks whichever of the others is actually delivering frames.
        self.type_combo.addItems([
            "Auto-detect (default)",
            "USB Camera",
            "Network (RTSP/HTTP)",
            "GStreamer pipeline (UDP)",
            "Analog camera via CVBS encoder (RTSP)",
        ])
        self.type_combo.setStyleSheet(combo_style())
        self.type_combo.currentIndexChanged.connect(self._on_type_changed)
        lay.addWidget(self.type_combo)

        self.stack = QStackedWidget()

        # page 0 - auto
        auto_page = QWidget()
        auto_lay = QVBoxLayout(auto_page)
        auto_lay.setContentsMargins(0, 0, 0, 0)
        self.auto_hint = QLabel(auto_hint or (
            "Tries the aircraft's GStreamer feed first, then any network "
            "URL below, then local USB cameras. The first source sending "
            "frames wins."))
        self.auto_hint.setWordWrap(True)
        self.auto_hint.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        auto_lay.addWidget(self.auto_hint)
        self.stack.addWidget(auto_page)

        # page 1 - USB index
        usb_page = QWidget()
        usb_lay = QVBoxLayout(usb_page)
        usb_lay.setContentsMargins(0, 0, 0, 0)
        usb_lay.addWidget(QLabel("Device index (0, 1, 2 ...)"))
        self.index_edit = QLineEdit(usb_default)
        self.index_edit.setStyleSheet(edit_style())
        usb_lay.addWidget(self.index_edit)
        self.stack.addWidget(usb_page)

        # page 2 - network URL
        net_page = QWidget()
        net_lay = QVBoxLayout(net_page)
        net_lay.setContentsMargins(0, 0, 0, 0)
        net_lay.addWidget(QLabel("Stream URL"))
        self.url_edit = QLineEdit()
        self.url_edit.setPlaceholderText("rtsp://192.168.1.10:554/...")
        self.url_edit.setStyleSheet(edit_style())
        net_lay.addWidget(self.url_edit)
        self.stack.addWidget(net_page)

        # page 3 - GStreamer
        gst_page = QWidget()
        gst_lay = QVBoxLayout(gst_page)
        gst_lay.setContentsMargins(0, 0, 0, 0)
        gst_lay.setSpacing(4)
        port_row = QHBoxLayout()
        port_row.addWidget(QLabel("UDP port"))
        self.port_edit = QLineEdit("5600")
        self.port_edit.setFixedWidth(64)
        self.port_edit.setStyleSheet(edit_style())
        port_row.addWidget(self.port_edit)
        port_row.addWidget(QLabel("Codec"))
        self.codec_combo = QComboBox()
        self.codec_combo.addItems(["H264", "H265"])
        self.codec_combo.setStyleSheet(combo_style())
        port_row.addWidget(self.codec_combo)
        gst_lay.addLayout(port_row)

        size_row = QHBoxLayout()
        size_row.addWidget(QLabel("Frame size"))
        self.width_edit = QLineEdit("1280")
        self.width_edit.setFixedWidth(56)
        self.width_edit.setStyleSheet(edit_style())
        self.height_edit = QLineEdit("720")
        self.height_edit.setFixedWidth(56)
        self.height_edit.setStyleSheet(edit_style())
        size_row.addWidget(self.width_edit)
        size_row.addWidget(QLabel("x"))
        size_row.addWidget(self.height_edit)
        size_row.addStretch()
        gst_lay.addLayout(size_row)

        gst_lay.addWidget(QLabel("Pipeline (blank = build from port/codec)"))
        self.pipeline_edit = QLineEdit()
        self.pipeline_edit.setPlaceholderText(
            "udpsrc port=5600 caps=... ! rtph264depay ! ... ! appsink")
        self.pipeline_edit.setStyleSheet(edit_style())
        gst_lay.addWidget(self.pipeline_edit)

        self.gst_status_label = QLabel("")
        self.gst_status_label.setWordWrap(True)
        self.gst_status_label.setStyleSheet(
            f"color: {TEXT_MUTED}; font-size: 10px;")
        gst_lay.addWidget(self.gst_status_label)
        self.stack.addWidget(gst_page)

        # page 4 - analog camera (e.g. TVF 1500) through a CVBS encoder
        cvbs_page = QWidget()
        cvbs_lay = QVBoxLayout(cvbs_page)
        cvbs_lay.setContentsMargins(0, 0, 0, 0)
        cvbs_lay.setSpacing(4)
        cvbs_hint = QLabel(
            "Analog camera (e.g. TVF 1500) whose CVBS output goes into a "
            "video encoder. The encoder's IP, RTSP path and login are on "
            "its label or web page.")
        cvbs_hint.setWordWrap(True)
        cvbs_hint.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        cvbs_lay.addWidget(cvbs_hint)

        host_row = QHBoxLayout()
        host_row.addWidget(QLabel("Encoder IP"))
        self.cvbs_host_edit = QLineEdit()
        self.cvbs_host_edit.setPlaceholderText("192.168.1.168")
        self.cvbs_host_edit.setStyleSheet(edit_style())
        host_row.addWidget(self.cvbs_host_edit, 1)
        host_row.addWidget(QLabel("Port"))
        self.cvbs_port_edit = QLineEdit(str(CVBS_ENCODER_RTSP_PORT))
        self.cvbs_port_edit.setFixedWidth(48)
        self.cvbs_port_edit.setStyleSheet(edit_style())
        host_row.addWidget(self.cvbs_port_edit)
        cvbs_lay.addLayout(host_row)

        path_row = QHBoxLayout()
        path_row.addWidget(QLabel("Path"))
        self.cvbs_path_edit = QLineEdit()
        self.cvbs_path_edit.setPlaceholderText("/stream1 (see encoder)")
        self.cvbs_path_edit.setStyleSheet(edit_style())
        path_row.addWidget(self.cvbs_path_edit, 1)
        cvbs_lay.addLayout(path_row)

        login_row = QHBoxLayout()
        login_row.addWidget(QLabel("User"))
        self.cvbs_user_edit = QLineEdit()
        self.cvbs_user_edit.setPlaceholderText("none")
        self.cvbs_user_edit.setStyleSheet(edit_style())
        login_row.addWidget(self.cvbs_user_edit, 1)
        login_row.addWidget(QLabel("Password"))
        self.cvbs_pass_edit = QLineEdit()
        self.cvbs_pass_edit.setEchoMode(QLineEdit.EchoMode.Password)
        self.cvbs_pass_edit.setStyleSheet(edit_style())
        login_row.addWidget(self.cvbs_pass_edit, 1)
        cvbs_lay.addLayout(login_row)

        shape_row = QHBoxLayout()
        shape_row.addWidget(QLabel("Picture"))
        self.cvbs_aspect_combo = QComboBox()
        self.cvbs_aspect_combo.addItems([name for name, _ in CVBS_ASPECTS])
        self.cvbs_aspect_combo.setStyleSheet(combo_style())
        shape_row.addWidget(self.cvbs_aspect_combo, 1)
        cvbs_lay.addLayout(shape_row)

        self.cvbs_deinterlace_check = QCheckBox(
            "Deinterlace (removes combing on motion)")
        self.cvbs_deinterlace_check.setChecked(True)
        self.cvbs_deinterlace_check.setStyleSheet(
            f"color: {TEXT}; font-size: 11px;")
        cvbs_lay.addWidget(self.cvbs_deinterlace_check)

        self.cvbs_url_label = QLabel("")
        self.cvbs_url_label.setWordWrap(True)
        self.cvbs_url_label.setStyleSheet(
            f"color: {TEXT_MUTED}; font-size: 10px;")
        cvbs_lay.addWidget(self.cvbs_url_label)
        for edit in (self.cvbs_host_edit, self.cvbs_port_edit,
                     self.cvbs_path_edit, self.cvbs_user_edit,
                     self.cvbs_pass_edit):
            edit.textChanged.connect(self._refresh_cvbs_url)
        self._refresh_cvbs_url()
        self.stack.addWidget(cvbs_page)

        lay.addWidget(self.stack)
        self.refresh_gst_capability()

    def _on_type_changed(self, index):
        self.stack.setCurrentIndex(index)
        if index == 3:
            self.refresh_gst_capability()

    def refresh_gst_capability(self):
        """Tell the operator which GStreamer route is actually available -
        this is the difference between a working feed and a black panel."""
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

    def _gst_frame_size(self):
        w, h = self.width_edit.text().strip(), self.height_edit.text().strip()
        return (int(w) if w.isdigit() else 1280,
                int(h) if h.isdigit() else 720)

    def _gst_port(self):
        port = self.port_edit.text().strip() or "5600"
        return int(port) if port.isdigit() else 5600

    def _cvbs_url(self, mask_password=False):
        port = self.cvbs_port_edit.text().strip()
        password = self.cvbs_pass_edit.text()
        masked = mask_password and bool(password)
        url = cvbs_encoder_url(
            self.cvbs_host_edit.text(),
            int(port) if port.isdigit() else CVBS_ENCODER_RTSP_PORT,
            self.cvbs_path_edit.text(), self.cvbs_user_edit.text().strip(),
            "PASSWORD" if masked else password)
        # swapped in after quoting, which would turn "*" into "%2A"
        if url and masked:
            url = url.replace(":PASSWORD@", ":****@", 1)
        return url

    def _refresh_cvbs_url(self):
        """Show the URL that will be opened, so a wrong path is visible
        before Connect rather than as a black panel after it."""
        url = self._cvbs_url(mask_password=True)
        self.cvbs_url_label.setText(f"Opens: {url}" if url else
                                    "Enter the encoder's IP address.")

    def cvbs_spec(self):
        """The CVBS encoder as a source spec, or None without an IP."""
        url = self._cvbs_url()
        if not url:
            return None
        aspect = CVBS_ASPECTS[self.cvbs_aspect_combo.currentIndex()][1]
        return {"kind": "network", "label": "CVBS encoder", "value": url,
                "analog": {
                    "deinterlace": self.cvbs_deinterlace_check.isChecked(),
                    "aspect": aspect}}

    def spec(self):
        """The source the operator has configured, as a spec dict.
        None means 'auto-detect' (or an incomplete network entry)."""
        idx = self.type_combo.currentIndex()
        if idx == 1:
            text = self.index_edit.text().strip()
            return {"kind": "usb", "label": "USB camera",
                    "value": int(text) if text.isdigit() else 0}
        if idx == 2:
            url = self.url_edit.text().strip()
            if not url:
                return None
            return {"kind": "network", "label": "network stream",
                    "value": url}
        if idx == 3:
            pipeline = self.pipeline_edit.text().strip()
            port = self._gst_port()
            if not pipeline:
                pipeline = default_gst_pipeline(
                    port, self.codec_combo.currentText().lower())
            width, height = self._gst_frame_size()
            return {"kind": "gst", "label": f"GStreamer UDP {port}",
                    "value": pipeline, "width": width, "height": height}
        if idx == 4:
            return self.cvbs_spec()
        return None            # index 0 = auto-detect

    def candidates(self, exclude=None, usb_indexes=(0, 1, 2)):
        """Every plausible source, best first, for auto-detect.

        `exclude` is a spec another camera already holds open. Two
        captures of one device do not share: the second gets nothing (or
        steals the picture from the first), so a source already in use is
        never offered as a candidate."""
        candidates = []
        port_num = self._gst_port()
        width, height = self._gst_frame_size()
        # 1. the aircraft's own downlink, both common codecs
        if cv2_has_gstreamer() or gst_launch_path():
            custom = self.pipeline_edit.text().strip()
            if custom:
                candidates.append({"kind": "gst", "value": custom,
                                   "label": "configured GStreamer pipeline",
                                   "width": width, "height": height})
            for codec in ("h264", "h265"):
                candidates.append({
                    "kind": "gst",
                    "value": default_gst_pipeline(port_num, codec),
                    "label": f"GStreamer {codec.upper()} on UDP {port_num}",
                    "width": width, "height": height})
        # 2. a configured network URL
        url = self.url_edit.text().strip()
        if url:
            candidates.append({"kind": "network", "value": url,
                               "label": "network stream"})
        # 2a. an analog camera's CVBS encoder, once its IP has been entered
        cvbs = self.cvbs_spec()
        if cvbs:
            candidates.append(cvbs)
        # 2b. the MT11 pod, offered first but only when it actually
        # answers, so a live aircraft downlink is never displaced by a pod
        # that is not plugged in - and vice versa. exclude= below still
        # stops both cameras opening the same pod stream.
        if pod_stream_reachable():
            candidates.insert(0, {"kind": "network", "value": POD_RTSP_URL,
                                  "label": "UniPod MT11"})
        # 3. local cameras
        for index in usb_indexes:
            candidates.append({"kind": "usb", "value": index,
                               "label": f"USB camera {index}"})
        if exclude:
            taken = (exclude.get("kind"), exclude.get("value"))
            candidates = [c for c in candidates
                          if (c.get("kind"), c.get("value")) != taken]
        return candidates

    def reflect(self, spec):
        """Show a source that auto-detect picked, so the operator can see
        what won and tweak it."""
        kind = spec.get("kind")
        if kind == "usb":
            self.type_combo.setCurrentIndex(1)
            self.index_edit.setText(str(spec["value"]))
        elif kind == "network" and spec.get("analog"):
            self.type_combo.setCurrentIndex(4)
        elif kind == "network":
            self.type_combo.setCurrentIndex(2)
        elif kind == "gst":
            self.type_combo.setCurrentIndex(3)
            self.pipeline_edit.setText(spec["value"])


class GimbalPad(QWidget):
    """Gimbal control: a draggable hub inside a ring of preset arrows.

    Hub, which is where most of the work happens:
      - click and release without dragging  -> recentre the gimbal
      - press and drag                      -> slew in the dragged
        direction, faster the further out the hub is pulled, like a
        spring-return joystick. Releasing stops the motion and the hub
        springs back to the middle.

    Arrows, one-shot presets to the mechanical extremes:
      up / down    -> pitch to its top / bottom limit
      left / right -> yaw hard over to that side

    Presets use absolute pointing rather than a timed slew, so they land
    on a known angle instead of wherever the gimbal happened to reach.
    """

    slew = pyqtSignal(int, int)        # yaw speed, pitch speed (-100..100)
    stop = pyqtSignal()
    centre = pyqtSignal()
    preset = pyqtSignal(str)           # "up" / "down" / "left" / "right"

    SIZE = 104
    DEAD_PX = 4                        # drag under this counts as a click
    MIN_SPEED = 8                      # below this the gimbal barely creeps

    def __init__(self, speed=40, parent=None):
        super().__init__(parent)
        self.speed = speed             # speed at full deflection
        self.setFixedSize(self.SIZE, self.SIZE)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self._pressed = None           # "hub" or an arrow name
        self._hover = None
        self._knob = QPointF(0.0, 0.0)  # hub offset from centre, pixels
        self._dragged = False
        self.setMouseTracking(True)
        self.setToolTip(
            "Drag the centre to slew the gimbal; let go to stop.\n"
            "Click the centre to recentre.\n"
            "Arrows send the gimbal to its limit on that axis.")

    # ---- geometry ------------------------------------------------------

    def _radii(self):
        cx, cy = self.width() / 2.0, self.height() / 2.0
        outer = min(cx, cy) - 1
        return cx, cy, outer, outer * 0.34

    def _zone(self, pos):
        cx, cy, outer, hub = self._radii()
        dx, dy = pos.x() - cx, pos.y() - cy
        r = (dx * dx + dy * dy) ** 0.5
        if r > outer:
            return None
        if r <= hub:
            return "hub"
        if abs(dx) > abs(dy):
            return "right" if dx > 0 else "left"
        return "down" if dy > 0 else "up"

    # ---- input ---------------------------------------------------------

    def mousePressEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        zone = self._zone(event.position())
        if zone is None:
            return
        self._pressed = zone
        self._dragged = False
        self.update()

    def mouseMoveEvent(self, event):
        pos = event.position()
        if self._pressed != "hub":
            zone = self._zone(pos)
            if zone != self._hover:
                self._hover = zone
                self.update()
            return

        cx, cy, outer, hub = self._radii()
        dx, dy = pos.x() - cx, pos.y() - cy
        dist = (dx * dx + dy * dy) ** 0.5
        if dist < self.DEAD_PX:
            # back inside the dead zone: hold still rather than creep
            if self._dragged:
                self._knob = QPointF(0.0, 0.0)
                self.stop.emit()
                self.update()
            return

        self._dragged = True
        # Travel is measured out to the arrow ring, so "fully deflected"
        # means the hub has been pulled as far as the control allows.
        travel = max(1.0, outer - hub)
        mag = min(1.0, (dist - self.DEAD_PX) / travel)
        if dist > travel:                        # clamp the knob to the ring
            dx, dy = dx * travel / dist, dy * travel / dist
        self._knob = QPointF(dx, dy)

        # Scale both axes by the same factor so a diagonal pull is not
        # faster than a straight one.
        norm = max(abs(dx), abs(dy), 1.0)
        span = self.speed * mag
        yaw = int(round(span * dx / norm))
        pitch = int(round(-span * dy / norm))    # screen y grows downward
        if yaw and abs(yaw) < self.MIN_SPEED:
            yaw = self.MIN_SPEED if yaw > 0 else -self.MIN_SPEED
        if pitch and abs(pitch) < self.MIN_SPEED:
            pitch = self.MIN_SPEED if pitch > 0 else -self.MIN_SPEED
        self.slew.emit(yaw, pitch)
        self.update()

    def mouseReleaseEvent(self, event):
        pressed, dragged = self._pressed, self._dragged
        self._pressed = None
        self._knob = QPointF(0.0, 0.0)
        self._dragged = False
        self.update()
        if pressed is None:
            return
        if pressed == "hub":
            if dragged:
                self.stop.emit()        # spring back to neutral
            else:
                self.centre.emit()      # a click, not a drag
        elif self._zone(event.position()) == pressed:
            self.preset.emit(pressed)   # released off the arrow cancels it

    def leaveEvent(self, event):
        if self._pressed == "hub" and self._dragged:
            self.stop.emit()
        self._pressed = None
        self._hover = None
        self._knob = QPointF(0.0, 0.0)
        self._dragged = False
        self.update()

    # ---- drawing -------------------------------------------------------

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        cx, cy, outer, hub = self._radii()

        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(QColor(18, 16, 15, 205)))
        p.drawEllipse(QPointF(cx, cy), outer, outer)
        p.setPen(QPen(QColor(HIT_GOLD), 1))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(QPointF(cx, cy), outer, outer)

        mid = (hub + outer) / 2.0
        arm = outer * 0.15
        for zone, (ux, uy) in (("up", (0, -1)), ("down", (0, 1)),
                               ("left", (-1, 0)), ("right", (1, 0))):
            ax, ay = cx + ux * mid, cy + uy * mid
            if self._pressed == zone:
                colour = QColor(HIT_RED_HOVER)
            elif self._hover == zone and self._pressed is None:
                colour = QColor(255, 255, 255)
            else:
                colour = QColor(HIT_GOLD)
            tip = QPointF(ax + ux * arm, ay + uy * arm)
            px, py = -uy, ux
            b1 = QPointF(ax - ux * arm * 0.4 + px * arm * 0.8,
                         ay - uy * arm * 0.4 + py * arm * 0.8)
            b2 = QPointF(ax - ux * arm * 0.4 - px * arm * 0.8,
                         ay - uy * arm * 0.4 - py * arm * 0.8)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(colour))
            p.drawPolygon(QPolygonF([tip, b1, b2]))

        kx, ky = cx + self._knob.x(), cy + self._knob.y()
        if self._dragged:
            p.setPen(QPen(QColor(HIT_GOLD), 1, Qt.PenStyle.DotLine))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawLine(QPointF(cx, cy), QPointF(kx, ky))

        if self._pressed == "hub":
            fill = QColor(HIT_RED_HOVER)
        elif self._hover == "hub":
            fill = QColor(70, 62, 58)
        else:
            fill = QColor(46, 40, 38)
        p.setPen(QPen(QColor(HIT_GOLD), 1))
        p.setBrush(QBrush(fill))
        p.drawEllipse(QPointF(kx, ky), hub, hub)
        p.setPen(QPen(QColor(HIT_GOLD), 1))
        k = hub * 0.5
        p.drawLine(QPointF(kx - k, ky), QPointF(kx + k, ky))
        p.drawLine(QPointF(kx, ky - k), QPointF(kx, ky + k))
        p.end()


class PodOverlay(QWidget):
    """Reticle and gimbal attitude, painted over the camera video.

    A transparent sibling of the video label rather than a set of QLabels:
    the reticle has to sit on the video's true centre, and the video is
    letterboxed inside the label whenever the stream's aspect ratio does
    not match the panel, so the centre moves as the panel is resized or
    swapped between thumbnail and fullscreen. Painting lets us follow the
    picture instead of the widget.

    It is transparent to the mouse, so the FloatingPanel drag/swap
    handler underneath keeps working exactly as before.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self.setAttribute(Qt.WidgetAttribute.WA_NoSystemBackground, True)
        self.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground, True)

        self.sample = None          # latest pod telemetry dict
        self.show_reticle = True
        self.video_rect = QRect()   # where the picture actually is

    # ---- inputs -------------------------------------------------------

    def set_sample(self, sample):
        self.sample = sample
        self.update()

    def set_video_rect(self, rect):
        if rect != self.video_rect:
            self.video_rect = rect
        self.update()

    # ---- drawing ------------------------------------------------------

    @staticmethod
    def _halo(painter, x, y, text, colour, align_right=False):
        """Light text on a dark halo: legible over both sky and ground,
        which a plain coloured label is not."""
        fm = painter.fontMetrics()
        if align_right:
            x -= fm.horizontalAdvance(text)
        painter.setPen(QPen(QColor(0, 0, 0, 200)))
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1),
                       (-1, -1), (1, -1), (-1, 1), (1, 1)):
            painter.drawText(int(x + dx), int(y + dy), text)
        painter.setPen(QPen(colour))
        painter.drawText(int(x), int(y), text)
        return fm.horizontalAdvance(text)

    def paintEvent(self, event):
        # The reticle marks where the camera is aimed, so it is only
        # meaningful on an actual picture. The attitude readout is not:
        # the gimbal keeps reporting whether or not video is arriving, and
        # hiding the angles whenever a frame is missing would blank the
        # numbers exactly when the operator most wants to know where the
        # pod is pointing. So they get separate rectangles.
        video = self.video_rect
        has_video = (not video.isEmpty()) and video.width() >= 40
        text_area = video if has_video else self.rect()
        if text_area.isEmpty() or text_area.width() < 40:
            return

        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)

        if self.show_reticle and has_video:
            self._draw_reticle(p, video)
        if self.sample is not None:
            self._draw_attitude(p, text_area)
        p.end()

    def _draw_reticle(self, p, r):
        """Centre cross with a gap, so the aim point stays visible."""
        cx, cy = r.center().x(), r.center().y()
        arm = max(8, int(min(r.width(), r.height()) * 0.045))
        gap = max(3, arm // 3)

        # dark pass first, then the bright line on top: the reticle stays
        # readable against a light sky or a bright road surface
        for colour, width in ((QColor(0, 0, 0, 170), 3.0),
                              (QColor(210, 235, 210, 230), 1.2)):
            p.setPen(QPen(colour, width))
            p.drawLine(cx - arm, cy, cx - gap, cy)
            p.drawLine(cx + gap, cy, cx + arm, cy)
            p.drawLine(cx, cy - arm, cx, cy - gap)
            p.drawLine(cx, cy + gap, cx, cy + arm)

        p.setPen(QPen(QColor(210, 235, 210, 160), 1.0))
        p.drawPoint(cx, cy)

    def _draw_attitude(self, p, r):
        """Gimbal angles bottom-left, link/mode bottom-right, both inside
        the picture so they cannot drift onto the black letterbox bars."""
        s = self.sample
        # Below this width the picture is the floating thumbnail. Three
        # angle rows plus link/mode/zoom leaves no video visible at that
        # size, so the thumbnail shows the gimbal angles only - that is
        # the one thing an operator needs from a glance at a thumbnail.
        compact = r.width() < 320
        big = max(9, int(min(r.width(), r.height()) * 0.030))
        if compact:
            big = max(9, min(big, int(r.height() * 0.11)))
        small = max(8, int(big * 0.78))
        pad = max(4, int(r.width() * 0.012))

        gold = QColor(HIT_GOLD)
        warn = QColor(235, 170, 60)
        unverified = not s.get("confirmed", False)

        f = QFont("Consolas")
        f.setPixelSize(big)
        f.setBold(True)
        p.setFont(f)
        line_h = p.fontMetrics().height()

        x = r.left() + pad
        y = r.bottom() - pad - int(line_h * 0.3)

        # bottom up, so the block grows away from the control strip
        rows = [("ROLL", s.get("roll")), ("PITCH", s.get("pitch")),
                ("YAW", s.get("yaw"))]
        for name, value in rows:
            if value is None:
                continue
            text = f"{name:<5} {value:+7.1f}\u00b0"
            self._halo(p, x, y, text, warn if unverified else gold)
            y -= line_h

        if unverified and not compact:
            f2 = QFont("Consolas")
            f2.setPixelSize(small)
            p.setFont(f2)
            self._halo(p, x, y - 2, "AXES UNCALIBRATED", warn)

        if compact:
            return                      # angles only on the thumbnail

        # right side: zoom, mode, link quality
        f3 = QFont("Consolas")
        f3.setPixelSize(small)
        p.setFont(f3)
        rline = p.fontMetrics().height()
        rx = r.right() - pad
        ry = r.bottom() - pad - int(rline * 0.3)

        bits = []
        rtt = s.get("rtt_ms")
        if rtt is not None:
            bits.append(f"{rtt:.0f} ms")
        if s.get("mode"):
            bits.append(s["mode"])
        if s.get("zoom") is not None:
            bits.append(f"{s['zoom']:.1f}x")
        for text in bits:
            self._halo(p, rx, ry, text, gold, align_right=True)
            ry -= rline

        if s.get("recording"):
            self._halo(p, rx, ry, "\u25cf REC", QColor(230, 70, 70),
                       align_right=True)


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

        # Reticle + gimbal attitude, painted above the video. Created after
        # the video label so it stacks on top of it.
        self.pod_overlay = PodOverlay(self)
        self.pod_overlay.hide()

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

        # Gimbal controls, right-hand group. Hidden until the pod answers,
        # so an aircraft downlink or a webcam is not cluttered with
        # controls for hardware that is not there.
        # Zoom stays in the strip; pan/tilt moved to the round pad below,
        # which sits over the video where the operator is already looking.
        # Zoom stays in the strip; pan/tilt moved to the round pad below,
        # which sits over the video where the operator is already looking.
        self.gimbal_btns = []
        self.zoom_in_btn = mk("+", "Zoom in (hold)", 22)
        self.zoom_out_btn = mk("\u2212", "Zoom out (hold)", 22)
        # Motion mode. These govern how the gimbal reacts to the
        # AIRCRAFT, not to anything in the picture - Follow means yaw
        # stays with the airframe nose, not that it tracks a target.
        self.mode_lock_btn = mk("LOCK", "Hold a fixed compass direction", 44)
        self.mode_follow_btn = mk("FOLLOW", "Yaw follows the airframe nose", 56)
        self.mode_fpv_btn = mk("FPV", "Follow roll too, pilot's-eye view", 38)
        self.mode_btns = {"lock": self.mode_lock_btn,
                          "follow": self.mode_follow_btn,
                          "fpv": self.mode_fpv_btn}
        for b in (self.zoom_out_btn, self.zoom_in_btn, self.mode_lock_btn,
                  self.mode_follow_btn, self.mode_fpv_btn):
            strip_lay.addWidget(b)
            self.gimbal_btns.append(b)
            b.hide()

        # Round pan/tilt pad, floating over the bottom-right of the video.
        self.gimbal_pad = GimbalPad(parent=self)
        self.gimbal_pad.hide()
        self._pod_present = False
        self._is_fullscreen = False

    def set_active_mode(self, mode):
        """Highlight whichever mode the pod says it is actually in, so the
        strip shows pod state rather than the last button pressed."""
        want = (mode or "").strip().lower()
        for name, btn in self.mode_btns.items():
            on = (name == want)
            btn.setStyleSheet(
                f"QPushButton {{ background-color:"
                f" {HIT_GOLD if on else HIT_RED};"
                f" color: {'#1E1B1A' if on else '#FFFFFF'};"
                f" border: none; border-radius: 3px; font-size: 10px;"
                f" font-weight: bold; }}")

    def set_gimbal_controls_visible(self, visible):
        """Show the pan/tilt/zoom controls only while a pod is answering."""
        self._pod_present = visible
        for b in self.gimbal_btns:
            b.setVisible(visible)
        self._update_pad_visibility()

    def set_fullscreen(self, is_main):
        """Told by the container which view is currently the big one."""
        self._is_fullscreen = is_main
        self._update_pad_visibility()

    def _update_pad_visibility(self):
        """The pad needs room and precise dragging, neither of which the
        thumbnail has: a 100 px control inside a small floating panel
        would cover most of the picture and fight the panel's own
        drag-to-swap handler. So it appears only when the camera is the
        main view."""
        show = (getattr(self, "_pod_present", False)
                and getattr(self, "_is_fullscreen", False))
        self.gimbal_pad.setVisible(show)
        if show:
            self._place_gimbal_pad()

    def _place_gimbal_pad(self):
        """Bottom-right of the picture, clear of the control strip and of
        the attitude readout on the opposite side."""
        pad = self.gimbal_pad
        area = self._video_rect()
        if area.isEmpty():
            area = QRect(0, 0, self.width(),
                         max(0, self.height() - self.STRIP_H))
        margin = 10
        pad.move(max(0, area.right() - pad.width() - margin),
                 max(0, area.bottom() - pad.height() - margin))
        pad.raise_()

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
        # Guarded with getattr: Qt can deliver a resize while __init__ is
        # still adding widgets, and these are created after the labels.
        overlay = getattr(self, "pod_overlay", None)
        if overlay is not None:
            overlay.setGeometry(0, 0, w, max(0, h - strip_h))
            overlay.set_video_rect(self._video_rect())
            _dock = getattr(self.window(), "pod_dock", None)
        if _dock is not None:
            _dock.reposition()
            overlay.raise_()
        pad = getattr(self, "gimbal_pad", None)
        if pad is not None and pad.isVisible():
            self._place_gimbal_pad()
        self.strip.raise_()           # strip stays clickable above both
        super().resizeEvent(event)

    def _video_rect(self):
        """Where the picture actually is inside the video label.

        The pixmap is scaled KeepAspectRatio and centred, so it rarely
        fills the label; the reticle must sit on the picture's centre,
        not the widget's, or it drifts off-aim on a letterboxed feed.
        """
        box = self.video_label.geometry()
        pm = self.video_label.pixmap()
        if pm is None or pm.isNull():
            return QRect()
        dpr = pm.devicePixelRatio() or 1.0
        pw, ph = int(pm.width() / dpr), int(pm.height() / dpr)
        return QRect(box.left() + max(0, (box.width() - pw) // 2),
                     box.top() + max(0, (box.height() - ph) // 2),
                     min(pw, box.width()), min(ph, box.height()))

    def set_pod_sample(self, sample):
        """Latest gimbal telemetry, or None to clear the overlay."""
        self.pod_overlay.set_sample(sample)
        self.pod_overlay.setVisible(sample is not None)
        if sample is not None:
            self.pod_overlay.setGeometry(
                0, 0, self.width(), max(0, self.height() - self.STRIP_H))
            self.pod_overlay.set_video_rect(self._video_rect())
            self.pod_overlay.raise_()
            self.strip.raise_()       # controls stay clickable on top

    def refresh_pod_overlay(self):
        """Re-measure the picture after a new frame: the letterbox bars
        change the moment the stream's resolution or the panel size does.

        Not guarded on isVisible(): a widget reports itself invisible
        while any ancestor is hidden, which happens during the
        map/camera swap, and skipping the update there left the reticle
        measured against the previous layout.
        """
        self.pod_overlay.set_video_rect(self._video_rect())
        _dock = getattr(self.window(), "pod_dock", None)
        if _dock is not None:
            _dock.reposition()
        if self.gimbal_pad.isVisible():
            self._place_gimbal_pad()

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


class HorizonView(QWidget):
    """The artificial horizon plus a compact strip for the background
    camera - the second video feed that plays behind the horizon.

    Same arrangement as CameraView: the strip sits along the bottom and
    the FloatingPanel leaves that band uncovered, so these buttons get
    clicks instead of the panel's drag handler.

    Buttons: gear (choose the background source) | connect/disconnect."""
    STRIP_H = 26

    def __init__(self, horizon, parent=None):
        super().__init__(parent)
        self.setStyleSheet("background-color: #000;")

        self.horizon = horizon
        horizon.setParent(self)
        horizon.show()

        self.strip = QFrame(self)
        self.strip.setStyleSheet(
            f"background-color: rgba(18,16,15,220);"
            f" border: none; border-radius: 4px;")
        strip_lay = QHBoxLayout(self.strip)
        strip_lay.setContentsMargins(4, 1, 4, 1)
        strip_lay.setSpacing(4)

        def mk(text, tip, width=0):
            b = QPushButton(text)
            b.setToolTip(tip)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setFixedHeight(19)
            if width:
                b.setFixedWidth(width)
            b.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_RED}; color: #FFF;"
                f" border: none; border-radius: 3px; font-size: 9px;"
                f" font-weight: bold; padding: 0 5px; }}"
                f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}")
            return b

        self.settings_btn = mk("\u2699", "Background camera source", 22)
        self.connect_btn = mk("BG Cam",
                              "Connect / disconnect the camera shown "
                              "behind the horizon")
        strip_lay.addWidget(self.settings_btn)
        strip_lay.addWidget(self.connect_btn)

        self.status_label = QLabel("")
        self.status_label.setStyleSheet(
            f"color: {HIT_GOLD}; font-size: 9px; background: transparent;")
        strip_lay.addWidget(self.status_label, stretch=1)

    def resizeEvent(self, event):
        w, h = self.width(), self.height()
        self.horizon.setGeometry(0, 0, w, max(0, h - self.STRIP_H))
        self.horizon.lower()
        self.strip.setGeometry(2, h - self.STRIP_H, w - 4, self.STRIP_H - 2)
        self.strip.raise_()
        super().resizeEvent(event)

    def set_status(self, text):
        """Keep the strip's width: elide instead of pushing the buttons
        off the panel when a long error message arrives."""
        self.status_label.setToolTip(text)
        metrics = self.status_label.fontMetrics()
        # Measure against the panel, not the label: the label has not been
        # laid out yet the first time a status arrives, so its own width
        # would elide a perfectly fitting message down to nothing.
        room = self.width() - self.settings_btn.width() - \
            self.connect_btn.width() - 20
        self.status_label.setText(metrics.elidedText(
            text, Qt.TextElideMode.ElideRight, max(30, room)))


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
        # Deliberately NOT a native QToolTip. A tooltip is drawn by the OS,
        # above every widget including this one's own content, at a
        # position Qt chooses near the cursor - so it can and did land
        # directly over the speed readout, with no way for this file to
        # move it or draw around it. That is a structural problem with
        # native tooltips over live telemetry, not a one-off placement
        # bug, so the fix is not showing one here at all. The resize/move/
        # scale affordance is still discoverable: the cursor already
        # changes shape per edge (see _CURSORS below), and the corner
        # itself is marked with the wedge-and-diagonals FloatGlass paints
        # (see FloatGlass.paintEvent).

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
    The Lat/Lon/Alt/Battery box keeps floating along the bottom edge."""

    def __init__(self, map_view, camera_view, horizon_widget, info_box,
                 flight_box=None):
        super().__init__()
        self.map_view = map_view
        self.camera_view = camera_view
        self.info_box = info_box
        self.info_box.setParent(self)
        # A box that grew to fit new telemetry has to be re-centred and
        # re-anchored to the bottom edge, or it grows off-centre and down
        # over the edge of the map.
        self.info_box.on_resized = self._place_overlay_boxes
        # Flight numbers along the top edge. Optional so the container can
        # still be built with the position box alone.
        self.flight_box = flight_box
        if self.flight_box is not None:
            self.flight_box.setParent(self)
            self.flight_box.on_resized = self._place_overlay_boxes

        self.camera_is_main = False   # start: map big, camera floating

        # camera thumbnail: wide enough for the 4-button control strip
        self.pip_panel = FloatingPanel(self, clickable=True,
                                       min_w=210, min_h=150)
        self.pip_panel.clicked.connect(self.swap_views)
        # horizon: square-ish minimum so the compass and tapes stay legible,
        # plus room for its background-camera strip.
        # No corner tag - an artificial horizon is self-evident, and the chip
        # only ate into the instrument.
        strip_h = self._horizon_strip_h = getattr(horizon_widget, "STRIP_H", 0)
        self.horizon_panel = FloatingPanel(self, clickable=False,
                                           min_w=150, min_h=150 + strip_h)
        self.horizon_panel.set_content(horizon_widget, reserve_bottom=strip_h)
        self._panels_placed = False
        # Set by attach_control_panels(); until then the container works
        # exactly as before.
        self.actions_panel = None
        self.actions_toggle = None
        self.modes_panel = None
        self.modes_toggle = None
        # Interface-mismatch warning (see set_warning_banner).
        self.warning_banner = None

    def set_flight_box(self, box):
        """Swap the top-edge telemetry strip (the VTOL and Copter
        interfaces each have their own fields)."""
        if box is self.flight_box:
            return
        if self.flight_box is not None:
            self.flight_box.hide()
        self.flight_box = box
        box.setParent(self)
        box.on_resized = self._place_overlay_boxes
        box.show()
        self._place_overlay_boxes()
        # Values written while it was hidden were never laid out; refit on
        # the next turn so none of them shows clipped.
        QTimer.singleShot(0, lambda b=box: _apply_overlay_refit(b))

    def set_warning_banner(self, banner):
        """A strip centred under the top telemetry box, kept above every
        floating panel. Shown only while the interface on screen does not
        match the vehicle on the link, so it can never be dragged over or
        covered by the camera thumbnail."""
        self.warning_banner = banner
        banner.setParent(self)
        banner.hide()
        self._place_overlay_boxes()

    def attach_control_panels(self, actions_panel, actions_toggle,
                              modes_panel, modes_toggle):
        """Take ownership of the vehicle-command overlays: Arm and the two
        collapsible panes.

        Actions opens by default and Modes starts collapsed. Takeoff,
        QLand and QRTL are wanted in a hurry; a mode change is a
        considered choice, and seven rows is a lot of bottom-left corner
        to cover permanently when that corner is where terrain on approach
        appears.
        """
        self.actions_panel = actions_panel
        self.actions_toggle = actions_toggle
        self.modes_panel = modes_panel
        self.modes_toggle = modes_toggle
        for widget in (actions_panel, actions_toggle,
                       modes_panel, modes_toggle):
            widget.setParent(self)
            widget.show()
        modes_panel.hide()
        self.place_control_panels()

    def _control_insets(self):
        """Room the MAIN view needs at the left edge before our overlays
        may be placed there.

        Both screenshots showed the same failure from two directions. Over
        the map, Leaflet stacks zoom, SAVE and SAT down the top-left as
        'topleft' controls, and the Actions icon landed on top of them.
        Over the camera, the connection status prints at 4,4 and a 30 px
        control strip runs along the bottom, so the Actions icon covered
        the status and the Modes icon covered Disconnect Camera and REC.

        The insets therefore depend on WHICH view is currently main, and
        this is recomputed on every swap because _apply() calls
        place_control_panels().
        """
        if self.camera_is_main:
            # status text at 4,4 above; control strip below
            return 34, getattr(self.camera_view, "STRIP_H", 30) + 8
        # Leaflet's topleft column: zoom + SAVE + SAT, stacked from 10 px
        return LEAFLET_TOPLEFT_STACK_H, 0

    def place_control_panels(self):
        """Top-left stack, in order down from the corner: Arm, the actions
        icon, then the actions pane. Bottom-left: the modes icon with its
        pane stacked upward from it.

        Both panes are measured with sizeHint() rather than height(): a
        hidden widget reports a height of zero, which would stack the
        modes pane off the bottom edge the first time it opens.
        """
        if self.actions_panel is None:
            return
        m = 10
        gap = 6
        top_inset, bottom_inset = self._control_insets()

        # Both icons keep a FIXED position and their panes fly out to the
        # right of them. Stacking a pane above or below its icon moved the
        # icon every time it opened, so the button an operator had just
        # aimed at was somewhere else by the time the pane appeared - and
        # the seven-row modes pane climbed most of the left edge. Sideways,
        # the two icons never move and the panes open into empty map.
        self.actions_toggle.move(m, m + top_inset)
        self.actions_toggle.raise_()

        self.actions_panel.adjustSize()
        self.actions_panel.move(m + self.actions_toggle.width() + gap,
                                self.actions_toggle.y())
        if self.actions_panel.isVisible():
            self.actions_panel.raise_()

        btn = self.modes_toggle
        btn.move(m, self.height() - btn.height() - m - bottom_inset)
        btn.raise_()

        panel = self.modes_panel
        panel.adjustSize()
        # Bottom-aligned with its icon, so a tall pane grows upward into
        # the map instead of off the bottom edge.
        ph = panel.sizeHint().height()
        panel.move(m + btn.width() + gap,
                   max(m, btn.y() + btn.height() - ph))
        if panel.isVisible():
            panel.raise_()

    def swap_views(self):
        self.camera_is_main = not self.camera_is_main
        self._apply()

    def _apply(self):
        if self.camera_is_main:
            main, thumb = self.camera_view, self.map_view
            self.pip_panel.tag = ""
        else:
            main, thumb = self.map_view, self.camera_view
            # No tag on the camera thumbnail: a video feed needs no label.
            self.pip_panel.tag = ""
        main.setParent(self)
        main.setGeometry(0, 0, self.width(), self.height())
        main.show()
        main.lower()
        reserve = (thumb.STRIP_H if isinstance(thumb, CameraView) else 0)
        self.pip_panel.set_content(thumb, reserve_bottom=reserve)
        # the gimbal pad is only usable at full size
        self.camera_view.set_fullscreen(self.camera_is_main)
        self.pip_panel.raise_()
        self.horizon_panel.raise_()
        # Control overlays sit above the draggable panels: they are fixed
        # furniture, and a camera thumbnail dragged over the landing
        # button would hide it.
        self.place_control_panels()
        # telemetry boxes stay on top of everything
        self._place_overlay_boxes()

    def _place_overlay_boxes(self):
        """Size the telemetry overlay to its contents and pin it to the
        bottom edge. HDOP/Sat used to float here too and overlapped this
        box on a short window; they live in the status bar now.

        Also called by the box itself when a value grows past the width it
        was last laid out at (see _refit_overlay)."""
        self.info_box.adjustSize()
        self.info_box.move((self.width() - self.info_box.width()) // 2,
                           self.height() - self.info_box.height() - 10)
        self.info_box.raise_()

        top = 10
        if getattr(self, "flight_box", None) is not None:
            self.flight_box.adjustSize()
            self.flight_box.move(
                (self.width() - self.flight_box.width()) // 2, 10)
            self.flight_box.raise_()
            top = self.flight_box.y() + self.flight_box.height() + 6

        banner = getattr(self, "warning_banner", None)
        if banner is not None and not banner.isHidden():
            # A fixed width, or word-wrap settles on a tall narrow column.
            banner.setFixedWidth(max(200, min(700, self.width() - 120)))
            banner.adjustSize()
            banner.move((self.width() - banner.width()) // 2, top)
            banner.raise_()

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
            # Camera thumbnail top-right, horizon directly below it. The
            # horizon used to open at 10,10 - the top-left corner the
            # Actions overlay now occupies - so it would have covered
            # Takeoff, QLand and QRTL on every startup. Both stay
            # draggable from here.
            self.pip_panel.setGeometry(self.width() - 240, 10, 230, 140)
            self.horizon_panel.setGeometry(self.width() - 240, 160, 200,
                                           200 + self._horizon_strip_h)
            self._panels_placed = True
        self._clamp_panel(self.pip_panel)
        self._clamp_panel(self.horizon_panel)
        self.place_control_panels()
        self._apply()
        if event is not None:
            super().resizeEvent(event)

    def showEvent(self, event):
        self.resizeEvent(None)
        super().showEvent(event)


def app_icon():
    
    global _APP_ICON
    if _APP_ICON is None:
        here = os.path.dirname(os.path.abspath(__file__))
        _APP_ICON = QIcon()
        for path in [os.path.join(here, "assets", "hit_logo.png"),
                     os.path.join(here, "hit_logo.png")]:
            if os.path.exists(path):
                pm = QPixmap(path)
                if not pm.isNull():
                    _APP_ICON = QIcon(pm)
                    break
    return _APP_ICON


_APP_ICON = None


def aerial_survey_icon(size=20):
    """Drawn target/crosshair glyph for the Aerial Survey header button -
    no image asset needed, matches the gold/red HIT palette."""
    pm = QPixmap(size, size)
    pm.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pm)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    c = size / 2.0
    gold_pen = QPen(QColor(HIT_GOLD))
    gold_pen.setWidthF(size * 0.09)
    painter.setPen(gold_pen)
    painter.drawLine(QPointF(c, size * 0.05), QPointF(c, size * 0.95))
    painter.drawLine(QPointF(size * 0.05, c), QPointF(size * 0.95, c))
    red_pen = QPen(QColor(HIT_RED))
    red_pen.setWidthF(size * 0.12)
    painter.setPen(red_pen)
    painter.setBrush(QBrush(QColor(HIT_RED)))
    painter.setOpacity(0.35)
    painter.drawEllipse(QPointF(c, c), size * 0.24, size * 0.24)
    painter.setOpacity(1.0)
    painter.setBrush(Qt.BrushStyle.NoBrush)
    painter.drawEllipse(QPointF(c, c), size * 0.30, size * 0.30)
    painter.end()
    return QIcon(pm)

def settings_icon(size=20, colour=None):
    """Drawn gear for the Settings header button. Painted rather than the
    U+2699 glyph, which some Windows fonts lack or draw as a colour emoji."""
    pm = QPixmap(size, size)
    pm.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pm)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    c = size / 2.0
    teeth = 8
    outer, root, hole = size * 0.47, size * 0.34, size * 0.15
    gear = QPainterPath()
    pts = []
    for i in range(teeth * 2):
        # each tooth is a flat top over a third of its pitch, then a root
        a0 = math.pi * 2 * i / (teeth * 2)
        r = outer if i % 2 == 0 else root
        for da in (-0.17, 0.17):
            a = a0 + da * (math.pi * 2 / (teeth * 2)) * 1.6
            pts.append(QPointF(c + r * math.cos(a), c + r * math.sin(a)))
    gear.addPolygon(QPolygonF(pts))
    gear.closeSubpath()
    gear.addEllipse(QPointF(c, c), hole, hole)
    gear.setFillRule(Qt.FillRule.OddEvenFill)
    painter.setPen(Qt.PenStyle.NoPen)
    painter.setBrush(QBrush(QColor(colour or TEXT_MUTED)))
    painter.drawPath(gear)
    painter.end()
    return QIcon(pm)


# Flags shared by every sub-window (Plan / Parameter / Log). Deliberately NOT
# Qt::Tool and deliberately UNPARENTED at construction: a tool window, or a
# window owned by the main window, is skipped by the Windows taskbar, so it
# gets no button and no Aero-peek thumbnail and cannot be Alt-Tabbed to on its
# own. These are full top-level windows instead - each one its own taskbar
# entry with a live preview, minimisable and stackable independently of the
# main GCS window.
SUBWINDOW_FLAGS = (
    Qt.WindowType.Window
    | Qt.WindowType.WindowMinimizeButtonHint
    | Qt.WindowType.WindowMaximizeButtonHint
    | Qt.WindowType.WindowCloseButtonHint
)


# A window asks for its DESIGN size; the screen decides what it gets. The
# sizes below were chosen on a large monitor, and on a 1366x768 laptop - with
# the app's own 1.2 UI scale on top - a 1100x700 request lands taller than the
# desktop, so the operator drags and resizes the Plan window every time it is
# opened. Clamping to the available geometry (which already excludes the
# taskbar) and centring means it opens usable on whatever it lands on.
SCREEN_MARGIN_W = 60
SCREEN_MARGIN_H = 80


def dark_window_css():
    """Stylesheet for a top-level window: the dark background, plus the
    message boxes that inherit it.

    A bare "background-color" on a window reaches every child, including
    the QMessageBox confirmations parented to it (Arm, Disarm, Takeoff,
    Go To...). Their text keeps the platform's default colour - black on a
    light-mode desktop - so the safety prompts read dark-on-dark. The
    dialogs get their own panel colour and theme text here."""
    return (
        f"* {{ background-color: {BG}; }}"
        f"QMessageBox {{ background-color: {PANEL}; }}"
        f"QMessageBox QLabel {{ color: {TEXT}; background: transparent;"
        f" font-size: 13px; }}"
        f"QMessageBox QPushButton {{ background-color: #2A2624; color: {TEXT};"
        f" border: 1px solid {PANEL_EDGE}; border-radius: 4px;"
        f" padding: 5px 16px; min-width: 64px; }}"
        f"QMessageBox QPushButton:hover {{ border: 1px solid {TEXT_MUTED}; }}"
        f"QMessageBox QPushButton:default {{ border: 1px solid {HIT_GOLD}; }}"
    )


def screen_of(win, ref=None):
    """The screen this window will appear on, preferring the one `ref` is on."""
    for candidate in (ref, win):
        if candidate is not None:
            scr = candidate.screen()
            if scr is not None:
                return scr
    return QApplication.primaryScreen()


def fit_to_screen(win, want_w, want_h, ref=None):
    """Size `win` to at most the usable screen area, then centre it there."""
    scr = screen_of(win, ref)
    if scr is None:                       # no screen at all (headless probe)
        win.resize(want_w, want_h)
        return
    avail = scr.availableGeometry()
    w = max(320, min(want_w, avail.width() - SCREEN_MARGIN_W))
    h = max(240, min(want_h, avail.height() - SCREEN_MARGIN_H))
    win.resize(w, h)
    win.move(avail.x() + (avail.width() - w) // 2,
             avail.y() + (avail.height() - h) // 2)


def present_window(win):
    """Bring a sub-window to the operator, from whatever state it is in.

    Not showNormal(): that would un-maximise a window the operator had
    maximised. Clearing only the minimised bit keeps everything else."""
    if win.isMinimized():
        win.setWindowState(
            (win.windowState() & ~Qt.WindowState.WindowMinimized)
            | Qt.WindowState.WindowActive)
    # The window may have been sized on a bigger monitor that is now
    # unplugged, or moved to a smaller one. Only re-fit when it genuinely no
    # longer fits: re-centring a window the operator has placed deliberately
    # would be its own annoyance.
    if not win.isMaximized() and not win.isFullScreen():
        scr = screen_of(win)
        if scr is not None:
            avail = scr.availableGeometry()
            if (win.width() > avail.width()
                    or win.height() > avail.height()):
                fit_to_screen(win, win.width(), win.height())
    win.show()
    win.raise_()
    win.activateWindow()


def _refresh_main_tabs(main_app):
    """Ask the main window to restyle its tab bar. Called from the child
    windows' show/hide events, which can also fire while the application is
    tearing down - so a half-built or already-gone main window is ignored
    rather than allowed to raise during shutdown."""
    refresh = getattr(main_app, "_refresh_tab_highlights", None)
    if refresh is None:
        return
    try:
        refresh()
    except RuntimeError:
        pass


class ToolWindow(QMainWindow):
    """An independent native window that hosts one tab's content widget
    (the Parameter table, or the Log view). It lets Plan / Parameter / Log
    open as separate windows - each with its own taskbar button, preview
    thumbnail and Alt-Tab entry - while the main window stays on the Data
    view. They are ordinary windows: they can be minimised, maximised, sent
    behind the main window, or moved to another monitor or virtual desktop.

    The content widget is still built by the main window's _build_* method,
    so all its attributes (param_table, log_view, ...) and signal wiring
    keep working exactly as before - it just lives here instead of in the
    in-app stack. Closing hides the window so it can be reopened cheaply."""

    def __init__(self, title, content, main_app):
        # No Qt parent: this is an independent top-level window with its own
        # taskbar button and preview thumbnail (see SUBWINDOW_FLAGS). main_app
        # is kept as a plain attribute for the data and signals it provides -
        # it is NOT this window's owner, so Python must hold the reference
        # (the main window keeps it in _tool_windows) or it would be
        # garbage-collected the moment it is built.
        super().__init__()
        self.main_app = main_app
        self.setWindowTitle(title)
        self.setWindowFlags(SUBWINDOW_FLAGS)
        self.setWindowIcon(app_icon())
        # Unparented windows count towards "last window closed"; without this
        # the whole GCS would quit if this happened to be the last one shut.
        self.setAttribute(Qt.WidgetAttribute.WA_QuitOnClose, False)
        fit_to_screen(self, 900, 620, ref=main_app)
        self._force_close = False
        holder = QWidget()
        lay = QVBoxLayout(holder)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(content)
        self.setCentralWidget(holder)
        self.setStyleSheet(dark_window_css())

    def closeEvent(self, event):
        # The operator clicking X should only HIDE this window: the built
        # content (and its live signal connections) is reused next time the
        # button is pressed. But the same event fires when the application
        # is shutting down, and refusing it there would strand this window
        # on screen with a dead backend behind it - so the parent sets
        # _force_close first and we let it through.
        if self._force_close:
            event.accept()
            return
        event.ignore()
        self.hide()

    # Keep the tab bar showing which of these windows are currently open.
    # Minimizing does NOT fire hideEvent, so a parked window stays marked
    # open - which is also the hint for how to get it back.
    def showEvent(self, event):
        super().showEvent(event)
        _refresh_main_tabs(self.main_app)

    def hideEvent(self, event):
        super().hideEvent(event)
        _refresh_main_tabs(self.main_app)


# Thickness of the strip that collapses the mission list. Slim enough that
# the map keeps the space, thick enough to be an easy mouse target.
PANEL_HANDLE_W = 20
# One height for every control on the Plan screen's two toolbars, so each row
# reads as a row rather than as a stack of differently sized buttons.
BAR_H = 24


class PanelHandle(QPushButton):
    """The strip between the map and the mission list along the bottom.

    Click it and the list drops away so the map has the whole window; click
    again and it comes back. Drag it and the list changes height. It is always
    visible - a panel that can be hidden needs a way back that is on screen,
    not in a menu - and when collapsed it says what is behind it rather than
    leaving a bare arrow.

    The status line lives inside the list, so a message that arrives while it
    is hidden would go unseen. Rather than pop the list open under the
    operator's hands, the strip shows a dot and carries the text in its
    tooltip until the list is opened again."""

    LABEL = "MISSION WAYPOINTS"

    # Drag the strip to resize, click it to collapse. The two are told apart
    # by distance: anything under this many pixels of travel was a click,
    # which is what stops a shaky hand resizing the list by four pixels every
    # time the operator means to hide it.
    DRAG_SLOP = 4

    dragStarted = pyqtSignal()
    dragMoved = pyqtSignal(int)     # pointer travel from the press, in px
    toggled = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self._press_y = None
        self._dragging = False
        self.setCursor(Qt.CursorShape.SizeVerCursor)
        self.setFixedHeight(PANEL_HANDLE_W)
        self.setSizePolicy(QSizePolicy.Policy.Expanding,
                           QSizePolicy.Policy.Fixed)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.setFlat(True)
        self._collapsed = False
        self._hover = False
        self._unread = False
        # Press and release are handled below and never reach QAbstractButton,
        # so a real mouse click emits `toggled` and nothing else. This is for
        # the other ways a button can be activated - a script, a test, an
        # accessibility tool - which go through click() and would otherwise
        # do nothing at all.
        self.clicked.connect(lambda _checked=False: self.toggled.emit())
        self._refresh_tip()

    # ----- state -----
    def set_collapsed(self, collapsed):
        self._collapsed = bool(collapsed)
        if not self._collapsed:
            self._unread = False
        # Nothing to drag when the list is away, so the cursor stops
        # offering it.
        self.setCursor(Qt.CursorShape.PointingHandCursor if self._collapsed
                       else Qt.CursorShape.SizeVerCursor)
        self._refresh_tip()
        self.update()

    def flag_unread(self, text):
        """A status message arrived while the list was hidden."""
        if not self._collapsed:
            return
        self._unread = True
        self.setToolTip(f"{self.LABEL.title()}: {text}\n\nClick to show the list")
        self.update()

    def _refresh_tip(self):
        self.setToolTip("Show the mission list" if self._collapsed
                        else "Drag to resize the list, click to hide it and "
                             "give the map the whole window")

    # ----- click to collapse, drag to resize -----
    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self._press_y = event.globalPosition().toPoint().y()
            self._dragging = False
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._press_y is None or self._collapsed:
            super().mouseMoveEvent(event)
            return
        travel = event.globalPosition().toPoint().y() - self._press_y
        if not self._dragging and abs(travel) > self.DRAG_SLOP:
            self._dragging = True
            self.dragStarted.emit()
        if self._dragging:
            self.dragMoved.emit(travel)
        event.accept()

    def mouseReleaseEvent(self, event):
        if self._press_y is None:
            super().mouseReleaseEvent(event)
            return
        was_drag = self._dragging
        self._press_y = None
        self._dragging = False
        event.accept()
        # A drag that ends over the strip must not also collapse the list.
        if not was_drag and self.rect().contains(event.position().toPoint()):
            self.toggled.emit()

    # ----- painting -----
    def enterEvent(self, event):
        self._hover = True
        self.update()
        super().enterEvent(event)

    def leaveEvent(self, event):
        self._hover = False
        self.update()
        super().leaveEvent(event)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        painter.fillRect(0, 0, w, h, QColor(PANEL))
        painter.setPen(QPen(QColor(PANEL_EDGE), 1))
        painter.drawLine(0, 0, w, 0)
        painter.drawLine(0, h - 1, w, h - 1)

        ink = QColor(HIT_GOLD) if self._hover else QColor(TEXT_MUTED)
        painter.setPen(QPen(ink, 2, cap=Qt.PenCapStyle.RoundCap,
                            join=Qt.PenJoinStyle.RoundJoin))
        # Chevron points the way the list will travel: down to send it off
        # the bottom edge, up to pull it back over the map.
        cx, cy, arm = 16.0, h / 2.0, 3.5
        tip = cy - arm if self._collapsed else cy + arm
        back = cy + arm if self._collapsed else cy - arm
        painter.drawLine(QPointF(cx - arm, back), QPointF(cx, tip))
        painter.drawLine(QPointF(cx, tip), QPointF(cx + arm, back))

        font = painter.font()
        font.setPointSize(8)
        font.setBold(True)
        painter.setFont(font)
        painter.setPen(ink)
        painter.drawText(QRectF(cx + 12, 0, w - cx - 26, h),
                         int(Qt.AlignmentFlag.AlignVCenter
                             | Qt.AlignmentFlag.AlignLeft), self.LABEL)
        if self._unread:
            painter.setBrush(QColor(HIT_GOLD))
            painter.setPen(Qt.PenStyle.NoPen)
            painter.drawEllipse(QPointF(w - 14.0, h / 2.0), 3.5, 3.5)
        painter.end()


class WaypointTable(QTableWidget):
    """The Plan screen's waypoint table, with rows that reorder by dragging.

    The move is deliberately NOT left to Qt. Its own InternalMove copies item
    data between rows, and every row here owns a QComboBox in the Command
    column - a widget, not item data, which would be left behind on the row it
    started on. So the drop is intercepted and turned into one signal; the
    window reorders the waypoint list and rebuilds the table from it, which is
    also what keeps the map markers and the row numbers in step."""

    rowMoved = pyqtSignal(int, int)     # source row, insertion point
    # Anything that moves the cells under the floating + button: a resize, a
    # scroll, a column that changed width.
    viewportChanged = pyqtSignal()

    # Qt's own drop indicator cannot say what this table actually does. It
    # reports OnItem for everything except the outer 2 px of a row, and paints
    # a BOX AROUND THE ROW - which reads as "drop onto this waypoint and
    # replace it". The drop never does that: drop_row() inserts BETWEEN rows
    # on the half-way rule. So Qt's indicator is switched off in the window
    # that builds this table, and the real insertion point is drawn here.
    _drop_slot = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # A column changing width moves the cells sideways WITHOUT resizing
        # the table, so resizeEvent never fires and the header has to say so
        # itself - otherwise the floating + is left behind at the old x.
        self.horizontalHeader().sectionResized.connect(
            lambda *_: self.viewportChanged.emit())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.viewportChanged.emit()

    def scrollContentsBy(self, dx, dy):
        super().scrollContentsBy(dx, dy)
        self.viewportChanged.emit()

    def dragMoveEvent(self, event):
        super().dragMoveEvent(event)
        if event.source() is not self:
            return              # not a reorder; leave it to the base class
        self.note_drop_at(event.position().toPoint())
        event.accept()

    def note_drop_at(self, pos):
        """Remember where a drop here would land, and redraw the line."""
        slot = self.drop_row(pos)
        if slot != self._drop_slot:
            self._drop_slot = slot
            self.viewport().update()
            # The + floats in the empty space below the last row, which is
            # exactly where a row is dropped to send it to the end. A button
            # there would swallow that drop, so it gets out of the way for
            # the duration of the drag.
            self.viewportChanged.emit()
        return slot

    def dragLeaveEvent(self, event):
        self._clear_drop_slot()
        super().dragLeaveEvent(event)

    def _clear_drop_slot(self):
        if self._drop_slot is not None:
            self._drop_slot = None
            self.viewport().update()
            self.viewportChanged.emit()

    def _slot_y(self, slot):
        """Screen y of the boundary a drop at `slot` would insert on."""
        if self.rowCount() == 0:
            return 0
        if slot < self.rowCount():
            return self.visualRect(self.model().index(slot, 0)).top()
        return self.visualRect(
            self.model().index(self.rowCount() - 1, 0)).bottom()

    def paintEvent(self, event):
        super().paintEvent(event)
        if self._drop_slot is None:
            return
        y = max(1, min(self._slot_y(self._drop_slot),
                       self.viewport().height() - 2))
        painter = QPainter(self.viewport())
        painter.setPen(QPen(QColor(HIT_GOLD), 2))
        painter.drawLine(2, y, self.viewport().width() - 2, y)
        # End caps: a bare line can be mistaken for a row separator, and the
        # operator is deciding where a leg of the flight goes.
        painter.drawLine(2, y - 3, 2, y + 3)
        painter.drawLine(self.viewport().width() - 2, y - 3,
                         self.viewport().width() - 2, y + 3)
        painter.end()

    def drop_row(self, pos):
        """Which slot in the list a drop at `pos` means.

        Dropping on the lower half of a row means "after it", the upper half
        "before it", and past the last row means "at the end" - the same
        reading as the drop indicator Qt draws while dragging."""
        index = self.indexAt(pos)
        if not index.isValid():
            return self.rowCount()
        rect = self.visualRect(index)
        return index.row() + (1 if pos.y() >= rect.center().y() else 0)

    def dropEvent(self, event):
        if event.source() is not self:
            # A drop from somewhere else in the app is not a reorder.
            super().dropEvent(event)
            return
        dest = self.drop_row(event.position().toPoint())
        self._clear_drop_slot()
        # NOT MoveAction. Qt's startDrag() cleans up after a move it believes
        # it performed: when drag.exec() returns MoveAction it deletes the
        # source row from the view. This table does not work that way - the
        # window rebuilds it from self.waypoints - so that cleanup ran AFTER
        # the rebuild and quietly removed one row from the display. The plan
        # still held every waypoint and Write still uploaded them, so the
        # operator saw a mission one leg shorter than the one that would fly.
        event.setDropAction(Qt.DropAction.CopyAction)
        event.accept()
        self.rowMoved.emit(self.currentRow(), dest)


class MissionPlannerWindow(QMainWindow):
    """Standalone mission planning window: click-to-add waypoints on a map,
    edit them, and Read/Write missions to the vehicle or Load/Save them
    to a file - matching real Mission Planner's Plan screen workflow."""

    # (header, fixed pixel width or None to stretch). Command stretches
    # because its names are the long ones (DO_GIMBAL_MANAGER_PITCHYAW).
    # "Alt rel" is not a space saving: the home panel on this same screen
    # shows an altitude AMSL (520 m at Taxila), and an unlabelled "Alt" of
    # 50 next to an unlabelled "Alt" of 520 is read as two numbers in one
    # datum. They are not - every item here is metres ABOVE HOME.
    # P1..P4 are placeholders: the headers are rewritten to the selected
    # row's own parameter names (see _update_param_headers), the way Mission
    # Planner does it, because a mission item's four floats mean different
    # things under different commands.
    # None means "share whatever is left over". The grid is as wide as the
    # window now, and handing all of that to Command produced a 950 px
    # dropdown next to 66 px value columns. Command instead takes exactly
    # what the longest name in it needs (measured in __init__) and the spare
    # width goes to the columns whose numbers the operator actually reads.
    WP_COLUMNS = [("#", 26), ("Command", 0),
                  ("P1", None), ("P2", None), ("P3", None), ("P4", None),
                  ("Latitude", None), ("Longitude", None),
                  ("Alt rel (m)", None), ("Del", 34)]
    # Left for the dropdown arrow and the cell's own padding, on top of the
    # measured text width.
    COMMAND_CHROME = 46
    (COL_INDEX, COL_COMMAND, COL_P1, COL_P2, COL_P3, COL_P4,
     COL_LAT, COL_LON, COL_ALT, COL_DELETE) = range(10)
    PARAM_COLS = (COL_P1, COL_P2, COL_P3, COL_P4)

    # Read-only cells still take part in selection and dragging - a row that
    # cannot be selected cannot be picked up, and the coordinate columns are
    # the easiest place to grab a row by. Drop-enabled is cleared throughout
    # so the drop indicator lands BETWEEN rows rather than on one.
    CELL_FLAGS = (Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsSelectable
                  | Qt.ItemFlag.ItemIsDragEnabled)

    def __init__(self, main_app):
        # Independent top-level window, same as ToolWindow above: own taskbar
        # button, own thumbnail, no Qt parent (the main window holds the
        # reference in mission_planner_window).
        super().__init__()
        self.main_app = main_app  # gives access to main_app.mav_thread
        self.setWindowTitle("HIT - Mission Planning")
        self.setWindowFlags(SUBWINDOW_FLAGS)
        self.setWindowIcon(app_icon())
        self.setAttribute(Qt.WidgetAttribute.WA_QuitOnClose, False)
        fit_to_screen(self, 1100, 700, ref=main_app)
        self.waypoints = []
        self._last_click_seq = 0
        self._last_drag_seq = 0
        self._last_del_seq = 0
        self._last_dl_seq = 0
        self._centered_on_drone = False
        self._home_pick_mode = False
        # Which row the param columns are named for. None until a row is
        # selected, which is also the state the table opens in.
        self._selected_row = None
        # Guards _on_wp_table_edited against the writes _refresh_wp_table
        # makes while rebuilding, and against a param cell being rewritten
        # from inside a Command change.
        self._table_updating = False
        # The list's height is the operator's to set by dragging the handle;
        # PANEL_H is only where it starts.
        self.panel_h = self.PANEL_H
        self._resize_from = self.PANEL_H
        self.home = None                # {"lat":.., "lon":.., "alt":..} or None
        self.map_ready = False

        # No layout on the central widget: the map fills it and the waypoint
        # panel floats OVER the map's right edge rather than taking space from
        # it, so collapsing the panel does not resize the map underneath - the
        # view never jumps, and the operator keeps the whole window of map
        # whether the panel is open or shut. Same arrangement the Data screen
        # uses for its own floating panels; geometry is set in _place_panel().
        self.central = QWidget()
        self.setCentralWidget(self.central)
        self.central.setStyleSheet(f"background-color: {BG};")

        self.map_view = QWebEngineView(self.central)
        self.map_view.setHtml(build_plan_map_html())
        self.map_view.loadFinished.connect(self._on_map_loaded)

        # ---- HOME, one row across the top -----------------------------
        # Mission Planner keeps home on its own line above the map; so does
        # this now. It was a boxed block inside the side panel, which is part
        # of what made that panel tall enough to swallow the map.
        panel_rgb = ", ".join(str(int(PANEL.lstrip("#")[i:i + 2], 16))
                              for i in (0, 2, 4))
        self.home_bar = QWidget(self.central)
        self.home_bar.setObjectName("homeBar")
        self.home_bar.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.home_bar.setStyleSheet(
            f"#homeBar {{ background-color: rgba({panel_rgb}, 0.97);"
            f" border-bottom: 1px solid {PANEL_EDGE}; }}")
        home_row = QHBoxLayout(self.home_bar)
        home_row.setContentsMargins(10, 5, 10, 5)
        home_row.setSpacing(6)

        home_title = QLabel("HOME")
        home_title.setStyleSheet(
            "color: #37C871; font-size: 11px; font-weight: bold;"
            " letter-spacing: 1px; border: none;")
        home_row.addWidget(home_title)
        self.home_source_label = QLabel("not set")
        self.home_source_label.setStyleSheet(
            f"color: {TEXT_MUTED}; font-size: 9px; border: none;")
        home_row.addWidget(self.home_source_label)
        home_row.addSpacing(8)

        def _bar_button(text, slot):
            """Every control on these two rows is the same height, and only
            as wide as its own label - the full-width stacked buttons are
            what the side panel needed, not what a row needs."""
            btn = self._make_button(text, slot)
            btn.setFixedHeight(BAR_H)
            btn.setMinimumWidth(0)
            btn.setSizePolicy(QSizePolicy.Policy.Preferred,
                              QSizePolicy.Policy.Fixed)
            return btn

        def _bar_field(label, placeholder, width, tip=""):
            lbl = self._field_label(label)
            lbl.setStyleSheet(
                f"color: {TEXT_MUTED}; font-size: 10px; border: none;")
            if tip:
                lbl.setToolTip(tip)
            home_row.addWidget(lbl)
            edit = QLineEdit()
            edit.setStyleSheet(self._edit_style())
            edit.setPlaceholderText(placeholder)
            edit.setFixedWidth(width)
            edit.setFixedHeight(BAR_H)
            home_row.addWidget(edit)
            return edit

        self.home_lat_edit = _bar_field("Lat", "--", 92)
        self.home_lon_edit = _bar_field("Lon", "--", 92)
        # Labelled AMSL permanently, not just as placeholder text: the
        # placeholder disappears the moment a home is read from the vehicle,
        # which is exactly when the number (520.09 at Taxila) starts sitting
        # next to waypoint altitudes of 50 in the grid below it.
        self.home_alt_edit = _bar_field(
            "Alt AMSL", "m AMSL", 76,
            "Home altitude above MEAN SEA LEVEL. Waypoint altitudes in the "
            "grid are measured from here, not from this number.")
        home_row.addSpacing(6)
        self.home_pick_btn = _bar_button("Pick", self.toggle_home_pick)
        home_row.addWidget(self.home_pick_btn)
        home_row.addWidget(_bar_button("Drone Pos", self.home_from_drone))
        home_row.addWidget(_bar_button("Set on Vehicle",
                                       self.send_home_to_vehicle))
        # The home controls end here; everything after the stretch is pushed
        # to the far right of the bar.
        home_row.addStretch()
        # How far the plan flies, parked in the top-right corner of the
        # screen. It is a readout, not a control, so it does not belong in
        # the run of home fields and buttons on the left - out at the right
        # edge it is the one number on the bar that never moves as those
        # controls change width, which is what makes it quick to find.
        self.mission_len_label = QLabel()
        self.mission_len_label.setObjectName("missionLen")
        self.mission_len_label.setStyleSheet(
            f"#missionLen {{ color: {HIT_GOLD}; font-size: 11px;"
            f" font-weight: bold; border: none; }}")
        self.mission_len_label.setAlignment(
            Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        home_row.addWidget(self.mission_len_label)

        # ---- the mission list, across the bottom ------------------------
        self.wp_panel = QWidget(self.central)
        self.wp_panel.setObjectName("wpPanel")
        self.wp_panel.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        # Near-opaque rather than solid: enough of the map shows through at
        # the edges to read as something lying ON it, without costing any
        # legibility.
        self.wp_panel.setStyleSheet(
            f"#wpPanel {{ background-color: rgba({panel_rgb}, 0.97);"
            f" border-top: 1px solid {PANEL_EDGE}; }}")
        dock = QVBoxLayout(self.wp_panel)
        dock.setContentsMargins(8, 6, 8, 4)
        dock.setSpacing(5)

        # Every mission action on ONE row above the grid, the way Mission
        # Planner has them, instead of four stacked rows of full-width
        # buttons down the side.
        tools = QHBoxLayout()
        tools.setSpacing(6)
        for text, slot in (("Clear All", self.clear_waypoints),
                           ("Clear on Vehicle", self.clear_mission_on_vehicle),
                           ("Read", self.read_mission),
                           ("Write", self.write_mission)):
            tools.addWidget(_bar_button(text, slot))
        tools.addSpacing(10)
        self.file_path_edit = QLineEdit()
        self.file_path_edit.setPlaceholderText(
            "mission.json / .waypoints / .plan")
        self.file_path_edit.setStyleSheet(self._edit_style())
        self.file_path_edit.setFixedHeight(BAR_H)
        tools.addWidget(self.file_path_edit, stretch=1)
        tools.addWidget(_bar_button("...", self.browse_file))
        tools.addWidget(_bar_button("Load Mission", self.load_mission_file))
        tools.addWidget(_bar_button("Save Mission", self.save_mission_file))
        # Swarm: one mission per drone (swarm_plan.py). The bar stays hidden
        # until the Swarm window has drones; "This vehicle" is the header
        # connection, exactly as before.
        from swarm_plan import SwarmPlanBar
        self.swarm_bar = SwarmPlanBar(self)
        dock.addWidget(self.swarm_bar)
        dock.addLayout(tools)

        self.wp_table = WaypointTable(0, len(self.WP_COLUMNS))
        self.wp_table.setHorizontalHeaderLabels(
            [c[0] for c in self.WP_COLUMNS])
        alt_head = self.wp_table.horizontalHeaderItem(self.COL_ALT)
        if alt_head is not None:
            alt_head.setToolTip(
                "Altitude in metres ABOVE HOME, not above sea level\n"
                "(MAV_FRAME_GLOBAL_RELATIVE_ALT). The HOME row along the "
                "top of the window shows home's own altitude, which is "
                "AMSL.")
        self._update_param_headers()
        header = self.wp_table.horizontalHeader()
        # Command is sized to the longest name the dropdown can show -
        # DO_GIMBAL_MANAGER_PITCHYAW - so no command is ever elided, and not
        # one pixel wider than that.
        command_w = self.COMMAND_CHROME + max(
            self.wp_table.fontMetrics().horizontalAdvance(label)
            for label, _ in PLAN_COMMANDS)
        for col, (_, width) in enumerate(self.WP_COLUMNS):
            if width is None:
                header.setSectionResizeMode(col, QHeaderView.ResizeMode.Stretch)
            else:
                header.setSectionResizeMode(
                    col, QHeaderView.ResizeMode.Fixed)
                self.wp_table.setColumnWidth(
                    col, command_w if col == self.COL_COMMAND else width)
        # Headers left-aligned like the values under them. Centred headings
        # over columns this wide left "Latitude" floating above a number
        # that starts 60 px to its left.
        header.setDefaultAlignment(Qt.AlignmentFlag.AlignLeft
                                   | Qt.AlignmentFlag.AlignVCenter)
        self.wp_table.verticalHeader().setVisible(False)
        self.wp_table.setStyleSheet(self._table_style())
        # Drag a row to reorder the mission. Whole rows, one at a time: a
        # waypoint is the unit an operator thinks in, and a multi-row move
        # would have to define what happens to the legs between them.
        self.wp_table.setSelectionBehavior(
            QAbstractItemView.SelectionBehavior.SelectRows)
        self.wp_table.setSelectionMode(
            QAbstractItemView.SelectionMode.SingleSelection)
        self.wp_table.setDragEnabled(True)
        self.wp_table.setAcceptDrops(True)
        # Off: WaypointTable draws its own insertion line, because Qt's
        # indicator would box the row under the cursor and promise a swap.
        self.wp_table.setDropIndicatorShown(False)
        self.wp_table.setDragDropOverwriteMode(False)
        # DragDrop, not InternalMove. InternalMove forces MoveAction as the
        # ONLY action a drop may take, which makes Qt clean up after itself by
        # deleting the row it believes it moved - a row this window has
        # already rebuilt from self.waypoints. The table then showed one
        # waypoint fewer than the plan actually held, while Write still
        # uploaded them all. In DragDrop mode the drop can answer CopyAction
        # (see WaypointTable.dropEvent) and Qt deletes nothing.
        self.wp_table.setDragDropMode(
            QAbstractItemView.DragDropMode.DragDrop)
        self.wp_table.itemChanged.connect(self._on_wp_table_edited)
        self.wp_table.itemSelectionChanged.connect(self._on_wp_selected)
        self.wp_table.rowMoved.connect(self._move_waypoint)
        dock.addWidget(self.wp_table, stretch=1)

        # One click, one more waypoint on the end of the mission. The map is
        # still the natural way to place a point, but a plan can be grown
        # without leaving the table - and the map cannot be clicked at all
        # before it has loaded.
        #
        # Same size and styling as the row's own remove button, and indented
        # to sit under the Command column, so + and - read as the pair they
        # are. It was a full-width banner before, which gave the commonest
        # action on the screen more weight than Write.
        # It floats INSIDE the table, on the empty row under the last one and
        # in the Command column - where the next waypoint is about to appear.
        # Its position is read off the table rather than hard-coded, so it
        # follows the cells: down as rows are added, sideways if a column is
        # added or resized, and with the content when the table scrolls.
        self.add_wp_btn = self._glyph_button(
            "\u002b", "Add a waypoint to the end of the mission", HIT_GOLD)
        self.add_wp_btn.setParent(self.wp_table.viewport())
        self.add_wp_btn.clicked.connect(
            lambda _checked=False: self.append_waypoint())
        self.wp_table.viewportChanged.connect(self._place_add_button)
        self._place_add_button()

        self.status_label = QLabel("No waypoints yet")
        self.status_label.setStyleSheet(
            f"color: {TEXT_MUTED}; font-size: 10px; border: none;")
        dock.addWidget(self.status_label)

        self._update_mission_length()

        self.panel_handle = PanelHandle(self.central)
        self.panel_handle.toggled.connect(self.toggle_waypoint_panel)
        self.panel_handle.dragStarted.connect(self._begin_panel_resize)
        self.panel_handle.dragMoved.connect(self._resize_panel_by)
        self._place_panel()

        self.click_poll_timer = QTimer(self)
        self.click_poll_timer.timeout.connect(self._poll_map_click)
        # Started/stopped by showEvent/hideEvent below. Closing this window
        # hides it rather than destroying it, so without this the planner
        # would keep querying the web view 2.5 times a second forever - for
        # clicks that cannot happen, on the flight-critical machine.

    # ----- the collapsing mission list -----------------------------------
    # How tall the mission list opens: its toolbar plus about six rows. The
    # side panel it replaces was 790 px WIDE and took that out of the map for
    # its whole height; this takes a slice off the bottom instead, which is
    # where Mission Planner puts the grid.
    PANEL_H = 250
    PANEL_MIN_H = 110           # the toolbar and one row of the grid
    MAP_KEEP_H = 160            # map that must stay visible above the list

    def _begin_panel_resize(self):
        """Remember the height the drag started from."""
        self._resize_from = self.panel_h

    def _resize_panel_by(self, travel):
        """Pointer travel while dragging the handle. The list sits along the
        bottom, so dragging UP makes it taller."""
        self.panel_h = self._clamp_panel_h(self._resize_from - travel)
        self._place_panel()

    def _clamp_panel_h(self, want):
        """Keep the list usable, and keep a working map above it."""
        room = (self.central.height() - PANEL_HANDLE_W - self.MAP_KEEP_H
                - self.home_bar.height())
        return int(max(self.PANEL_MIN_H,
                       min(want, max(self.PANEL_MIN_H, room))))

    def _place_panel(self):
        """Map edge to edge, home along the top, the mission list along the
        bottom - Mission Planner's arrangement. Both lie OVER the map, so
        showing, hiding or resizing the list never moves the view under it."""
        w, h = self.central.width(), self.central.height()
        if w <= 0 or h <= 0:
            return
        self.map_view.setGeometry(0, 0, w, h)
        self.map_view.lower()

        bar_h = self.home_bar.sizeHint().height()
        self.home_bar.setGeometry(0, 0, w, bar_h)
        self.home_bar.raise_()

        panel_h = self._clamp_panel_h(self.panel_h)
        if self.wp_panel.isVisible():
            self.wp_panel.setGeometry(0, h - panel_h, w, panel_h)
            self.panel_handle.setGeometry(
                0, h - panel_h - PANEL_HANDLE_W, w, PANEL_HANDLE_W)
        else:
            self.panel_handle.setGeometry(
                0, h - PANEL_HANDLE_W, w, PANEL_HANDLE_W)
        self.wp_panel.raise_()
        self.panel_handle.raise_()
        self._set_map_chrome_inset(
            h - self.panel_handle.y() if self.wp_panel.isVisible()
            else PANEL_HANDLE_W)

    def _set_map_chrome_inset(self, bottom):
        """Tell the map how much of its bottom edge the chrome covers.

        SAVE, SAT and zoom are all pinned to the map's bottom-right corner,
        which is exactly where the mission list lies - without this they end
        up underneath it and cannot be clicked at all. Sent as a CSS variable
        rather than baked into the stylesheet because the list's height is
        the operator's to drag."""
        if not self.map_ready:
            return                  # _on_map_loaded sets it once the map is up
        self.map_view.page().runJavaScript(
            "document.documentElement.style.setProperty("
            "'--chrome-bottom', '%dpx');" % (int(bottom) + 10))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._place_panel()

    def toggle_waypoint_panel(self):
        self.set_waypoint_panel_visible(not self.wp_panel.isVisible())

    def set_waypoint_panel_visible(self, visible):
        """Show or hide the panel. The map underneath is untouched either
        way - it is already the full width of the window."""
        self.wp_panel.setVisible(bool(visible))
        self.panel_handle.set_collapsed(not visible)
        self._place_panel()

    # ----- window lifecycle ----------------------------------------------
    def showEvent(self, event):
        super().showEvent(event)
        self._place_panel()
        self.click_poll_timer.start(400)
        # Heading is pushed only when it CHANGES by a couple of degrees, so a
        # window opened between two pushes would otherwise sit at 0 until the
        # aircraft next turns. Pull the current state on open.
        self.sync_live_state()
        _refresh_main_tabs(self.main_app)

    def sync_live_state(self):
        """Re-apply drone position, heading and home marker from the main
        window. Safe to call repeatedly; used on open and after a map reload,
        both of which start the map with a blank marker layer."""
        if not self.map_ready:
            return
        main = getattr(self, "main_app", None)
        if main is None:
            return
        if hasattr(main, "map_glyph_drawn"):
            self.set_drone_glyph(main.map_glyph_drawn())
        elif hasattr(main, "map_glyph"):
            self.set_drone_glyph(main.map_glyph())
        if main.drone_lat is not None and main.drone_lon is not None:
            self.update_drone_position(main.drone_lat, main.drone_lon,
                                       main.drone_heading)
        elif main.drone_heading is not None:
            self.set_drone_heading(main.drone_heading)
        if self.home is not None:
            self.map_view.page().runJavaScript(
                f"setHomeMarker({self.home['lat']}, {self.home['lon']});")

    def hideEvent(self, event):
        self.click_poll_timer.stop()
        super().hideEvent(event)
        _refresh_main_tabs(self.main_app)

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

    def _combo_style(self):
        """Sits inside a table row, so it is tighter than the main window's
        copy - the larger font and padding there would push the row height
        past the plain cells beside it."""
        return (
            f"QComboBox {{ background-color: {PANEL}; color: {TEXT};"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 3px;"
            f" padding: 1px 4px; font-size: 11px; }}"
            f"QComboBox QAbstractItemView {{ background-color: {PANEL}; color: {TEXT};"
            f" selection-background-color: {HIT_RED}; selection-color: white;"
            f" border: 1px solid {PANEL_EDGE}; outline: none; }}"
        )

    def _table_style(self):
        return (
            f"QTableWidget {{ background-color: {PANEL}; color: {TEXT}; border: 1px solid {PANEL_EDGE};"
            f" gridline-color: {PANEL_EDGE}; font-size: 11px; }}"
            f"QHeaderView::section {{ background-color: #17140F; color: {HIT_GOLD}; border: none;"
            f" padding: 4px 3px; font-size: 10px; font-weight: bold; }}"
            # Selecting used to tint one cell; it now fills the whole row,
            # because a row is what gets dragged. Full-strength HIT_RED across
            # six columns drowns the muted "-" cells and the drawn trash icon,
            # so the selected row gets a dark wash of the same hue and keeps
            # its own text colours.
            f"QTableWidget::item:selected {{ background-color: #4A1C1A;"
            f" color: {TEXT}; }}"
            f"QTableWidget {{ selection-background-color: #4A1C1A; }}"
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
        if ok:
            # _place_panel ran long before there was a page to tell.
            self._place_panel()
            bar = getattr(self, "swarm_bar", None)
            if bar is not None:
                bar.on_map_loaded()
        if ok and self.waypoints:
            self._redraw_markers()
        # if the drone position was known before the map loaded, draw and
        # center on it now (once), matching the Data map
        if ok:
            main = getattr(self, "main_app", None)
            self.sync_live_state()
            main = getattr(self, "main_app", None)
            if main is not None and getattr(main, "drone_lat", None) is not None:
                if not self._centered_on_drone and not self.waypoints:
                    self.center_on_drone(main.drone_lat, main.drone_lon)

    def center_on_drone(self, lat, lon):
        """Center the plan map on the drone once (first fix). After that the
        operator can pan freely to plan."""
        if self.map_ready and not self._centered_on_drone and not self.waypoints:
            self._centered_on_drone = True
            self.map_view.page().runJavaScript(f"recenter({lat}, {lon});")

    def update_drone_position(self, lat, lon, heading=None):
        """Move the live drone marker on the plan map, so the aircraft's
        location and heading show on both the Data and Plan screens."""
        if self.map_ready:
            hdg = "null" if heading is None else f"{float(heading):.1f}"
            self.map_view.page().runJavaScript(
                f"updateDrone({lat}, {lon}, {hdg});")

    def set_drone_heading(self, heading):
        """Rotate the marker without moving it - the aircraft can yaw while
        holding position, and ATTITUDE arrives far more often than GPS."""
        if self.map_ready:
            self.map_view.page().runJavaScript(
                f"setDroneHeading({float(heading):.1f});")

    def set_drone_glyph(self, glyph):
        """Draw the aircraft as the VTOL or the Copter (the main window's
        interface selector calls this)."""
        if self.map_ready:
            self.map_view.page().runJavaScript(f"setDroneGlyph('{glyph}');")

    # ----- home position ---------------------------------------------------
    def show_home(self, lat, lon, alt, source="vehicle"):
        """Display a home position and drop the marker. `source` says where it
        came from, because an operator must never confuse a home the VEHICLE
        reported with one that is only typed into this screen."""
        self.home = {"lat": round(float(lat), 7),
                     "lon": round(float(lon), 7),
                     "alt": round(float(alt), 2)}
        self.home_lat_edit.setText(f"{self.home['lat']:.7f}")
        self.home_lon_edit.setText(f"{self.home['lon']:.7f}")
        self.home_alt_edit.setText(f"{self.home['alt']:.2f}")
        # setText leaves the cursor at the end, so a coordinate that is at
        # all wider than the field scrolls its FIRST characters out of
        # sight: home 33.6749999 / 72.9500002 reads as "3.6749999" /
        # "2.9500002". Wrong by a degree, and silently.
        for e in (self.home_lat_edit, self.home_lon_edit,
                  self.home_alt_edit):
            e.setCursorPosition(0)
        if source == "vehicle":
            self.home_source_label.setText("from vehicle")
            self.home_source_label.setStyleSheet(
                "color: #37C871; font-size: 9px; border: none;")
        else:
            self.home_source_label.setText(f"{source} (not sent)")
            self.home_source_label.setStyleSheet(
                f"color: {HIT_GOLD}; font-size: 9px; border: none;")
        # The altitude tooltips quote home's AMSL figure, so a new home
        # makes every one of them stale.
        if self.waypoints:
            self._table_updating = True
            self.wp_table.blockSignals(True)
            try:
                for row, wp in enumerate(self.waypoints):
                    self._set_alt_cell(row, wp)
            finally:
                self.wp_table.blockSignals(False)
                self._table_updating = False
        # Home is the start of the first leg, so moving it changes the total.
        self._update_mission_length()
        if self.map_ready:
            self.map_view.page().runJavaScript(
                f"setHomeMarker({self.home['lat']}, {self.home['lon']});")

    def toggle_home_pick(self):
        """Arm a one-shot map click that proposes a home position instead of
        adding a waypoint."""
        self._home_pick_mode = not self._home_pick_mode
        if self._home_pick_mode:
            self.home_pick_btn.setText("Click Map...")
            self.status_label.setText(
                "Click the map to place home (click this button again to cancel)")
        else:
            self.home_pick_btn.setText("Pick")
            self.status_label.setText("Home pick cancelled")

    def home_from_drone(self):
        """Propose the vehicle's current fix as home - usually what an
        operator means by 'home is where we are standing'."""
        main = self.main_app
        if main.drone_lat is None or main.drone_lon is None:
            self.status_label.setText("No GPS fix yet - cannot use the drone position")
            return
        if main.drone_alt_amsl is None:
            self.status_label.setText(
                "No AMSL altitude from the vehicle yet - waiting for GPS altitude")
            return
        self.show_home(main.drone_lat, main.drone_lon, main.drone_alt_amsl,
                       source="drone position")

    def send_home_to_vehicle(self):
        main = self.main_app
        try:
            lat = float(self.home_lat_edit.text())
            lon = float(self.home_lon_edit.text())
            alt = float(self.home_alt_edit.text())
        except ValueError:
            self.status_label.setText("Home latitude, longitude and altitude must all be numbers")
            return
        if not (-90.0 <= lat <= 90.0) or not (-180.0 <= lon <= 180.0):
            self.status_label.setText("Home coordinates are out of range")
            return
        if main.mav_thread is None:
            self.status_label.setText("Not connected - cannot set home")
            return

        # Home is what RTL and failsafe fly to. Moving it is a safety-relevant
        # action, so it is confirmed - loudly if the vehicle is armed.
        msg = (f"Set home to:\n\n  {lat:.7f}, {lon:.7f}\n  {alt:.2f} m above sea level (AMSL)\n\n"
               "Return-to-launch and failsafe will fly here.")
        if main.armed:
            msg = "THE VEHICLE IS ARMED.\n\n" + msg
            reply = QMessageBox.warning(
                self, "Confirm Set Home", msg,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
        else:
            reply = QMessageBox.question(
                self, "Confirm Set Home", msg,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
        if reply != QMessageBox.StandardButton.Yes:
            return

        # queue_set_home is an optional backend capability; say so plainly
        # rather than silently doing nothing.
        if not hasattr(main.mav_thread, "queue_set_home"):
            note = ("This build's mavlink_thread has no queue_set_home() - "
                    "home was NOT sent to the vehicle. See the note in "
                    "send_home_to_vehicle().")
            self.status_label.setText(note)
            main.log_message(note, "error")
            return
        main.mav_thread.queue_set_home(lat, lon, alt)
        self.show_home(lat, lon, alt, source="sent, awaiting confirmation")
        self.status_label.setText("Set-home command sent to the vehicle")
        main.log_message(f"Set home requested: {lat:.7f}, {lon:.7f}, {alt:.2f} m", "warning")

    def _swarm_drone(self):
        """The swarm drone being planned, or None for the header vehicle."""
        bar = getattr(self, "swarm_bar", None)
        return bar.active if bar is not None else None

    def _sync_to_data_map(self):
        """Mirror the current mission waypoints onto the main Data map, so
        the same waypoints show on both screens."""
        if self._swarm_drone() is not None:
            return          # the Data map shows the header vehicle's mission
        main = getattr(self, "main_app", None)
        if main is not None:
            main.show_mission_waypoints(self.waypoints)

    def _poll_map_click(self):
        if not self.map_ready or not self.isVisible():
            return
        self.map_view.page().runJavaScript("getPlanEvents();", self._handle_plan_events)
        self.map_view.page().runJavaScript(
            "getDownloadRequest();", self._handle_download_request)

    def _handle_download_request(self, result_json):
        """The Plan map carries the same SAVE control as the Data map. The
        main window owns the download, so there is only ever one running."""
        if not result_json:
            return
        try:
            data = json.loads(result_json)
        except (TypeError, ValueError):
            return
        seq = data.get("seq", 0)
        if seq <= 0 or seq == getattr(self, "_last_dl_seq", 0):
            return
        self._last_dl_seq = seq
        main = getattr(self, "main_app", None)
        if main is not None:
            main.start_area_download(data.get("bounds"))

    def _handle_plan_events(self, result_json):
        if not result_json:
            return
        try:
            data = json.loads(result_json)
        except (TypeError, ValueError):
            return
        # new map click -> add a waypoint
        if data.get("clickSeq", 0) != self._last_click_seq and data.get("clickSeq", 0) > 0:
            self._last_click_seq = data["clickSeq"]
            if self._home_pick_mode:
                # one-shot: consume the click for home, do NOT also drop a WP
                self._home_pick_mode = False
                self.home_pick_btn.setText("Pick")
                try:
                    alt = float(self.home_alt_edit.text())
                except ValueError:
                    alt = (self.main_app.drone_alt
                           if self.main_app.drone_alt is not None else 0.0)
                self.show_home(data["clickLat"], data["clickLon"], alt,
                               source="picked on map")
                self.status_label.setText(
                    "Home proposed - press Set Home on Vehicle to apply it")
            elif self._swarm_drone() is not None:
                self.add_waypoint(data["clickLat"], data["clickLon"],
                                  alt=self.swarm_bar.default_alt())
            else:
                self.add_waypoint(data["clickLat"], data["clickLon"])
        # waypoint dragged -> update its coordinates (marker already moved)
        if data.get("dragSeq", 0) != self._last_drag_seq and data.get("dragSeq", 0) > 0:
            self._last_drag_seq = data["dragSeq"]
            self._on_waypoint_dragged(data["dragIndex"], data["dragLat"], data["dragLon"])
        # right-click delete -> remove that waypoint
        if data.get("delSeq", 0) != self._last_del_seq and data.get("delSeq", 0) > 0:
            self._last_del_seq = data["delSeq"]
            self.delete_waypoint(data["delIndex"])

    def _on_waypoint_dragged(self, index, lat, lon):
        if 0 <= index < len(self.waypoints):
            self.waypoints[index]["lat"] = round(lat, 6)
            self.waypoints[index]["lon"] = round(lon, 6)
            self._refresh_wp_table()
            self.status_label.setText(f"Waypoint {index + 1} moved (Write to apply)")

    def delete_waypoint(self, index):
        """Discard one waypoint from the plan. The vehicle's own mission is
        untouched until Write, which is why this does not confirm - the same
        as the map's right-click delete, and as Mission Planner."""
        if not (0 <= index < len(self.waypoints)):
            return
        gone = self.waypoints.pop(index)
        self._refresh_wp_table()
        self._redraw_markers()
        # Name what went, so a mis-click on a 30-row plan is visible rather
        # than just a row count that ticked down.
        self.status_label.setText(
            f"Deleted {index + 1} {plan_command_label(gone['command'])} - "
            f"{len(self.waypoints)} left (Write to apply)")

    def append_waypoint(self):
        """The + button under the command list: one more waypoint on the end.

        It reuses the insert placement, so a plan grown from the button walks
        outward from the last point instead of stacking every new waypoint on
        the same spot. An empty plan has nothing to walk from, so it starts at
        home or the vehicle's fix - and says so rather than guessing if it has
        neither."""
        if self.waypoints:
            before = len(self.waypoints)
            self.insert_waypoint_below(before - 1)
            if len(self.waypoints) > before:
                # insert_waypoint_below reports an insertion; from this button
                # it is an append, and the operator should read it as one.
                self.status_label.setText(
                    f"Added waypoint {len(self.waypoints)} - drag its marker "
                    f"to place it (Write to apply)")
            return
        main = getattr(self, "main_app", None)
        drone = self._swarm_drone()
        spot = self.swarm_bar.homes().get(drone) if drone is not None else None
        if spot is not None:
            # A swarm drone's plan starts at that drone, on its height layer.
            self.add_waypoint(spot[0], spot[1], alt=self.swarm_bar.default_alt())
            self.wp_table.selectRow(0)
            self.status_label.setText(
                f"First waypoint added at drone {drone} - drag its marker "
                "to place it (Write to apply)")
            return
        if self.home is not None:
            lat, lon = self.home["lat"], self.home["lon"]
        elif main is not None and getattr(main, "drone_lat", None) is not None:
            lat, lon = main.drone_lat, main.drone_lon
        else:
            self.status_label.setText(
                "No home or GPS fix yet - click the map to place the first "
                "waypoint")
            return
        self.add_waypoint(lat, lon)
        self.wp_table.selectRow(0)
        self.status_label.setText(
            "First waypoint added - drag its marker to place it "
            "(Write to apply)")

    def insert_waypoint_below(self, row):
        """Add a waypoint between this row and the next.

        It lands at the midpoint of the leg it splits, so an inserted point
        sits on the path it was inserted into instead of somewhere the
        operator has to hunt for. With no leg to halve it goes a short way on
        from the nearest waypoint that has a position, and if the plan holds
        no position at all there is nowhere honest to put it - saying so beats
        inventing a coordinate."""
        n = len(self.waypoints)
        if not (0 <= row < n):
            return
        prev = next((self.waypoints[i] for i in range(row, -1, -1)
                     if waypoint_has_position(self.waypoints[i])), None)
        nxt = next((self.waypoints[i] for i in range(row + 1, n)
                    if waypoint_has_position(self.waypoints[i])), None)
        if prev is not None and nxt is not None:
            lat = (prev["lat"] + nxt["lat"]) / 2.0
            lon = (prev["lon"] + nxt["lon"]) / 2.0
            alt = (float(prev["alt"]) + float(nxt["alt"])) / 2.0
        elif prev is not None or nxt is not None:
            near = prev if prev is not None else nxt
            # ~55 m north: far enough to grab and drag, close enough to see.
            lat, lon = near["lat"] + 0.0005, near["lon"]
            alt = float(near["alt"])
        elif self.home is not None:
            lat, lon, alt = self.home["lat"], self.home["lon"], 20.0
        else:
            main = getattr(self, "main_app", None)
            if main is not None and getattr(main, "drone_lat", None) is not None:
                lat, lon, alt = main.drone_lat, main.drone_lon, 20.0
            else:
                self.status_label.setText(
                    "Nothing to place a waypoint near - click the map to add "
                    "the first one")
                return

        self.waypoints.insert(row + 1, {
            "lat": round(lat, 6), "lon": round(lon, 6), "alt": round(alt, 1),
            "command": MAV_CMD_NAV_WAYPOINT,
            "frame": MAV_FRAME_GLOBAL_RELATIVE_ALT,
            "param1": 0.0, "param2": 0.0, "param3": 0.0, "param4": 0.0})
        self._refresh_wp_table()
        self._redraw_markers()
        self.wp_table.selectRow(row + 1)
        self.status_label.setText(
            f"Waypoint inserted at {row + 2} - drag its marker to place it "
            f"({len(self.waypoints)} total, Write to apply)")

    def _move_waypoint(self, src, dest):
        """A row was dragged. `dest` is the insertion point measured against
        the list as it stands, BEFORE the dragged row is taken out of it."""
        n = len(self.waypoints)
        if not (0 <= src < n):
            return
        dest = max(0, min(int(dest), n))
        if dest in (src, src + 1):
            return                      # dropped back where it started
        wp = self.waypoints.pop(src)
        if dest > src:
            dest -= 1                   # the pop shifted everything after src
        self.waypoints.insert(dest, wp)
        self._refresh_wp_table()
        self._redraw_markers()
        self.wp_table.selectRow(dest)
        self.status_label.setText(
            f"{plan_command_label(wp['command'])} moved from {src + 1} to "
            f"{dest + 1} - the mission flies in this order (Write to apply)")

    def _redraw_markers(self):
        """Rebuild all markers from self.waypoints so numbering stays correct
        after a delete/reorder or a command change.

        The marker's number is the TABLE ROW, not a running count of the
        markers drawn: rows whose command carries no position are skipped, and
        a renumbering that closed the gaps would label marker 4 as 3 while the
        operator's table says 4."""
        if not self.map_ready:
            return
        self.map_view.page().runJavaScript("clearWaypointMarkers();")
        for idx, wp in enumerate(self.waypoints, start=1):
            if not waypoint_drawn(wp):
                continue
            self.map_view.page().runJavaScript(
                f"addWaypointMarker({idx}, {wp['lat']}, {wp['lon']});")

    # ----- waypoint list management ------------------------------------------
    def add_waypoint(self, lat, lon, alt=20.0):
        """A click on the map adds a plain nav waypoint - the operator then
        picks any other command from the row's Command dropdown. The command,
        frame and params are stored explicitly rather than left to defaults
        further down, so what Write uploads is what the table shows."""
        self.waypoints.append({
            "lat": lat, "lon": lon, "alt": alt,
            "command": MAV_CMD_NAV_WAYPOINT,
            "frame": MAV_FRAME_GLOBAL_RELATIVE_ALT,
            "param1": 0.0, "param2": 0.0, "param3": 0.0, "param4": 0.0})
        self._refresh_wp_table()
        if self.map_ready:
            idx = len(self.waypoints)
            self.map_view.page().runJavaScript(f"addWaypointMarker({idx}, {lat}, {lon});")
        self.status_label.setText(f"{len(self.waypoints)} waypoint(s)")

    def _refresh_wp_table(self):
        self._table_updating = True
        self.wp_table.blockSignals(True)
        try:
            self.wp_table.setRowCount(len(self.waypoints))
            for i, wp in enumerate(self.waypoints):
                idx_item = QTableWidgetItem(str(i + 1))
                idx_item.setFlags(self.CELL_FLAGS)
                idx_item.setToolTip("Drag this row to reorder the mission")
                self.wp_table.setItem(i, self.COL_INDEX, idx_item)

                self.wp_table.setCellWidget(
                    i, self.COL_COMMAND, self._make_command_combo(i, wp))
                self._set_param_cells(i, wp)
                self._set_position_cells(i, wp)
                self._set_alt_cell(i, wp)

                self.wp_table.setCellWidget(
                    i, self.COL_DELETE,
                    self._row_button("Remove this waypoint",
                                     HIT_RED, self.delete_waypoint, i,
                                     glyph="\u2212"))
        finally:
            self.wp_table.blockSignals(False)
            self._table_updating = False
        self._update_param_headers()
        self._place_add_button()
        self._update_mission_length()

    def _update_mission_length(self):
        """Refresh the total-distance readout on the home row.

        Called from _refresh_wp_table, so every path that rebuilds the plan -
        a map click, the +, a delete, a drag reorder, Load, Read - updates it
        without having to remember to. The two paths that do NOT rebuild call
        it themselves: show_home, because moving home moves the first leg,
        and _on_wp_command_changed, because a row joining or leaving the
        flight path adds or removes a leg.
        """
        label = getattr(self, "mission_len_label", None)
        if label is None:
            return                      # still being built
        metres, legs, from_home = mission_length_m(self.waypoints, self.home)
        if not legs:
            label.setText("Mission  \u2013")
            label.setToolTip(
                "Total ground distance of the mission. It appears once the "
                "plan has two points to measure between - a home and one "
                "waypoint is enough.")
            return
        label.setText("Mission  %.2f km" % (metres / 1000.0))
        start = ("home" if from_home
                 else "waypoint 1 (home is not known yet, so the leg out to "
                      "it is not counted)")
        label.setToolTip(
            "%.2f km (%s m) over %d leg%s, measured from %s.\n\n"
            "Ground distance along the flight path: great-circle between "
            "consecutive items the aircraft flies to. Items with no position "
            "of their own - DO_ and CONDITION_ commands - add nothing. The "
            "return leg after the last waypoint is not included."
            % (metres / 1000.0, format(int(round(metres)), ","), legs,
               "" if legs == 1 else "s", start))

    def _place_add_button(self):
        """Park the + on the empty row beneath the last waypoint."""
        table, btn = self.wp_table, self.add_wp_btn
        if table._drop_slot is not None:
            btn.hide()          # a row is being dragged over this space
            return
        viewport = table.viewport()
        rows = table.rowCount()
        if rows:
            bottom = (table.rowViewportPosition(rows - 1)
                      + table.rowHeight(rows - 1))
        else:
            bottom = 0
        x = table.columnViewportPosition(self.COL_COMMAND) + 2
        y = bottom + 4
        # A full table would push it out of sight; keep it reachable at the
        # bottom edge instead, still under the Command column.
        y = min(y, max(0, viewport.height() - btn.height() - 4))
        btn.move(int(x), int(y))
        btn.raise_()
        btn.show()

    def _make_command_combo(self, row, wp):
        """The Command dropdown for one row. The current command is selected
        BEFORE the signal is connected, so building the table never looks like
        the operator changed a command."""
        combo = QComboBox()
        combo.setStyleSheet(self._combo_style())
        cmd = int(wp.get("command", MAV_CMD_NAV_WAYPOINT))
        for label, value in PLAN_COMMANDS:
            combo.addItem(label, value)
        pos = combo.findData(cmd)
        if pos < 0:
            # A mission read from the vehicle can hold a command this build
            # does not list. Show it by number rather than silently
            # re-labelling it as the first entry in the dropdown - picking
            # anything else then genuinely replaces it, which is the
            # operator's call to make knowingly.
            combo.addItem(plan_command_label(cmd), cmd)
            pos = combo.count() - 1
        combo.setCurrentIndex(pos)
        combo.currentIndexChanged.connect(
            functools.partial(self._on_wp_command_changed, row))
        return combo

    def _glyph_button(self, glyph, tip, colour):
        """A small square button carrying one character.

        The glyphs are U+2212 MINUS SIGN and U+002B PLUS SIGN, not hyphens and
        not emoji: both are drawn full-width and centred by every standard
        font, so the controls look the same on every machine."""
        btn = QPushButton(glyph)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.setToolTip(tip)
        btn.setFixedSize(22, 20)
        btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        # Hover tints rather than fills: a solid fill in the button's own
        # colour would swallow the glyph drawn in that same colour.
        rgb = ", ".join(str(int(colour.lstrip("#")[i:i + 2], 16))
                        for i in (0, 2, 4))
        btn.setStyleSheet(
            f"QPushButton {{ background-color: transparent; color: {colour};"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 3px;"
            f" font-size: 13px; font-weight: bold; padding: 0px; }}"
            f"QPushButton:hover {{ background-color: rgba({rgb}, 0.22);"
            f" border-color: {colour}; }}"
            f"QPushButton:pressed {{ background-color: rgba({rgb}, 0.40); }}"
        )
        return btn

    def _row_button(self, tip, colour, handler, row, glyph=""):
        """The small per-row button. The row is bound at build time, which is
        safe because every change to the list rebuilds the table, so a button
        never outlives the row index it was made for."""
        btn = self._glyph_button(glyph, tip, colour)
        # clicked() carries a checked flag; swallow it and keep the bound row.
        btn.clicked.connect(lambda _checked=False, r=row: handler(r))
        return btn

    def _set_alt_cell(self, row, wp):
        """Altitude above home, with the sea-level equivalent on hover.

        The operator plans in metres above the launch point, which is what
        goes up the link. But home itself is reported AMSL - 520 m at Taxila -
        so the two numbers on this screen are in different datums. Once a home
        altitude is known, the tooltip states both, which is the one place the
        arithmetic can be shown without cluttering the column."""
        item = QTableWidgetItem(str(wp["alt"]))
        item.setFlags(self.CELL_FLAGS | Qt.ItemFlag.ItemIsEditable)
        try:
            rel = float(wp["alt"])
        except (TypeError, ValueError):
            rel = None
        if rel is None:
            tip = "Altitude in metres above home"
        elif self.home is not None:
            tip = (f"{rel:g} m above home\n"
                   f"= {self.home['alt'] + rel:.1f} m AMSL "
                   f"(home is {self.home['alt']:.2f} m AMSL)")
        else:
            tip = (f"{rel:g} m above home - home altitude not known yet, "
                   "so the sea-level equivalent cannot be shown")
        item.setToolTip(tip)
        self.wp_table.setItem(row, self.COL_ALT, item)

    def _set_param_cells(self, row, wp):
        """param1..param4 for one row, named and enabled by its command.

        A parameter the command does not use shows "-" and cannot be edited,
        so its stored value is left exactly as loaded. That matters more than
        it sounds: type 25 under a WAYPOINT's Acc radius, change the row to
        VTOL_TAKEOFF, and that same param2 is a front transition heading."""
        cmd = int(wp.get("command", MAV_CMD_NAV_WAYPOINT))
        for i, col in enumerate(self.PARAM_COLS):
            name, desc = plan_param_spec(cmd)[i]
            if name is None:
                item = QTableWidgetItem("-")
                item.setFlags(self.CELL_FLAGS)
                item.setForeground(QColor(TEXT_MUTED))
                item.setToolTip(
                    f"{plan_command_label(cmd)} does not use param{i + 1} - "
                    "the stored value is left as loaded")
            else:
                item = QTableWidgetItem(
                    f"{float(wp.get('param%d' % (i + 1), 0) or 0):g}")
                item.setFlags(self.CELL_FLAGS | Qt.ItemFlag.ItemIsEditable)
                item.setToolTip(f"param{i + 1} \u2013 {name}\n\n{desc}")
            self.wp_table.setItem(row, col, item)

    def _update_param_headers(self, row=None):
        """Rename P1..P4 to the parameters of the row being worked on.

        The row is read from the table's own selection rather than a
        remembered index: a rebuild or a delete can leave a cached row
        pointing at a different waypoint, and headers naming the wrong row's
        parameters are worse than the generic P1..P4."""
        if row is None:
            selected = self.wp_table.selectionModel().selectedRows()
            row = selected[0].row() if selected else None
        cmd = None
        if row is not None and 0 <= row < len(self.waypoints):
            cmd = int(self.waypoints[row].get("command", MAV_CMD_NAV_WAYPOINT))
        spec = plan_param_spec(cmd) if cmd is not None else [(None, None)] * 4
        for i, col in enumerate(self.PARAM_COLS):
            head = self.wp_table.horizontalHeaderItem(col)
            if head is None:
                continue
            name, desc = spec[i]
            if cmd is None:
                head.setText("P%d" % (i + 1))
                head.setToolTip(
                    "Mission item parameter %d. Select a row and this column "
                    "takes\nthe name that parameter has under that row's "
                    "command." % (i + 1))
            else:
                head.setText(name or "\u2013")
                head.setToolTip(
                    f"param{i + 1} of {plan_command_label(cmd)}"
                    + (f"\n\n{desc}" if desc else
                       "\n\nNot used by this command."))
        self._apply_param_focus(row)

    def _apply_param_focus(self, row):
        """Dim the parameter cells of every row the headers do NOT describe.

        There is one header row for a table whose rows can each carry a
        different command, so "Acc radius" over a takeoff row is naming the
        selected waypoint's param2, not that row's. Holding the other rows
        back visually says which values the headers are true of, without
        hiding numbers the operator still needs to read."""
        table = self.wp_table
        # setForeground counts as an item change; without this the edit
        # handler would re-parse every cell each time a row is selected.
        blocked = table.blockSignals(True)
        was_updating = self._table_updating
        self._table_updating = True
        try:
            for r in range(table.rowCount()):
                lit = row is None or r == row
                for col in self.PARAM_COLS:
                    item = table.item(r, col)
                    if item is None:
                        continue
                    dead = item.text() == "-"
                    item.setForeground(QColor(
                        TEXT_MUTED if (dead or not lit) else TEXT))
        finally:
            self._table_updating = was_updating
            table.blockSignals(blocked)

    def _set_position_cells(self, row, wp):
        """Lat/lon, blanked for commands that carry no position."""
        if waypoint_has_position(wp):
            lat_text, lon_text = f"{wp['lat']:.6f}", f"{wp['lon']:.6f}"
            tip = ""
        else:
            lat_text = lon_text = "-"
            tip = (f"{plan_command_label(int(wp.get('command', 0)))} runs "
                   "wherever the aircraft is - it has no position")
        for col, text in ((self.COL_LAT, lat_text), (self.COL_LON, lon_text)):
            item = QTableWidgetItem(text)
            item.setFlags(self.CELL_FLAGS)
            if tip:
                item.setToolTip(tip)
                item.setForeground(QColor(TEXT_MUTED))
            self.wp_table.setItem(row, col, item)

    def _on_wp_command_changed(self, row, combo_index):
        """Operator picked a command. Only this row's cells and the map are
        touched - rebuilding the whole table here would destroy the combo box
        that is still emitting this signal."""
        if self._table_updating or not (0 <= row < len(self.waypoints)):
            return
        combo = self.wp_table.cellWidget(row, self.COL_COMMAND)
        if combo is None:
            return
        cmd = combo.itemData(combo_index)
        if cmd is None:
            return
        wp = self.waypoints[row]
        was_drawn = waypoint_drawn(wp)
        wp["command"] = int(cmd)

        self._table_updating = True
        self.wp_table.blockSignals(True)
        try:
            self._set_param_cells(row, wp)
            self._set_position_cells(row, wp)
        finally:
            self.wp_table.blockSignals(False)
            self._table_updating = False

        # This row's parameters now mean something else. Make it the current
        # row and rename the columns for it: headers that describe a row the
        # operator is not looking at are how a number ends up typed into the
        # wrong parameter. selectRow is a no-op when the row is already
        # current, so the headers are set explicitly as well.
        self.wp_table.selectRow(row)
        self._update_param_headers(row)

        # A command that joined or left the flight path changes what belongs
        # on the map, so the markers and the path line are rebuilt - and the
        # total distance with them. This handler deliberately does not
        # rebuild the table, so neither happens on its own here.
        if was_drawn != waypoint_drawn(wp):
            self._redraw_markers()
            self._update_mission_length()
        # Say what a takeoff will really do here. The aircraft climbs where it
        # stands - Write adds a waypoint at this marker so the position is
        # still flown, instead of being skipped for the next one.
        extra = ""
        if int(cmd) in TAKEOFF_CMDS and waypoint_has_position(wp):
            extra = (" - climbs on the spot, so Write adds a waypoint here "
                     "to keep this leg")
        self.status_label.setText(
            f"Waypoint {row + 1} set to {plan_command_label(cmd)}{extra} "
            "(Write to apply)")

    def _on_wp_table_edited(self, item):
        if self._table_updating:
            return
        row, col = item.row(), item.column()
        if not (0 <= row < len(self.waypoints)):
            return
        if col == self.COL_ALT:
            try:
                self.waypoints[row]["alt"] = float(item.text())
            except ValueError:
                pass
        elif col in self.PARAM_COLS:
            key = "param%d" % (self.PARAM_COLS.index(col) + 1)
            try:
                self.waypoints[row][key] = float(item.text())
            except ValueError:
                # Put the stored value back rather than leave the cell
                # showing a number the mission does not actually carry.
                self._table_updating = True
                self.wp_table.blockSignals(True)
                try:
                    self._set_param_cells(row, self.waypoints[row])
                finally:
                    self.wp_table.blockSignals(False)
                    self._table_updating = False

    def _on_wp_selected(self):
        rows = self.wp_table.selectionModel().selectedRows()
        if rows:
            self._selected_row = rows[0].row()
            # The four param columns belong to whichever row is in hand.
            self._update_param_headers(self._selected_row)

    def clear_waypoints(self):
        """Empty the plan on THIS screen only. The mission already written to
        the flight controller is untouched, so it keeps flying in AUTO and
        keeps showing on the Data map - use Clear on Vehicle for that."""
        had_any = bool(self.waypoints)
        self.waypoints = []
        self._refresh_wp_table()
        if self.map_ready:
            self.map_view.page().runJavaScript("clearWaypointMarkers();")
        self.status_label.setText(
            "Plan cleared here - the vehicle still holds its mission "
            "(use Clear on Vehicle)" if had_any else "No waypoints yet")

    def clear_mission_on_vehicle(self):
        """Erase the mission stored on the flight controller, then drop it
        from both maps. This is what removes the waypoints from the Data
        screen: that map mirrors the mission the VEHICLE holds, not the plan
        being edited here."""
        if self._swarm_drone() is not None:
            self.swarm_bar.clear_active()
            return
        mav_thread = self.main_app.mav_thread
        if mav_thread is None:
            self.status_label.setText("Not connected - cannot clear the vehicle mission")
            return
        if not hasattr(mav_thread, "queue_mission_clear"):
            self.status_label.setText(
                "This backend build cannot clear the vehicle mission")
            return
        reply = QMessageBox.question(
            self, "Confirm Clear on Vehicle",
            "Erase the mission stored on the vehicle?\n\n"
            "The flight controller will have NO mission left to fly in AUTO. "
            "This cannot be undone - Write the mission again to restore it.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        )
        if reply != QMessageBox.StandardButton.Yes:
            return
        mav_thread.queue_mission_clear()
        self.status_label.setText("Clearing mission on vehicle...")

    def on_mission_cleared(self, accepted):
        """Vehicle answered the erase. Only wipe the maps if it ACCEPTED -
        a rejected clear leaves the mission on board, and a blank map would
        be a lie about what the aircraft would fly."""
        if accepted and self._swarm_drone() is not None:
            self.swarm_bar._vehicle_wps = []
            self.main_app.show_mission_waypoints([])
            return
        if not accepted:
            self.status_label.setText(
                "Vehicle did NOT clear its mission - it still holds the old one")
            return
        self.waypoints = []
        self._refresh_wp_table()
        if self.map_ready:
            self.map_view.page().runJavaScript("clearWaypointMarkers();")
        self._sync_to_data_map()        # empties the Data map too
        self.status_label.setText("Mission cleared on vehicle and on both maps")

    # ----- Read / Write mission to the vehicle -------------------------------
    def write_mission(self):
        if self._swarm_drone() is not None:
            self.swarm_bar.write_active()       # through the Swarm link
            return
        mav_thread = self.main_app.mav_thread
        if mav_thread is None:
            self.status_label.setText("Not connected - cannot write")
            return
        if not self.waypoints:
            self.status_label.setText("Add at least one waypoint first")
            return
        # A TAKEOFF item only climbs: ArduPilot ignores its lat/lon, so a
        # takeoff placed on waypoint 1 would fly the aircraft from home
        # straight to waypoint 2. The engine adds the missing leg on upload;
        # run the SAME expansion here just to count it, so the confirmation
        # names the list that actually goes up rather than the plan before it.
        to_upload = expand_takeoff_legs(self.waypoints)
        added = len(to_upload) - len(self.waypoints)
        # One line, not a lecture. An operator reads this with a hand on the
        # aircraft; the reason a takeoff needs its own leg is on the Plan
        # status line when the command is picked, and in the user guide.
        note = ""
        if added:
            note = (f"\n\nIncludes {added} added under TAKEOFF, "
                    "so the takeoff point is flown.")
        reply = QMessageBox.question(
            self, "Confirm Write",
            f"Write {len(to_upload)} waypoint(s) to the vehicle?{note}\n\n"
            f"This replaces any mission currently on the vehicle.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        )
        if reply != QMessageBox.StandardButton.Yes:
            return
        mav_thread.queue_mission_upload(list(self.waypoints))
        self.status_label.setText("Writing...")
        # Waypoints appear on the Data map only once they are committed to
        # the vehicle with Write - not while being edited on the Plan map.
        self._sync_to_data_map()

    def read_mission(self):
        if self._swarm_drone() is not None:
            self.swarm_bar.read_active()
            return
        mav_thread = self.main_app.mav_thread
        if mav_thread is None:
            self.status_label.setText("Not connected - cannot read")
            return
        mav_thread.queue_mission_download()
        self.status_label.setText("Reading mission from vehicle...")

    def on_mission_status(self, text):
        self.status_label.setText(text)
        # The status line is inside the panel; if that is collapsed the
        # message would never be seen. The handle carries it instead.
        self.panel_handle.flag_unread(text)

    def on_mission_downloaded(self, waypoints):
        if self._swarm_drone() is not None:
            # The header vehicle's mission arrived while a swarm drone is on
            # screen: keep it for "This vehicle", do not overwrite the drone.
            self.swarm_bar._vehicle_wps = list(waypoints)
            self.status_label.setText(
                f"{len(waypoints)} waypoint(s) read from the header vehicle "
                "(select This vehicle to see them)")
            return
        self.waypoints = waypoints
        self._refresh_wp_table()
        self._redraw_markers()
        self._sync_to_data_map()
        self.status_label.setText(f"{len(waypoints)} waypoint(s) read from vehicle")

    # ----- Load / Save mission file ------------------------------------------
    def browse_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Choose mission file", "",
            "All mission files (*.json *.waypoints *.txt *.plan *.mission);;"
            "GCS mission (*.json);;"
            "Mission Planner waypoints (*.waypoints *.txt);;"
            "QGroundControl plan (*.plan);;"
            "All files (*)")
        if path:
            self.file_path_edit.setText(path)

    def load_mission_file(self):
        """Load a mission from disk in whichever of the three formats the
        operator actually has.

        Mission Planner writes QGC WPL 110 (.waypoints), QGroundControl
        writes .plan, and this GCS writes its own JSON. Only the last used to
        load, so a mission exported from the tool most operators plan in was
        simply rejected.

        Command / frame / param1-4 are carried through, not flattened to
        plain waypoints: a file whose first item is TAKEOFF and whose last is
        RTL has to reach the aircraft as TAKEOFF and RTL, or the vehicle
        flies something other than the plan that was reviewed."""
        path = self.file_path_edit.text().strip()
        if not path:
            self.status_label.setText("Enter or browse a file path first")
            return
        if not os.path.isfile(path):
            self.status_label.setText(f"No such file: {path}")
            return
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                text = f.read()
        except OSError as e:
            self.status_label.setText(f"Could not read file: {e}")
            return

        try:
            waypoints, fmt, skipped = self._parse_mission_text(text)
        except ValueError as e:
            self.status_label.setText(f"Could not load {os.path.basename(path)}: {e}")
            QMessageBox.warning(
                self, "Mission Not Loaded",
                f"{os.path.basename(path)} could not be read:\n\n{e}\n\n"
                "Supported formats:\n"
                "  - this GCS's own .json  [{\"lat\":..,\"lon\":..,\"alt\":..}, ...]\n"
                "  - Mission Planner .waypoints (QGC WPL 110)\n"
                "  - QGroundControl .plan")
            return

        if not waypoints:
            self.status_label.setText(
                f"{os.path.basename(path)} ({fmt}) holds no usable waypoints")
            return

        self.waypoints = waypoints
        self._refresh_wp_table()
        self._redraw_markers()
        if self.map_ready:
            self._fit_map_to_waypoints()
        msg = f"Loaded {len(self.waypoints)} waypoint(s) from {fmt} file"
        if skipped:
            msg += (f" - {len(skipped)} item(s) skipped: "
                    + ", ".join(skipped[:3])
                    + (" ..." if len(skipped) > 3 else ""))
        msg += " (Write to send them to the vehicle)"
        self.status_label.setText(msg)

    def _fit_map_to_waypoints(self):
        """Zoom the plan map to the mission just loaded - a file from another
        site otherwise lands off-screen and looks like it failed to load."""
        if not self.map_ready:
            return
        drawn = [w for w in self.waypoints if waypoint_drawn(w)]
        if not drawn:
            return
        lats = [w["lat"] for w in drawn]
        lons = [w["lon"] for w in drawn]
        self.map_view.page().runJavaScript(
            f"if (window.map) map.fitBounds(["
            f"[{min(lats)},{min(lons)}],[{max(lats)},{max(lons)}]],"
            f" {{padding:[40,40], maxZoom:17}});")

    # ----- mission file parsing --------------------------------------------
    @classmethod
    def _parse_mission_text(cls, text):
        """Sniff the format from the content, not the extension - operators
        rename these files. Returns (waypoints, format_name, skipped_notes)
        and raises ValueError with a readable reason."""
        stripped = text.lstrip()
        if stripped.startswith("QGC WPL"):
            return cls._parse_wpl(text)
        if stripped.startswith(("{", "[")):
            try:
                data = json.loads(text)
            except json.JSONDecodeError as e:
                raise ValueError(f"not valid JSON (line {e.lineno}): {e.msg}")
            if isinstance(data, dict):
                return cls._parse_qgc_plan(data)
            if isinstance(data, list):
                return cls._parse_native_json(data)
            raise ValueError("JSON must be a list of waypoints or a .plan object")
        raise ValueError("unrecognised format - expected JSON or 'QGC WPL 110'")

    @classmethod
    def _keep(cls, item, skipped, index_label):
        """Decide whether a loaded mission item can be represented here.

        This used to drop every item without a position, because the table had
        no way to show what an RTL or a DO_CHANGE_SPEED was and the map would
        have drawn it at 0,0 - a real place in the Gulf of Guinea, and exactly
        the sort of waypoint that must never reach an aircraft. The Command
        column now names them and the map skips them, so they are kept: a
        plan whose RTL was silently deleted on load is the more dangerous of
        the two failures, and it is the operator's own command coming back.

        A POSITIONAL command still has to have a usable position - one at 0,0
        or out of range is a broken item whatever the file claims."""
        cmd = int(item.get("command", MAV_CMD_NAV_WAYPOINT))
        lat, lon = float(item["lat"]), float(item["lon"])
        if cmd not in PLAN_POSITIONAL_CMDS:
            return True
        if lat == 0 and lon == 0:
            skipped.append(f"#{index_label} {plan_command_label(cmd)} at 0,0")
            return False
        if not (-90 <= lat <= 90) or not (-180 <= lon <= 180):
            skipped.append(f"#{index_label} out of range ({lat},{lon})")
            return False
        return True

    @classmethod
    def _parse_wpl(cls, text):
        """Mission Planner / QGC WPL 110: tab-separated, one item per line,
        seq 0 is home. Columns:
        seq, current, frame, command, p1, p2, p3, p4, lat, lon, alt, autocont
        """
        waypoints, skipped = [], []
        lines = [l for l in text.splitlines() if l.strip()]
        for line in lines[1:]:                       # [0] is the QGC WPL header
            f = line.split("\t") if "\t" in line else line.split()
            if len(f) < 11:
                skipped.append(f"short line '{line.strip()[:20]}'")
                continue
            try:
                seq = int(float(f[0]))
                item = {"frame": int(float(f[2])), "command": int(float(f[3])),
                        "param1": float(f[4]), "param2": float(f[5]),
                        "param3": float(f[6]), "param4": float(f[7]),
                        "lat": float(f[8]), "lon": float(f[9]),
                        "alt": float(f[10])}
            except ValueError:
                skipped.append(f"unparseable line '{line.strip()[:20]}'")
                continue
            if seq == 0:
                continue      # home; the uploader supplies its own home item
            if cls._keep(item, skipped, seq):
                waypoints.append(item)
        if not waypoints and not skipped:
            raise ValueError("no mission items found after the QGC WPL header")
        return waypoints, "Mission Planner (QGC WPL)", skipped

    @classmethod
    def _parse_qgc_plan(cls, data):
        """QGroundControl .plan. Mission items carry
        params = [p1, p2, p3, p4, lat, lon, alt] (p4 may be null)."""
        mission = data.get("mission")
        if not isinstance(mission, dict):
            raise ValueError("not a QGroundControl plan (no 'mission' section)")
        items = mission.get("items") or []
        waypoints, skipped = [], []
        for i, it in enumerate(items, start=1):
            if it.get("type") == "ComplexItem" or "params" not in it:
                skipped.append(f"#{i} {it.get('complexItemType', it.get('type', 'item'))}")
                continue
            p = list(it.get("params") or [])
            if len(p) < 7:
                skipped.append(f"#{i} malformed params")
                continue
            p = [0.0 if v is None else v for v in p]
            item = {"command": int(it.get("command", 16)),
                    "frame": int(it.get("frame", 3)),
                    "param1": float(p[0]), "param2": float(p[1]),
                    "param3": float(p[2]), "param4": float(p[3]),
                    "lat": float(p[4]), "lon": float(p[5]), "alt": float(p[6])}
            if cls._keep(item, skipped, i):
                waypoints.append(item)
        return waypoints, "QGroundControl plan", skipped

    @classmethod
    def _parse_native_json(cls, data):
        """This GCS's own format: a list of {lat, lon, alt}, optionally with
        command / frame / param1-4 when it came from a richer source."""
        waypoints, skipped = [], []
        for i, wp in enumerate(data, start=1):
            if not isinstance(wp, dict):
                skipped.append(f"#{i} not an object")
                continue
            missing = [k for k in ("lat", "lon", "alt") if k not in wp]
            if missing:
                skipped.append(f"#{i} missing {'/'.join(missing)}")
                continue
            try:
                item = {"lat": float(wp["lat"]), "lon": float(wp["lon"]),
                        "alt": float(wp["alt"]),
                        "command": int(wp.get("command", 16)),
                        "frame": int(wp.get("frame", 3))}
                for n in (1, 2, 3, 4):
                    item[f"param{n}"] = float(wp.get(f"param{n}", 0) or 0)
            except (TypeError, ValueError):
                skipped.append(f"#{i} non-numeric lat/lon/alt")
                continue
            if cls._keep(item, skipped, i):
                waypoints.append(item)
        if not waypoints and not skipped:
            raise ValueError("the JSON list is empty")
        return waypoints, "GCS JSON", skipped

    def save_mission_file(self):
        path = self.file_path_edit.text().strip()
        if not path:
            self.status_label.setText("Enter or browse a file path first")
            return
        if not self.waypoints:
            self.status_label.setText("No waypoints to save")
            return
        # The extension picks the format, so a plan can be handed to Mission
        # Planner without a converter: .waypoints writes QGC WPL 110,
        # anything else writes this GCS's JSON.
        try:
            if path.lower().endswith((".waypoints", ".mission")):
                body = self._to_wpl(self.waypoints)
                fmt = "Mission Planner (QGC WPL)"
            else:
                if not path.lower().endswith(".json"):
                    path += ".json"
                    self.file_path_edit.setText(path)
                body = json.dumps(self._full_waypoints(), indent=2)
                fmt = "GCS JSON"
            with open(path, "w", encoding="utf-8", newline="\n") as f:
                f.write(body)
            self.status_label.setText(
                f"Saved {len(self.waypoints)} waypoint(s) as {fmt}")
        except OSError as e:
            self.status_label.setText(f"Failed to save file: {e}")

    def _full_waypoints(self):
        """Save the command/frame/params too, so a mission loaded from
        Mission Planner and saved here does not quietly degrade into plain
        waypoints the next time it is loaded."""
        out = []
        for wp in self.waypoints:
            item = {"lat": wp["lat"], "lon": wp["lon"], "alt": wp["alt"],
                    "command": int(wp.get("command", 16)),
                    "frame": int(wp.get("frame", 3))}
            for n in (1, 2, 3, 4):
                item[f"param{n}"] = float(wp.get(f"param{n}", 0) or 0)
            out.append(item)
        return out

    @staticmethod
    def _to_wpl(waypoints):
        """QGC WPL 110. Item 0 must be home; the plan does not carry one, so
        the first waypoint's position is written there - which is what
        Mission Planner itself does when a plan has no explicit home."""
        lines = ["QGC WPL 110"]
        first = waypoints[0]
        lines.append("\t".join(str(x) for x in [
            0, 1, 0, 16, 0, 0, 0, 0,
            f"{first['lat']:.8f}", f"{first['lon']:.8f}",
            f"{float(first['alt']):.6f}", 1]))
        for seq, wp in enumerate(waypoints, start=1):
            lines.append("\t".join(str(x) for x in [
                seq, 0, int(wp.get("frame", 3)), int(wp.get("command", 16)),
                f"{float(wp.get('param1', 0) or 0):.8f}",
                f"{float(wp.get('param2', 0) or 0):.8f}",
                f"{float(wp.get('param3', 0) or 0):.8f}",
                f"{float(wp.get('param4', 0) or 0):.8f}",
                f"{wp['lat']:.8f}", f"{wp['lon']:.8f}",
                f"{float(wp['alt']):.6f}", 1]))
        return "\n".join(lines) + "\n"



# ---------------------------------------------------------------------------
# Offline map tile downloading
# ---------------------------------------------------------------------------
# The map HTML reads tiles from map_tiles/street/{z}/{x}/{y}.png and
# map_tiles/satellite/{z}/{x}/{y}.jpg, so anything written here must land in
# that exact layout to be picked up. The servers themselves are configured up
# top in TILE_SOURCES, shared with the on-demand TileCache.

UI_SCALE = 1.2

TERRAIN_DIR = "terrain"


def terrain_dir():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), TERRAIN_DIR)


def _hgt_path(lat, lon):
    """terrain/N33E072.hgt for a point in that 1x1 degree cell."""
    lat0, lon0 = math.floor(lat), math.floor(lon)
    return os.path.join(
        terrain_dir(),
        f"{'N' if lat0 >= 0 else 'S'}{abs(lat0):02d}"
        f"{'E' if lon0 >= 0 else 'W'}{abs(lon0):03d}.hgt")


def terrain_elevation(lat, lon):
    """Ground height in metres AMSL at a point, or None if not known."""
    path = _hgt_path(lat, lon)
    try:
        size = os.path.getsize(path)
        side = int(round(math.sqrt(size / 2.0)))
        if side * side * 2 != size:
            return None                      # not a square .hgt grid
        lat0, lon0 = math.floor(lat), math.floor(lon)
        row = int(round((lat0 + 1 - lat) * (side - 1)))
        col = int(round((lon - lon0) * (side - 1)))
        row = min(max(row, 0), side - 1)
        col = min(max(col, 0), side - 1)
        with open(path, "rb") as f:
            f.seek(2 * (row * side + col))
            value = struct.unpack(">h", f.read(2))[0]
        return None if value == -32768 else float(value)    # -32768 = void
    except Exception:
        return None                          # missing tile, short read, etc.

def deg2num(lat, lon, zoom):
    """Lat/lon -> slippy-map tile X/Y at a zoom level (standard Web Mercator)."""
    lat = max(min(lat, 85.05112878), -85.05112878)   # Mercator poles
    n = 2.0 ** zoom
    x = int((lon + 180.0) / 360.0 * n)
    y = int((1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n)
    return max(0, min(int(n) - 1, x)), max(0, min(int(n) - 1, y))


def tile_range(bounds, zoom):
    """(min_lat, max_lat, min_lon, max_lon) -> inclusive x/y tile ranges."""
    min_lat, max_lat, min_lon, max_lon = bounds
    x0, y0 = deg2num(max_lat, min_lon, zoom)     # top-left: Y grows southward
    x1, y1 = deg2num(min_lat, max_lon, zoom)     # bottom-right
    return min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)


def count_tiles(bounds, zmin, zmax):
    total = 0
    for z in range(zmin, zmax + 1):
        x0, x1, y0, y1 = tile_range(bounds, z)
        total += (x1 - x0 + 1) * (y1 - y0 + 1)
    return total


class TileDownloadThread(QThread):
    """Fetches the tiles covering an area, in the background.

    The whole tile list is built up front, then worked through in small
    parallel batches with a short breath between them - the shape the
    reference Flutter app's TileDownloader.downloadArea uses, which keeps
    progress smooth and memory flat on a big area.

    Tiles already on disk are skipped, so an interrupted download resumes
    where it stopped rather than starting over, and a batch that skipped
    everything takes no pause at all."""

    progress = pyqtSignal(int, int, str)       # done, total, message
    finished_ok = pyqtSignal(int, int, int)    # downloaded, skipped, failed
    failed = pyqtSignal(str)

    def __init__(self, jobs, out_dir, bounds, zmin, zmax,
                 concurrency=AREA_DOWNLOAD_CONCURRENCY,
                 batch_pause=AREA_DOWNLOAD_BATCH_PAUSE, validator=None):
        super().__init__()
        self.jobs = jobs            # list of (layer_name, url_template, ext)
        self.out_dir = out_dir
        self.bounds = bounds
        self.zmin, self.zmax = zmin, zmax
        self.concurrency = max(1, concurrency)
        self.batch_pause = batch_pause
        # Shared with the live cache when one is passed in, so a blocked
        # response seen here also stops the map from re-fetching it.
        self.validator = validator or TileValidator()
        self._cancel = False

    def cancel(self):
        self._cancel = True

    def _tile_list(self):
        tiles = []
        for layer, template, ext in self.jobs:
            for z in range(self.zmin, self.zmax + 1):
                x0, x1, y0, y1 = tile_range(self.bounds, z)
                for x in range(x0, x1 + 1):
                    for y in range(y0, y1 + 1):
                        tiles.append((layer, template, ext, z, x, y))
        return tiles

    def _fetch_one(self, tile):
        """One tile -> 'skipped', 'downloaded' or 'failed'."""
        layer, template, ext, z, x, y = tile
        path = os.path.join(self.out_dir, layer, str(z), str(x), f"{y}.{ext}")
        try:
            if os.path.getsize(path) > 0:
                return "skipped"
        except OSError:
            pass                          # not there yet - go and get it
        url = template.format(z=z, x=x, y=y)
        request = urllib.request.Request(
            url, headers={"User-Agent": TILE_USER_AGENT})
        for attempt in range(3):
            if self._cancel:
                return "failed"
            try:
                with urllib.request.urlopen(request, timeout=20) as resp:
                    data = resp.read()
                if not self.validator.accepts(data, layer, z, x, y):
                    # "Access blocked" and friends arrive with HTTP 200 and a
                    # perfectly valid image. Retrying gets another one, so
                    # give up on this tile rather than saving a fake.
                    return "failed"
                # same atomic write the live map's cache uses - the tile
                # server may be reading this folder at the same moment
                TileCache.store(path, data)
                return "downloaded"
            except Exception:
                time.sleep(0.4 * (attempt + 1))   # transient rate limit
        return "failed"

    def run(self):
        try:
            tiles = self._tile_list()
            total = len(tiles)
            done = downloaded = skipped = failed = 0
            dry_batches = 0               # batches where every tile failed

            with concurrent.futures.ThreadPoolExecutor(self.concurrency) as pool:
                for start in range(0, total, self.concurrency):
                    if self._cancel:
                        self.progress.emit(done, total, "Cancelled")
                        break
                    batch = tiles[start:start + self.concurrency]
                    results = list(pool.map(self._fetch_one, batch))

                    got = results.count("downloaded")
                    downloaded += got
                    skipped += results.count("skipped")
                    batch_failed = results.count("failed")
                    failed += batch_failed
                    done += len(batch)

                    if batch_failed == len(batch):
                        dry_batches += 1
                        # Nothing at all is getting through: a bad key, a wrong
                        # URL, or no internet. Stop now rather than grinding
                        # through thousands of timeouts.
                        if dry_batches >= 3:
                            self.failed.emit(
                                "Several batches failed outright - check the "
                                "API key, the tile URL, and the internet "
                                "connection.")
                            return
                    else:
                        dry_batches = 0

                    layer, _t, _e, z, x, y = batch[-1]
                    self.progress.emit(done, total, f"{layer} z{z}  x{x} y{y}")
                    if got:
                        time.sleep(self.batch_pause)   # let the server breathe
            self.finished_ok.emit(downloaded, skipped, failed)
        except Exception as e:
            self.failed.emit(f"Download error: {e}")


class AreaDownloadDialog(QDialog):
    """Detail-level picker shown before downloading the visible area.

    Same three presets the reference app offers, with a live tile estimate
    against the bounds actually on screen."""

    def __init__(self, parent, bounds, cached_count):
        super().__init__(parent)
        self.setWindowTitle("Download map area")
        self.setModal(True)
        self.setStyleSheet(
            f"QDialog {{ background-color: {PANEL}; }}"
            f"QLabel {{ color: {TEXT}; }}"
            f"QRadioButton {{ color: {TEXT}; padding: 4px 0px; }}")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 14, 18, 14)
        layout.setSpacing(6)

        heading = QLabel("Choose a detail level for the area on screen:")
        heading.setStyleSheet(f"color: {TEXT}; font-weight: bold;")
        layout.addWidget(heading)

        self.group = QButtonGroup(self)
        for index, (label, zmin, zmax) in enumerate(AREA_DOWNLOAD_PRESETS):
            count = count_tiles(bounds, zmin, zmax) * len(TILE_LAYERS)
            button = QRadioButton(
                f"{label}\n     zoom {zmin}-{zmax}   -   {count:,} tiles"
                f" (~{count * 15 / 1024:,.0f} MB)")
            button.setChecked(index == AREA_DOWNLOAD_DEFAULT)
            self.group.addButton(button, index)
            layout.addWidget(button)

        note = QLabel(
            f"Street and satellite are both fetched.  Limit "
            f"{AREA_DOWNLOAD_MAX_TILES:,} tiles - zoom in for a smaller area.\n"
            f"{cached_count:,} tiles already cached.")
        note.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px;")
        layout.addWidget(note)

        buttons = QHBoxLayout()
        buttons.addStretch(1)
        cancel = QPushButton("Cancel")
        cancel.clicked.connect(self.reject)
        download = QPushButton("Download")
        download.setDefault(True)
        download.clicked.connect(self.accept)
        for button in (cancel, download):
            button.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_RED}; color: white;"
                f" border: none; border-radius: 4px; padding: 6px 18px;"
                f" font-weight: bold; }}"
                f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}")
            buttons.addWidget(button)
        layout.addLayout(buttons)

    def selected_zooms(self):
        _label, zmin, zmax = AREA_DOWNLOAD_PRESETS[self.group.checkedId()]
        return zmin, zmax

class ParamOptionDialog(QDialog):
    """Pick a parameter's value from the settings ArduPilot names for it.

    Two shapes, because the metadata has two. An enumerated parameter ("v")
    gets radio buttons - exactly one setting is true at a time. A bitmask
    ("b") gets checkboxes and the value is the sum of the ticked bits; those
    are the parameters an operator cannot work out in their head, and they
    are most of the reason this dialog exists.

    It stages, it never writes. OK puts a number into the row's Value cell and
    the existing edit path takes it from there, so a dialog pick and a typed
    number reach the aircraft by exactly one route under one set of rules."""

    def __init__(self, name, meta, current, parent=None):
        super().__init__(parent)
        self.setWindowTitle(name)
        self.setWindowIcon(app_icon())
        self.setStyleSheet(
            f"QDialog {{ background-color: {PANEL}; }}"
            f"QLabel {{ color: {TEXT}; font-size: 11px; }}"
            f"QRadioButton, QCheckBox {{ color: {TEXT}; font-size: 12px;"
            f" padding: 3px 2px; }}"
            f"QScrollArea {{ border: 1px solid {PANEL_EDGE};"
            f" border-radius: 4px; background-color: {BG}; }}")
        self.choices = _option_pairs(meta.get("v"))
        self.bits = _option_pairs(meta.get("b"))
        self._current = float(current)
        self._value = float(current)
        self._boxes = []
        self._unknown_bits = 0

        outer = QVBoxLayout(self)
        outer.setContentsMargins(14, 12, 14, 12)
        outer.setSpacing(8)

        head = QLabel(name)
        head.setStyleSheet(
            f"color: {HIT_GOLD}; font-size: 14px; font-weight: bold;")
        outer.addWidget(head)

        units = meta.get("u")
        now = QLabel("Currently "
                     + GroundControlStation._fmt_param(current)
                     + (f" {units}" if units else ""))
        now.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        outer.addWidget(now)

        body = QWidget()
        body_lay = QVBoxLayout(body)
        body_lay.setContentsMargins(8, 6, 8, 6)
        body_lay.setSpacing(2)
        if self.choices:
            self._build_choices(body_lay)
        else:
            self._build_bits(body_lay)

        # Some enums run to a hundred entries (SERVOn_FUNCTION), so the list
        # scrolls rather than growing a dialog taller than the screen.
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(body)
        outer.addWidget(scroll, stretch=1)

        self.preview = QLabel("")
        self.preview.setWordWrap(True)
        self.preview.setStyleSheet(
            f"color: {TEXT}; font-size: 11px; font-weight: bold;")
        outer.addWidget(self.preview)

        buttons = QHBoxLayout()
        buttons.addStretch(1)
        cancel = QPushButton("Revert")
        cancel.clicked.connect(self.reject)
        stage = QPushButton("OK")
        stage.setDefault(True)
        stage.clicked.connect(self.accept)
        for b in (cancel, stage):
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_RED}; color: white;"
                f" border: none; border-radius: 4px; padding: 6px 16px;"
                f" font-size: 12px; font-weight: bold; }}"
                f"QPushButton:hover {{ background-color: {HIT_RED_HOVER}; }}")
            buttons.addWidget(b)
        outer.addLayout(buttons)

        fit_to_screen(self, 430, 460, ref=parent)
        self._refresh_preview()

    def _build_choices(self, lay):
        self.group = QButtonGroup(self)
        matched = False
        for i, (choice, label) in enumerate(self.choices):
            btn = QRadioButton(
                param_option_label(_option_number(choice), label))
            if abs(choice - self._current) < 1e-9:
                btn.setChecked(True)
                matched = True
            self.group.addButton(btn, i)
            lay.addWidget(btn)
        if not matched:
            # The aircraft holds something the metadata does not list. Offer to
            # keep it, rather than forcing the operator to move the vehicle
            # onto a neighbouring setting they never chose just to close this.
            keep = QRadioButton(
                f"{GroundControlStation._fmt_param(self._current)}: keep the "
                "vehicle's current value (not a listed setting)")
            keep.setChecked(True)
            self.group.addButton(keep, -2)
            lay.insertWidget(0, keep)
        self.group.idToggled.connect(lambda *_: self._refresh_preview())
        lay.addStretch(1)

    def _build_bits(self, lay):
        mask, known = int(self._current), 0
        for bit, label in self.bits:
            bit = int(bit)
            known |= 1 << bit
            box = QCheckBox(f"{bit}: {label}")
            box.setChecked(bool(mask & (1 << bit)))
            box.toggled.connect(lambda *_: self._refresh_preview())
            self._boxes.append((bit, box))
            lay.addWidget(box)
        self._unknown_bits = mask & ~known
        if self._unknown_bits:
            # Bits the vehicle has set that this metadata has no name for.
            # Carried through untouched: clearing a bit nobody asked about
            # would change how the aircraft behaves with nothing on screen
            # to say it happened.
            note = QLabel(f"+{self._unknown_bits} from bits this build has no "
                          "name for - left exactly as they are")
            note.setWordWrap(True)
            note.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
            lay.addWidget(note)
        lay.addStretch(1)

    def _refresh_preview(self):
        if self.choices:
            btn = self.group.checkedButton()
            index = self.group.id(btn) if btn is not None else -1
            self._value = (self._current if index < 0
                           else self.choices[index][0])
        else:
            mask = self._unknown_bits
            terms = []
            for bit, box in self._boxes:
                if box.isChecked():
                    mask |= 1 << bit
                    terms.append(str(1 << bit))
            self._value = float(mask)
            shown = GroundControlStation._fmt_param(self._value)
            was = GroundControlStation._fmt_param(self._current)
            # Spell the sum out here rather than on every row: this is the one
            # place a box can be ticked and the total seen changing with it.
            sum_text = (f"Value: {shown} = {' + '.join(terms)}"
                        if len(terms) > 1 else f"Value: {shown}")
            self.preview.setText(
                sum_text + ("  (unchanged)" if shown == was
                            else f"   (was {was})"))
            return

    def value(self):
        return self._value

# ----- Settings popup -------------------------------------------------------
class _ParamSpin(QDoubleSpinBox):
    """A spin box that can say it does not know.

    Until the vehicle has reported the parameter the box reads "--" rather
    than its minimum: a 0.0 in a battery field looks exactly like a real
    setting, and an operator would read it as one."""

    def __init__(self, lo, hi, decimals=0, step=1.0):
        super().__init__()
        self._lo, self._hi = lo, hi
        self._known = False
        self.setDecimals(decimals)
        self.setSingleStep(step)
        self.setRange(lo, hi)
        self.setKeyboardTracking(False)

    def textFromValue(self, value):
        if not self._known:
            return "--"
        return super().textFromValue(value)

    def show_value(self, value):
        """None = unknown. A value outside the usual range widens the range
        rather than being clamped, so the box never shows a number the
        aircraft does not hold."""
        self.blockSignals(True)
        self._known = value is not None
        if value is not None:
            self.setRange(min(self._lo, value), max(self._hi, value))
            self.setValue(value)
        self.lineEdit().setText(self.textFromValue(self.value()))
        self.blockSignals(False)


class FailSafePage(QWidget):
    """Mission Planner's Plane fail-safe page, for the QuadPlane, bound to
    the autopilot's parameters.

    Nothing is written as it is edited. Changes are staged (painted gold)
    and go to the vehicle together on Write, after a confirm, through the
    same verified batch write the Parameter window uses - so every value
    this page reports as saved is one the flight controller read back."""

    # Option lists are written out rather than taken from param_meta.json:
    # that file merges every vehicle, and for these names the Sub list wins
    # there ("Disarm", "Enter surface mode"). These are ArduPlane's, which
    # is what a QuadPlane runs. Plane's 0 does nothing but warn, hence
    # Mission Planner's "Warn only".
    BATT_ACTIONS = [(0, "Warn only"), (1, "RTL"), (2, "Land"),
                    (3, "Terminate"), (4, "QLand"), (5, "Parachute release"),
                    (6, "Loiter to QLand"), (7, "AUTOLAND or RTL")]
    THR_FS_ACTIONS = [(0, "Disabled"), (1, "Enabled"), (2, "EnabledNoFailsafe")]

    # Checkboxes use Mission Planner's own on/off values for each parameter.
    CHECKS = {
        "FS_GCS_ENABL": "GCS FailSafe",
        "FS_SHORT_ACTN": "FailSafe Short (1 sec)",
        "FS_LONG_ACTN": "FailSafe Long (20 sec)",
    }

    PARAMS = ["BATT_LOW_VOLT", "BATT_LOW_MAH", "BATT_LOW_TIMER",
              "BATT_FS_LOW_ACT", "THR_FAILSAFE", "THR_FS_VALUE",
              "FS_GCS_ENABL", "FS_SHORT_ACTN", "FS_LONG_ACTN"]

    # ArduPilot's GCS fail-safe only counts heartbeats from the MAVLink IDs
    # in MAV_GCS_SYSID..MAV_GCS_SYSID_HI (a single SYSID_MYGCS before 4.7),
    # and both default to Mission Planner's 255. This GCS is 254 on purpose
    # (see mavlink_bridge), so with the defaults "GCS FailSafe" protects
    # nothing: on ArduPlane 4.7 SITL it never fired when this GCS dropped
    # out in flight. These are read alongside the page, never shown, and
    # written only as part of turning that fail-safe on.
    GCS_ID = getattr(mavlink_bridge, "GCS_SOURCE_SYSTEM", 254)
    GCS_ID_PARAMS = ["MAV_GCS_SYSID", "MAV_GCS_SYSID_HI"]
    GCS_ID_LEGACY = "SYSID_MYGCS"

    def __init__(self, gcs):
        super().__init__()
        self.gcs = gcs
        self._widgets = {}
        self.vehicle = {}        # name -> value the vehicle last confirmed
        self.staged = {}         # name -> value edited here, not yet written
        self.missing = set()     # names this firmware does not have
        self.id_vehicle = {}     # the GCS-ID parameters, as the vehicle holds them
        self.id_staged = {}      # GCS-ID writes that turning GCS FailSafe on needs
        # 0: no GCS-ID read pending, 1: MAV_GCS_SYSID(_HI) being read,
        # 2: SYSID_MYGCS being read (firmware before 4.7)
        self._id_stage = 0
        self._reading = False
        self._after_ids = None      # the page's writes, held until the ID lands
        self._labels = {}
        self._build()

    # --- layout -------------------------------------------------------------
    def _group(self, title):
        box = QGroupBox(title)
        box.setStyleSheet(
            f"QGroupBox {{ color: {TEXT}; border: 1px solid {PANEL_EDGE};"
            f" border-radius: 4px; margin-top: 10px; padding: 12px 8px 8px 8px;"
            f" font-size: 12px; }}"
            f"QGroupBox::title {{ subcontrol-origin: margin; left: 8px;"
            f" padding: 0 3px; }}")
        return box

    def _spin(self, name, lo, hi, decimals=0, step=1.0):
        box = _ParamSpin(lo, hi, decimals, step)
        box.setFixedHeight(26)
        box.setMinimumWidth(110)
        box.setStyleSheet(self._spin_css())
        box.valueChanged.connect(lambda v, n=name: self._stage(n, v))
        self._widgets[name] = box
        return box

    def _combo(self, name, choices):
        box = QComboBox()
        box.setFixedHeight(26)
        box.setStyleSheet(self._combo_css(TEXT))
        for value, text in choices:
            box.addItem(text, value)
        box.currentIndexChanged.connect(
            lambda idx, n=name, b=box:
                idx >= 0 and self._stage(n, float(b.itemData(idx))))
        self._widgets[name] = box
        return box

    # The main window's bare "background-color" rule reaches every widget
    # and flattens the native check box and spin arrows to nothing, so those
    # parts are drawn here explicitly.
    @staticmethod
    def _asset(name):
        return os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "assets", name).replace("\\", "/")

    def _spin_css(self):
        return (f"QDoubleSpinBox {{ background-color: {PANEL}; color: {TEXT};"
                f" border: 1px solid {PANEL_EDGE}; border-radius: 3px;"
                f" padding: 0 4px; font-size: 12px; }}"
                f"QDoubleSpinBox:disabled {{ color: {TEXT_MUTED}; }}"
                f"QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {{"
                f" width: 16px; border-left: 1px solid {PANEL_EDGE};"
                f" background-color: {BG}; }}"
                f"QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover"
                f" {{ background-color: {PANEL_EDGE}; }}"
                f"QDoubleSpinBox::up-arrow {{ image: url({self._asset('arrow_up.svg')});"
                f" width: 8px; height: 5px; }}"
                f"QDoubleSpinBox::down-arrow {{ image: url({self._asset('arrow_down.svg')});"
                f" width: 8px; height: 5px; }}")

    def _combo_css(self, colour):
        # The combo has no label of its own, so a staged pick is marked on
        # the box itself.
        return (self.gcs._combo_style().replace("padding: 4px 6px", "padding: 0 6px")
                .replace(f"color: {TEXT}; border: 1px solid {PANEL_EDGE}",
                         f"color: {colour}; border: 1px solid "
                         f"{colour if colour != TEXT else PANEL_EDGE}", 1)
                + f"QComboBox:disabled {{ color: {TEXT_MUTED}; }}")

    def _check_css(self, colour):
        return (f"QCheckBox {{ color: {colour}; font-size: 12px; spacing: 6px;"
                f" background: transparent; }}"
                f"QCheckBox:disabled {{ color: {TEXT_MUTED}; }}"
                f"QCheckBox::indicator {{ width: 13px; height: 13px;"
                f" border: 1px solid {TEXT_MUTED}; border-radius: 3px;"
                f" background-color: {PANEL}; }}"
                f"QCheckBox::indicator:checked {{ background-color: {HIT_RED};"
                f" border: 1px solid {HIT_RED};"
                f" image: url({self._asset('check.svg')}); }}"
                f"QCheckBox::indicator:indeterminate {{ background-color: {PANEL_EDGE}; }}"
                f"QCheckBox::indicator:disabled {{ border: 1px solid {PANEL_EDGE}; }}")

    def _label(self, name, text):
        lbl = QLabel(text)
        lbl.setStyleSheet(f"color: {TEXT}; font-size: 12px;")
        self._labels[name] = lbl
        return lbl

    def _build(self):
        outer = QVBoxLayout(self)
        outer.setContentsMargins(16, 12, 16, 12)
        outer.setSpacing(10)

        heading = QLabel("FAIL SAFE")
        heading.setStyleSheet(
            f"color: {HIT_RED}; font-size: 11px; font-weight: bold;"
            f" letter-spacing: 1px;")
        outer.addWidget(heading)

        # The three groups stack in one narrow column, as in Mission Planner.
        column = QVBoxLayout()
        column.setSpacing(8)

        batt = self._group("Battery")
        grid = QGridLayout(batt)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(6)
        self.low_volt = self._spin("BATT_LOW_VOLT", 0, 100, 2, 0.1)
        self.low_mah = self._spin("BATT_LOW_MAH", 0, 100000, 0, 50)
        self.low_timer = self._spin("BATT_LOW_TIMER", 0, 120, 0, 1)
        for r, (name, text, box) in enumerate([
                ("BATT_LOW_VOLT", "Low Battery", self.low_volt),
                ("BATT_LOW_MAH", "Reserved MAH", self.low_mah),
                ("BATT_LOW_TIMER", "Low Timer", self.low_timer)]):
            grid.addWidget(self._label(name, text), r, 0)
            grid.addWidget(box, r, 1)
        self.batt_action = self._combo("BATT_FS_LOW_ACT", self.BATT_ACTIONS)
        grid.addWidget(self.batt_action, 3, 0, 1, 2)
        column.addWidget(batt)

        # Mission Planner's layout: the action list across the top, the
        # PWM threshold under it.
        radio = self._group("Radio")
        grid = QGridLayout(radio)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(6)
        self.radio_action = self._combo("THR_FAILSAFE", self.THR_FS_ACTIONS)
        grid.addWidget(self.radio_action, 0, 0, 1, 2)
        self.fs_pwm = self._spin("THR_FS_VALUE", 800, 2200, 0, 1)
        grid.addWidget(self._label("THR_FS_VALUE", "FS Pwm"), 1, 0)
        grid.addWidget(self.fs_pwm, 1, 1)
        column.addWidget(radio)

        gcs_box = self._group("GCS")
        lay = QVBoxLayout(gcs_box)
        lay.setSpacing(4)
        self.checks = {}
        for name in self.CHECKS:
            self.checks[name] = self._check(name)
            lay.addWidget(self.checks[name])
        self.gcs_id_note = QLabel("")
        self.gcs_id_note.setWordWrap(True)
        self.gcs_id_note.hide()
        lay.addWidget(self.gcs_id_note)
        column.addWidget(gcs_box)

        holder = QWidget()
        holder.setLayout(column)
        holder.setFixedWidth(280)
        row = QHBoxLayout()
        row.addWidget(holder)
        row.addStretch()
        outer.addLayout(row)
        outer.addStretch()

        # ---- actions ------------------------------------------------------
        bar = QHBoxLayout()
        bar.setSpacing(8)
        self.status_label = QLabel("")
        self.status_label.setWordWrap(True)
        self.status_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px;")
        bar.addWidget(self.status_label, stretch=1)
        self.refresh_btn = QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self.refresh)
        self.write_btn = QPushButton("Write to Vehicle")
        self.write_btn.clicked.connect(self.write)
        for btn in (self.refresh_btn, self.write_btn):
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setFixedHeight(28)
            btn.setStyleSheet(self.gcs._neutral_button_style()
                              + " QPushButton { padding: 0 14px; }")
            bar.addWidget(btn)
        outer.addLayout(bar)

        for name in self.PARAMS:
            self._show(name)
        self._update_buttons()

    def _check(self, name):
        box = QCheckBox(self.CHECKS[name])
        box.setStyleSheet(self._check_css(TEXT))
        box.clicked.connect(lambda on, n=name: self._stage(n, 1.0 if on else 0.0))
        self._widgets[name] = box
        return box

    # --- values -------------------------------------------------------------
    def _show(self, name):
        """Draw one parameter: the staged value if there is one, else the
        vehicle's, else "unknown"."""
        value = self.staged.get(name, self.vehicle.get(name))
        known = name in self.vehicle
        widget = self._widgets[name]
        widget.setEnabled(known)
        if name in self.missing:
            widget.setToolTip(f"{name} - not present on this vehicle's firmware")
        elif not known:
            widget.setToolTip(f"{name} - not read from the vehicle yet")
        else:
            widget.setToolTip(f"{name} = {self.gcs._fmt_param(self.vehicle[name])}"
                              " on the vehicle")
        if isinstance(widget, _ParamSpin):
            widget.show_value(value if known else None)
        elif isinstance(widget, QComboBox):
            widget.blockSignals(True)
            idx = widget.findData(int(value)) if known else -1
            if known and idx < 0:
                # A value this list does not name gets its own entry rather
                # than snapping to a neighbour.
                widget.addItem(f"Value {int(value)}", int(value))
                idx = widget.count() - 1
            widget.setCurrentIndex(idx)
            widget.blockSignals(False)
        else:
            widget.blockSignals(True)
            if known:
                widget.setTristate(False)
                widget.setCheckState(Qt.CheckState.Checked if value
                                     else Qt.CheckState.Unchecked)
            else:
                widget.setTristate(True)
                widget.setCheckState(Qt.CheckState.PartiallyChecked)
            widget.blockSignals(False)
        # Staged edits are gold until the vehicle confirms them, the same
        # mark the Parameter window uses.
        colour = HIT_GOLD if name in self.staged else TEXT
        if name in self._labels:
            self._labels[name].setStyleSheet(f"color: {colour}; font-size: 12px;")
        elif isinstance(widget, QComboBox):
            widget.setStyleSheet(self._combo_css(colour))
        else:
            widget.setStyleSheet(self._check_css(colour))

    def _stage(self, name, value):
        if name not in self.vehicle:
            return
        if name in self.CHECKS and bool(value) == bool(self.vehicle[name]):
            # The box shows "on" for any non-zero value. Unticking and
            # re-ticking must not rewrite FS_LONG_ACTN=2 (Glide) as 1.
            self.staged.pop(name, None)
        elif abs(float(value) - float(self.vehicle[name])) < 1e-6:
            self.staged.pop(name, None)
        else:
            self.staged[name] = float(value)
        self._show(name)
        self._sync_gcs_id()
        self._update_buttons()

    # --- does the aircraft listen to this GCS? ------------------------------
    def _gcs_id_covered(self):
        """True / False, or None while the vehicle has not said."""
        v = self.id_vehicle
        if "MAV_GCS_SYSID" in v:
            lo, hi = int(v["MAV_GCS_SYSID"]), int(v.get("MAV_GCS_SYSID_HI", 0))
            return lo == self.GCS_ID or (hi >= lo and lo <= self.GCS_ID <= hi)
        if self.GCS_ID_LEGACY in v:
            return int(v[self.GCS_ID_LEGACY]) == self.GCS_ID
        return None

    def _gcs_id_fix(self):
        """The writes that make the aircraft accept this GCS's heartbeat,
        keeping whatever it accepted before (Mission Planner's 255) in."""
        v = self.id_vehicle
        if "MAV_GCS_SYSID" in v:
            lo, hi = int(v["MAV_GCS_SYSID"]), int(v.get("MAV_GCS_SYSID_HI", 0))
            top = hi if hi >= lo else lo
            want = {"MAV_GCS_SYSID": float(min(lo, self.GCS_ID)),
                    "MAV_GCS_SYSID_HI": float(max(top, self.GCS_ID))}
            return {n: x for n, x in want.items()
                    if abs(x - float(v.get(n, -1))) > 1e-6}
        # Older firmware has one ID, not a range: Mission Planner at 255
        # stops counting as the GCS, which the confirm dialog says.
        return {self.GCS_ID_LEGACY: float(self.GCS_ID)}

    def _sync_gcs_id(self):
        name = "FS_GCS_ENABL"
        on = bool(self.staged.get(name, self.vehicle.get(name, 0)))
        covered = self._gcs_id_covered()
        self.id_staged = self._gcs_id_fix() if on and covered is False else {}
        note = self.gcs_id_note
        if not on or covered:
            note.hide()
            return
        if covered is None:
            if self._reading:
                note.hide()         # the IDs are read after the page's values
                return
            text = (f"Could not confirm the aircraft accepts this GCS (ID "
                    f"{self.GCS_ID}). Check MAV_GCS_SYSID, or GCS FailSafe "
                    "may never trigger.")
            colour = "#F5A623"
        else:
            ids = ", ".join(f"{n} {self.gcs._fmt_param(x)}"
                            for n, x in self.id_staged.items())
            text = (f"The aircraft ignores this GCS (ID {self.GCS_ID}), so "
                    f"GCS FailSafe would not work. Write also sets {ids}.")
            colour = HIT_GOLD
        note.setText(text)
        note.setStyleSheet(f"color: {colour}; font-size: 11px;")
        note.show()
        # A word-wrapped label reports a one-line height to its layout, which
        # then clips it; give it the height its wrapped text really needs.
        QTimer.singleShot(0, lambda: note.setMinimumHeight(
            note.heightForWidth(max(note.width(), 200))))

    def on_param(self, name, value):
        """A value from the vehicle (refresh or write read-back)."""
        if name in self.GCS_ID_PARAMS or name == self.GCS_ID_LEGACY:
            self.id_vehicle[name] = float(value)
            self._sync_gcs_id()
            self._update_buttons()
            return
        if name not in self.PARAMS:
            return
        self.vehicle[name] = float(value)
        self.missing.discard(name)
        staged = self.staged.get(name)
        if staged is not None and abs(staged - float(value)) < 1e-6:
            self.staged.pop(name)       # the write landed
        self._show(name)
        self._sync_gcs_id()
        self._update_buttons()

    def on_read_done(self, missing):
        thread = self.gcs.mav_thread
        if self._id_stage:
            # A follow-up read of the GCS-ID parameters, after the page's own
            # values: its status line already stands.
            if (self._id_stage == 1 and "MAV_GCS_SYSID" in missing
                    and thread is not None):
                self._id_stage = 2      # before 4.7: one SYSID_MYGCS
                thread.queue_param_get_many([self.GCS_ID_LEGACY])
                return
            self._id_stage = 0
            self._reading = False
            self._sync_gcs_id()
            self._update_buttons()
            return
        if thread is not None:
            # Read separately so a firmware without these names (each costs
            # a timeout) never holds up the values the operator is looking at.
            self._id_stage = 1
            thread.queue_param_get_many(self.GCS_ID_PARAMS)
        missing = [n for n in missing if n in self.PARAMS]
        self.missing.update(missing)
        for name in missing:
            self._show(name)
        got = len([n for n in self.PARAMS if n in self.vehicle])
        if missing:
            self._set_status(f"Read {got} of {len(self.PARAMS)} values. "
                             f"Not on this vehicle: {', '.join(missing)}",
                             "#F5A623")
        else:
            self._set_status("Values read from the vehicle", TEXT_MUTED)

    def _set_status(self, text, colour=None):
        self.status_label.setText(text)
        self.status_label.setStyleSheet(
            f"color: {colour or TEXT_MUTED}; font-size: 11px;")

    def _update_buttons(self):
        n = len(self.staged) + len(self.id_staged)
        self.write_btn.setText(f"Write to Vehicle ({n})" if n else "Write to Vehicle")
        self.write_btn.setEnabled(bool(n))

    # --- vehicle I/O --------------------------------------------------------
    def load(self):
        """Show what is already known, then ask the vehicle for the rest."""
        for name in self.PARAMS:
            if name in self.gcs.last_known_params:
                self.vehicle[name] = float(self.gcs.last_known_params[name])
            self._show(name)
        self.refresh()

    def refresh(self):
        thread = self.gcs.mav_thread
        if thread is None:
            self._set_status("Not connected - connect to read the fail-safe "
                             "settings from the vehicle", "#F5A623")
            return
        if not hasattr(thread, "queue_param_get_many"):
            thread.queue_param_refresh()
        else:
            self._reading = True
            self._id_stage = 0
            thread.queue_param_get_many(self.PARAMS)
        self._set_status("Reading fail-safe settings from the vehicle...")

    def write(self):
        writes = {**self.staged, **self.id_staged}
        if not writes:
            return
        thread = self.gcs.mav_thread
        if thread is None or not hasattr(thread, "queue_param_set_many"):
            self._set_status("Not connected - nothing was written", "#E5484D")
            return
        # These are ArduPlane's parameters and ArduPlane's action numbers.
        # On a copter the same names either do not exist or (BATT_FS_LOW_ACT)
        # take a different list, where Plane's 2 "Land" is Copter's "RTL".
        if not self.gcs.flight_command_allowed("Fail-safe write",
                                               interface="vtol"):
            self._set_status(
                "These are QuadPlane (ArduPlane) fail-safe settings and the "
                "connected vehicle is not a VTOL - nothing was written",
                INTERFACE_WARN)
            return
        known = {**self.vehicle, **self.id_vehicle}
        preview = "\n".join(
            f"  {name} : {self.gcs._fmt_param(known.get(name, '?'))}"
            f"  ->  {self.gcs._fmt_param(value)}"
            for name, value in writes.items())
        why = ""
        if self.id_staged:
            why = (f"\n\nThe GCS ID change lets the aircraft hear this GCS "
                   f"(MAVLink ID {self.GCS_ID}); without it GCS FailSafe "
                   "cannot work.")
            if self.GCS_ID_LEGACY in self.id_staged:
                why += (" This firmware accepts one GCS ID only, so a Mission "
                        "Planner at ID 255 will no longer count as the GCS.")
        reply = QMessageBox.question(
            self, "Confirm Fail-Safe Write",
            f"Write {len(writes)} fail-safe parameter(s) to the vehicle?"
            f"\n\n{preview}{why}\n\nThese decide what the aircraft does when "
            "it loses its battery margin, its radio or this GCS, and take "
            "effect immediately.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        if reply != QMessageBox.StandardButton.Yes:
            return
        if self.id_staged:
            # The ID on its own first, and the rest only after a heartbeat
            # has arrived under it. The aircraft counts this GCS as present
            # from the first heartbeat AFTER the ID change; turning
            # FS_GCS_ENABL on inside that second (one batch does) made it
            # declare the GCS lost and RTL on the ground (ArduPlane 4.7 SITL).
            self._after_ids = dict(self.staged)
            thread.queue_param_set_many(dict(self.id_staged))
        else:
            thread.queue_param_set_many(dict(self.staged))
        self.gcs.log_message(
            f"Writing {len(writes)} fail-safe parameter(s) to vehicle",
            "info")
        self._set_status("Writing to the vehicle...")

    # Heartbeats go out once a second; 2.5 s lets at least two reach the
    # aircraft under the new ID.
    ID_SETTLE_MS = 2500

    def on_write_done(self, written, failures):
        if self._after_ids is not None:
            rest, self._after_ids = self._after_ids, None
            if failures or self.id_staged:
                # Never turn GCS FailSafe on with the aircraft still deaf to
                # this GCS: it would RTL as soon as it was enabled.
                self._set_status("The aircraft did not take the GCS ID - "
                                 "nothing else was written", "#E5484D")
                return
            if not rest:
                self._set_status("GCS ID written and confirmed - the aircraft "
                                 "now hears this GCS", "#37C871")
                return
            self._set_status("GCS ID set - writing the fail-safe values...")
            thread = self.gcs.mav_thread
            QTimer.singleShot(self.ID_SETTLE_MS, lambda: thread is not None
                              and self.gcs.mav_thread is thread
                              and thread.queue_param_set_many(rest))
            return
        if not failures and not self.staged and not self.id_staged:
            self._set_status(f"{written} value(s) written and confirmed by "
                             "the vehicle", "#37C871")
        elif self.staged or self.id_staged:
            n = len(self.staged) + len(self.id_staged)
            self._set_status(f"{n} value(s) were NOT taken by "
                             "the vehicle and are still marked", "#E5484D")


class SettingsOverlay(QWidget):
    """Modal Settings popup drawn inside the main window.

    A child widget over the whole window rather than a QDialog: it dims
    what is behind it, stays centred and sized to the window through every
    resize and maximize without a window manager in the loop, and a click
    on the dimmed area is simply a click on this widget."""

    closed = pyqtSignal()
    FRACTION = 0.70
    MIN_W, MIN_H = 620, 480
    GUTTER = 16            # kept clear around the panel when the window is small

    def __init__(self, gcs):
        super().__init__(gcs)
        self.gcs = gcs
        # No WA_StyledBackground: the main window's bare "background-color"
        # rule would then paint this opaque, and the dimmed window behind
        # is what tells the operator the popup is modal.
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

        self.panel = QFrame(self)
        self.panel.setObjectName("settingsPanel")
        self.panel.setStyleSheet(
            f"QFrame#settingsPanel {{ background-color: {BG};"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 8px; }}")
        lay = QVBoxLayout(self.panel)
        lay.setContentsMargins(1, 1, 1, 1)
        lay.setSpacing(0)

        # ---- title bar ----------------------------------------------------
        title_bar = QWidget()
        title_bar.setFixedHeight(40)
        title_bar.setStyleSheet(f"background-color: {PANEL};"
                                f" border-top-left-radius: 8px;"
                                f" border-top-right-radius: 8px;")
        tb = QHBoxLayout(title_bar)
        tb.setContentsMargins(14, 0, 6, 0)
        title = QLabel("Settings")
        title.setStyleSheet(f"color: {TEXT}; font-size: 14px; font-weight: bold;"
                            " background: transparent;")
        tb.addWidget(title)
        tb.addStretch()
        self.close_btn = QPushButton("✕")
        self.close_btn.setToolTip("Close (Esc)")
        self.close_btn.setFixedSize(30, 30)
        self.close_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.close_btn.setStyleSheet(
            f"QPushButton {{ background: transparent; color: {TEXT_MUTED};"
            f" border: none; font-size: 15px; border-radius: 4px; }}"
            f"QPushButton:hover {{ background-color: {HIT_RED}; color: #FFFFFF; }}")
        self.close_btn.clicked.connect(self.close_overlay)
        tb.addWidget(self.close_btn)
        lay.addWidget(title_bar)

        # ---- side panel + page -------------------------------------------
        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)
        side = QWidget()
        side.setFixedWidth(170)
        side.setStyleSheet(f"background-color: {PANEL};"
                           f" border-bottom-left-radius: 8px;"
                           f" border-right: 1px solid {PANEL_EDGE};")
        self.side_layout = QVBoxLayout(side)
        self.side_layout.setContentsMargins(0, 8, 0, 8)
        self.side_layout.setSpacing(2)
        self.side_layout.addStretch()
        body.addWidget(side)
        self.pages = QStackedWidget()
        self.pages.setStyleSheet("background: transparent;")
        body.addWidget(self.pages, stretch=1)
        lay.addLayout(body, stretch=1)

        self.side_buttons = []
        self.failsafe_page = FailSafePage(gcs)
        self.add_page("Fail Safe", self.failsafe_page)
        self.select_page(0)

        QShortcut(QKeySequence(Qt.Key.Key_Escape), self, self.close_overlay,
                  context=Qt.ShortcutContext.WidgetWithChildrenShortcut)
        self.hide()

    def add_page(self, name, widget):
        """One side-panel tab. More settings pages slot in here."""
        btn = QPushButton(name)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.setFixedHeight(34)
        idx = self.pages.addWidget(widget)
        btn.clicked.connect(lambda checked=False, i=idx: self.select_page(i))
        self.side_layout.insertWidget(len(self.side_buttons), btn)
        self.side_buttons.append(btn)

    def select_page(self, index):
        self.pages.setCurrentIndex(index)
        for i, btn in enumerate(self.side_buttons):
            active = i == index
            btn.setStyleSheet(
                f"QPushButton {{ text-align: left; padding-left: 14px;"
                f" border: none; border-left: 3px solid "
                f"{HIT_RED if active else 'transparent'};"
                f" background-color: {'#2A2624' if active else 'transparent'};"
                f" color: {TEXT if active else TEXT_MUTED}; font-size: 12px;"
                f" {'font-weight: bold;' if active else ''} }}"
                f"QPushButton:hover {{ color: {TEXT}; }}")

    # --- geometry -----------------------------------------------------------
    def panel_rect(self):
        w, h = self.width(), self.height()
        pw = max(int(w * self.FRACTION), self.MIN_W)
        ph = max(int(h * self.FRACTION), self.MIN_H)
        # never larger than the window itself, or it could not be closed
        pw = min(pw, w - 2 * self.GUTTER)
        ph = min(ph, h - 2 * self.GUTTER)
        return QRect((w - pw) // 2, (h - ph) // 2, pw, ph)

    def _fit(self):
        self.setGeometry(self.gcs.rect())
        self.panel.setGeometry(self.panel_rect())

    def eventFilter(self, obj, event):
        if obj is self.gcs and event.type() == QEvent.Type.Resize:
            self._fit()
        return False

    def open_overlay(self):
        self.gcs.installEventFilter(self)
        self._fit()
        self.show()
        self.raise_()
        self.setFocus()
        self.failsafe_page.load()

    def close_overlay(self):
        if not self.isVisible():
            return
        self.hide()
        self.gcs.removeEventFilter(self)
        self.closed.emit()

    # --- backdrop -----------------------------------------------------------
    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(0, 0, 0, 150))

    def mousePressEvent(self, event):
        # Only presses that land on the dimmed backdrop reach here; the panel
        # and its children take their own.
        if not self.panel.geometry().contains(event.position().toPoint()):
            self.close_overlay()
        event.accept()

    def wheelEvent(self, event):
        event.accept()          # the map behind must not zoom under a modal


class GroundControlStation(QMainWindow):
    # Parameter tab columns. Options is last, and is the only one that can
    # hold a widget rather than text.
    PCOL_NAME, PCOL_VALUE, PCOL_ONVEH, PCOL_OPTIONS = range(4)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("HIT - Ground Control Station")
        self.setWindowIcon(app_icon())
        fit_to_screen(self, 1300, 820)
        self.mav_thread = None
        self.map_ready = False
        self.current_layer = "street"
        self.armed = None
        # Mode/action buttons per interface: {"vtol": {mode: [btn, ...]},
        # "copter": {...}}. The two are never mixed - a name like GUIDED
        # exists in both firmwares under different numbers.
        self.mode_buttons_by_profile = {name: {} for name in VEHICLE_PROFILES}
        self.mode_buttons = self.mode_buttons_by_profile["vtol"]
        # ---- VTOL / Copter interface selection ------------------------
        # detected_vehicle_type: what the flight controller IS, from its
        #   HEARTBEAT - "vtol", "copter", "unsupported" (anything else), or
        #   None with no vehicle identified. Authoritative for commands.
        # selected_interface: what the GCS is DISPLAYING, "vtol"/"copter".
        # selection_mode: "auto" follows detection; "manual" is the
        #   operator's choice in the header, kept while the same vehicle
        #   (sysid + MAV_TYPE) stays on the link. Nothing here is ever
        #   written to the flight controller.
        self.detected_vehicle_type = None
        self.detected_vehicle_family = None    # Bridge family, e.g. "plane"
        self.detected_vehicle_id = None        # (sysid, mav_type)
        self.selected_interface = "vtol"
        self.selection_mode = "auto"
        self._manual_vehicle_id = None   # vehicle the manual choice was made on
        self._vehicle_tele = {}          # last vehicle/sysid/mav_type seen
        self.mission_planner_window = None
        self.drone_lat = None
        self.drone_lon = None
        self.drone_heading = None
        self.drone_roll = None
        self.drone_pitch = None
        self.drone_alt = None
        self.drone_alt_amsl = None
        self.home_lat = None
        self.home_lon = None
        self.home_alt = None
        self._aerial_survey_dialog = None
        self._last_heading_sent = None      # last angle pushed into the maps
        self._last_heading_push = 0.0       # monotonic time of that push
        self._area_tile_thread = None
        self._area_tile_dialog = None
        self._last_dl_seq = 0
        self._offline_hint_shown = None
        self._last_tile_status = 0.0
        self.param_rows = {}
        self.current_mode_name = None
        self.last_gps_sats = None
        self.last_hdop = None
        self.last_battery = None
        # False when the FC reads no pack voltage (on USB, no flight battery)
        self.battery_present = None
        self.last_gps_fix = None      # fix type text, for the pre-arm check
        self.last_ekf_ok = None       # None = not reported yet, not "fine"
        self.last_known_params = {}     # what the VEHICLE last confirmed
        
        self._param_settle = None
        # Edits staged in the table but not yet written to the flight
        # controller, {name: new_value}. Kept on the window rather than the
        # tab so a pending edit survives the Parameter tool window being
        # closed and reopened.
        self.pending_params = {}
        self._settings_overlay = None

        here = os.path.dirname(os.path.abspath(__file__))
        tiles_dir = os.path.join(here, "map_tiles")
        os.makedirs(tiles_dir, exist_ok=True)
        # One cache, shared by every tile-server thread. It is what turns a
        # cache miss into a fetch-and-keep instead of a hole in the map.
        self.tile_cache = TileCache(tiles_dir)
        self.tile_server = LocalTileServer(here, LOCAL_TILE_PORT, self.tile_cache)
        self.tile_server.start()
        self.tiles_available = len(os.listdir(tiles_dir)) > 0
        self.leaflet_available = os.path.isfile(os.path.join(here, "leaflet", "leaflet.js")) and \
            os.path.isfile(os.path.join(here, "leaflet", "leaflet.css"))


        self._build_central_widget()

    def add_aerial_survey_marker(self, lat, lon, popup_html=""):
        """Drop/update the computed ground-target marker from the Aerial
        Survey dialog on the Data map."""
        if not self.map_ready:
            return
        self.map_view.page().runJavaScript(
            f"showAerialSurveyMarker("
            f"{float(lat)}, {float(lon)}, "
            f"{json.dumps(popup_html)}"
            f");"
        )

    def clear_aerial_survey_marker(self):
        if not self.map_ready:
            return
        self.map_view.page().runJavaScript("clearAerialSurveyMarker();")

    # ----- offline map tiles ------------------------------------------------
    def tile_download_active(self):
        """True while an area download is running."""
        return (self._area_tile_thread is not None
                and self._area_tile_thread.isRunning())

    def _poll_download_request(self):
        """Detect a press of the map's SAVE control."""
        if not self.map_ready:
            return
        self.map_view.page().runJavaScript(
            "getDownloadRequest();", self._handle_download_request)

    def _handle_download_request(self, result_json):
        if not result_json:
            return
        try:
            data = json.loads(result_json)
        except (TypeError, ValueError):
            return
        seq = data.get("seq", 0)
        if seq <= 0 or seq == self._last_dl_seq:
            return
        self._last_dl_seq = seq
        self.start_area_download(data.get("bounds"))

    def start_area_download(self, map_bounds):
        """Download the map area the operator has on screen.

        Called from either map's SAVE control - the Plan window forwards to
        here rather than running a second download of its own, so there is
        only ever one tile download in flight."""
        if not map_bounds:
            return
        if self.tile_download_active():
            self.statusBar().showMessage(
                "A map download is already running - wait for it to finish")
            return
        source = TILE_SOURCES.get(ACTIVE_TILE_SOURCE)
        if source is None:
            self.log_message(
                f"Cannot download map: unknown tile source "
                f"'{ACTIVE_TILE_SOURCE}'", "error")
            return
        if source["needs_key"] and not TILE_API_KEY:
            self.log_message(
                f"Cannot download map: '{ACTIVE_TILE_SOURCE}' needs an API key"
                " - set TILE_API_KEY at the top of this file", "warning")
            return

        try:
            bounds = (float(map_bounds["south"]), float(map_bounds["north"]),
                      float(map_bounds["west"]), float(map_bounds["east"]))
        except (KeyError, TypeError, ValueError):
            return

        dialog = AreaDownloadDialog(self, bounds, self.tile_cache.count_tiles())
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return
        zmin, zmax = dialog.selected_zooms()

        total = count_tiles(bounds, zmin, zmax) * len(TILE_LAYERS)
        if total > AREA_DOWNLOAD_MAX_TILES:
            QMessageBox.warning(
                self, "Area too large",
                f"That area needs {total:,} tiles, over the "
                f"{AREA_DOWNLOAD_MAX_TILES:,} limit.\n\n"
                "Zoom in, or pick a lower detail level.")
            return

        jobs = [(layer, source[layer].replace("{key}", TILE_API_KEY), ext)
                for layer, ext in TILE_LAYERS]
        out_dir = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "map_tiles")
        os.makedirs(out_dir, exist_ok=True)

        progress = QProgressDialog(
            "Downloading map tiles...", "Cancel", 0, total, self)
        progress.setWindowTitle("Downloading map area")
        progress.setMinimumDuration(0)
        progress.setAutoClose(False)
        progress.setAutoReset(False)
        progress.canceled.connect(self._cancel_area_download)
        self._area_tile_dialog = progress

        self._area_tile_thread = TileDownloadThread(
            jobs, out_dir, bounds, zmin, zmax,
            validator=self.tile_cache.validator)
        self._rejects_before = self.tile_cache.validator.rejections
        self._area_tile_thread.progress.connect(self._on_area_tile_progress)
        self._area_tile_thread.finished_ok.connect(self._on_area_tile_finished)
        self._area_tile_thread.failed.connect(self._on_area_tile_failed)
        self._area_tile_thread.start()
        self.log_message(
            f"Downloading {total:,} map tiles (z{zmin}-{zmax}) for the "
            "visible area", "notice")

    def _cancel_area_download(self):
        if self._area_tile_thread is not None:
            self._area_tile_thread.cancel()

    def _close_area_progress(self):
        if self._area_tile_dialog is not None:
            self._area_tile_dialog.close()
            self._area_tile_dialog = None

    def _on_area_tile_progress(self, done, total, message):
        if self._area_tile_dialog is not None:
            self._area_tile_dialog.setMaximum(total)
            self._area_tile_dialog.setValue(done)
            self._area_tile_dialog.setLabelText(
                f"{done:,} / {total:,} tiles\n{message}")
        # the status bar is shared with connection messages, so do not
        # repaint it faster than an operator can read
        now = time.monotonic()
        if now - self._last_tile_status >= 0.5:
            self._last_tile_status = now
            pct = (100.0 * done / total) if total else 0.0
            self.statusBar().showMessage(
                f"Downloading offline map: {done:,}/{total:,} tiles ({pct:.0f}%)")

    def _on_area_tile_finished(self, downloaded, skipped, failed):
        self._close_area_progress()
        msg = (f"Map area saved: {downloaded:,} tiles downloaded, "
               f"{skipped:,} already present, {failed:,} failed")
        self.statusBar().showMessage(msg)
        self.log_message(msg, "warning" if failed else "success")
        self._report_tile_rejections()
        if downloaded:
            self.refresh_offline_maps()

    def _report_tile_rejections(self):
        """Say so plainly when the server was refusing rather than mapping.
        Without this the run just looks like 'lots of tiles failed'."""
        validator = self.tile_cache.validator
        rejected = validator.rejections - getattr(self, "_rejects_before", 0)
        if rejected > 0 and validator.last_reason:
            self.log_message(
                f"{rejected:,} tiles were refused by the server and NOT saved: "
                f"{validator.last_reason}", "error")

    def _on_area_tile_failed(self, message):
        self._close_area_progress()
        self.statusBar().showMessage(f"Map download stopped: {message}")
        self.log_message(f"Map area download failed: {message}", "error")
        self._report_tile_rejections()

    def _sync_offline_hint(self):
        """Show the map's hint while it is being handed grey placeholder
        tiles - the area is neither cached nor reachable right now."""
        if not self.map_ready:
            return
        show = self.tile_cache.serving_placeholders()
        if show == self._offline_hint_shown:
            return                        # only cross the JS bridge on change
        self._offline_hint_shown = show
        self.map_view.page().runJavaScript(
            f"setOfflineHint({'true' if show else 'false'});")

    def refresh_offline_maps(self):
        """Re-check the tile folder and reload both maps so newly downloaded
        tiles appear without restarting the GCS."""
        here = os.path.dirname(os.path.abspath(__file__))
        tiles_dir = os.path.join(here, "map_tiles")
        self.tiles_available = (os.path.isdir(tiles_dir)
                                and len(os.listdir(tiles_dir)) > 0)
        self._offline_hint_shown = None      # re-push after the reload
        # The reload restarts the map's own counters at zero, so Python's
        # "last seen" marks have to go back to zero too or the next press of
        # a map control looks like an old one and is dropped.
        self._last_dl_seq = 0
        self._last_goto_seq = 0
        self.map_ready = False
        self.map_view.setHtml(build_map_html())
        if self.mission_planner_window is not None:
            self.mission_planner_window.map_ready = False
            self.mission_planner_window._last_dl_seq = 0
            self.mission_planner_window._last_click_seq = 0
            self.mission_planner_window._last_drag_seq = 0
            self.mission_planner_window._last_del_seq = 0
            self.mission_planner_window.map_view.setHtml(build_plan_map_html())
            # _on_map_loaded calls sync_live_state, which redraws the drone
            # and home markers the reload just wiped
        # the marker is recreated by the reload, so re-send the last fix
        if self.drone_lat is not None:
            QTimer.singleShot(1200, lambda: self.update_position(
                self.drone_lat, self.drone_lon))
        self.log_message("Offline maps reloaded", "info")

    def _build_central_widget(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # One chrome row, not two: _build_tab_bar was folded into the
        # header, which now carries navigation and both actions too.
        root.addWidget(self._build_header())

        self.main_stack = QStackedWidget()
        self.main_stack.addWidget(self._build_data_tab())
        # Plan, Parameter and Log each open in their OWN window (see
        # _switch_tab). The main area always stays on the Data view; these
        # three are launched as separate top-level windows, in that order.
        self._tool_windows = {}          # index -> ToolWindow (lazily built)
        root.addWidget(self.main_stack, stretch=1)

        # Day/Night rebuilds this bar mid-session, so it must report the link
        # as it actually is. Hardcoding "Disconnected" told a connected
        # operator their link was gone every time they changed theme.
        status_parts = ["Connected" if self.mav_thread is not None
                        else "Disconnected"]
        if self.tiles_available:
            status_parts.append("Offline map tiles loaded")
        else:
            status_parts.append("No offline map tiles yet - they cache as you "
                                "pan, or use SAVE on the map")
        if not self.leaflet_available:
            status_parts.append("No offline map library - run download_leaflet.py once")
        self.statusBar().showMessage("  |  ".join(status_parts))
        self.setStyleSheet(dark_window_css())
        # A theme rebuild re-creates this bar while the Plan window may still
        # be open; re-apply the open-window marks to the new buttons.
        self._refresh_tab_highlights()

    # ----- Header ------------------------------------------------------------
    def _build_header(self):
        """One bar carrying everything: brand, navigation, link setup and
        the two vehicle actions. The separate tab bar that used to sit
        under this was folded in, so the chrome costs one row (76 px)
        instead of two (76 + 52).

        The placement of the two buttons on the right is deliberate.
        Connect sits WITH the fields it acts on and is styled neutrally,
        because connecting is benign and reversible. Arm sits alone past a
        divider in the far corner, and is the only red control in the bar.
        Previously the two were identical red rectangles side by side,
        which is how an operator arms a vehicle they meant to connect to.
        A corner is easy to hit on purpose - you can throw the cursor at
        the screen edge - and hard to hit by accident, because nothing is
        placed beside it.
        """
        header = QWidget()
        header.setFixedHeight(76)
        # The bar takes the window background, not PANEL: chrome should
        # recede so the brightest thing on screen is telemetry.
        header.setStyleSheet(f"background-color: {BG};")
        layout = QHBoxLayout(header)
        layout.setContentsMargins(14, 6, 14, 6)
        layout.setSpacing(0)

        # 26 px, not 32: two stacked field rows plus their spacing have to
        # fit inside the same 76 px the single row had to itself.
        FIELD_H = 26
        ACTION_H = 56          # spans both field rows

        # ---- brand ---------------------------------------------------
        # Small and in the corner. The company name and its rule are gone:
        # a header is prime horizontal space in an operational tool, and a
        # static string was spending it.
        logo_label = QLabel()
        pixmap = self._load_logo()
        if pixmap is not None:
            logo_label.setPixmap(pixmap.scaledToHeight(
                65, Qt.TransformationMode.SmoothTransformation))
        layout.addWidget(logo_label)
        layout.addSpacing(18)

        # ---- navigation ----------------------------------------------
        # Data / Plan / Parameter / Log, moved up from the deleted tab bar.
        self.tab_buttons = []
        for i, name in enumerate(["Data", "Plan", "Parameter", "Log", "Swarm"]):
            btn = QPushButton(name)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setFixedHeight(64)
            btn.setStyleSheet(self._tab_button_style(active=(i == 0)))
            btn.clicked.connect(lambda checked, idx=i: self._switch_tab(idx))
            layout.addWidget(btn)
            self.tab_buttons.append(btn)


        # Aerial Survey: icon-only button (no extra tab/screen) that opens
        # the roll/pitch/yaw -> ground-target dialog and drops a marker.
        self.aerial_survey_btn = QPushButton()
        self.aerial_survey_btn.setIcon(aerial_survey_icon())
        self.aerial_survey_btn.setIconSize(QSize(18, 18))
        self.aerial_survey_btn.setFixedSize(FIELD_H + 6, FIELD_H + 6)
        self.aerial_survey_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.aerial_survey_btn.setStyleSheet(self._neutral_button_style())
        self.aerial_survey_btn.setToolTip(
            "Aerial Survey - compute a ground target from aircraft/gimbal "
            "attitude and mark it on the map")
        self.aerial_survey_btn.clicked.connect(self.open_aerial_survey_dialog)
        layout.addSpacing(10)
        layout.addWidget(self.aerial_survey_btn)
        # Settings: a gear after the Aerial Survey button, ending the
        # navigation group. Icon-only, sized and styled like that button.
        self.settings_btn = QPushButton()
        self.settings_btn.setIconSize(QSize(18, 18))
        self.settings_btn.setFixedSize(FIELD_H + 6, FIELD_H + 6)
        self.settings_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.settings_btn.setToolTip("Settings")
        self.settings_btn.clicked.connect(self.open_settings)
        self._style_settings_button(open_=False)
        layout.addSpacing(6)
        layout.addWidget(self.settings_btn)

        layout.addStretch()

        # ---- vehicle interface selector -----------------------------
        # Beside the link it describes: which interface is on screen, what
        # the link says the vehicle is, and whether the two agree.
        layout.addWidget(self._build_vehicle_selector(FIELD_H))
        layout.addSpacing(14)

        # ---- connection cluster -------------------------------------
        # Two stacked rows sharing one column:
        #   row 1: Type
        #   row 2: COM + Baud (Serial) or IP + Port (TCP/UDP)
        # The second row is a QStackedWidget, so only the fields that apply
        # to the chosen Type are ever shown.
        conn_col = QVBoxLayout()
        conn_col.setSpacing(4)
        conn_col.setContentsMargins(0, 0, 0, 0)

        type_row = QHBoxLayout()
        type_row.setSpacing(6)
        type_row.setContentsMargins(0, 0, 0, 0)
        type_row.addWidget(self._field_label("Type"))
        self.conn_type_combo = QComboBox()
        self.conn_type_combo.addItems(
            ["Serial (COM + Baud)", "Network (TCP)", "Network (UDP)"])
        self.conn_type_combo.setCurrentIndex(1)
        self.conn_type_combo.setFixedHeight(FIELD_H)
        self.conn_type_combo.setStyleSheet(self._combo_style())
        self.conn_type_combo.currentIndexChanged.connect(
            self._on_conn_type_changed)
        type_row.addWidget(self.conn_type_combo, stretch=1)
        conn_col.addLayout(type_row)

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
        # Pack left. Without this the row spreads its fields across the
        # whole column and COM ends up nowhere near Baud.
        serial_row.addStretch()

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
        net_row.addStretch()

        self.conn_fields_stack = QStackedWidget()
        self.conn_fields_stack.setFixedHeight(FIELD_H)
        self.conn_fields_stack.addWidget(serial_page)   # index 0
        self.conn_fields_stack.addWidget(net_page)      # index 1
        # size the stack to whichever page is wider so nothing clips
        self.conn_fields_stack.setMinimumWidth(
            max(serial_page.sizeHint().width(),
                net_page.sizeHint().width()))
        conn_col.addWidget(self.conn_fields_stack)

        # The column has to be a WIDGET with a fixed width, not a bare
        # layout. Added as a layout it soaks up all the free space the
        # stretch above hands out, and the Type combo grows to about a
        # third of the window while IP and Port drift apart.
        conn_widget = QWidget()
        conn_widget.setLayout(conn_col)
        conn_widget.setFixedWidth(318)
        layout.addWidget(conn_widget)
        layout.addSpacing(10)

        # ---- Connect over Arm ----------------------------------------
        # Both are setFixedSize, and that is the point rather than a
        # detail. Their labels change length as they work - "Connect" ->
        # "Connecting..." -> "Disconnect", "Arm" -> "Disarm" - and with
        # size-to-content buttons the column re-widths on every state
        # change, so clicking one visibly shifts the other underneath the
        # cursor. Fixed width pins both: pressing either can never move
        # the other.
        BTN_W = 96
        btn_col = QVBoxLayout()
        btn_col.setSpacing(4)
        btn_col.setContentsMargins(0, 0, 0, 0)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.connect_btn.setFixedSize(BTN_W, FIELD_H)
        self.connect_btn.setStyleSheet(self._neutral_button_style())
        btn_col.addWidget(self.connect_btn)

        # ONE button: arms when disarmed, disarms when armed. Label and
        # colour always advertise the ACTION a click performs, driven by
        # the real armed state from HEARTBEAT (_refresh_arm_button).
        self.arm_btn = QPushButton("Arm")
        self.arm_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.arm_btn.clicked.connect(self.toggle_arm)
        self.arm_btn.setFixedSize(BTN_W, FIELD_H)
        btn_col.addWidget(self.arm_btn)
        self._refresh_arm_button()

        btn_widget = QWidget()
        btn_widget.setLayout(btn_col)
        btn_widget.setFixedSize(BTN_W, ACTION_H)
        layout.addWidget(btn_widget)

        self._on_conn_type_changed(self.conn_type_combo.currentIndex())
        return header

    # ----- VTOL / Copter interface selector -----------------------------
    def _build_vehicle_selector(self, field_h):
        """Two stacked rows, matching the connection cluster beside it:

            row 1:  Vehicle  [ VTOL | Copter / Drone ]
            row 2:  [AUTO]  <detected vehicle / warning>

        The pair is a segmented control: the interface on screen is the
        filled-gold half. AUTO is lit while the interface follows the
        connected vehicle; picking either half by hand turns it off, and
        pressing it hands control back to detection.
        """
        col = QVBoxLayout()
        col.setSpacing(4)
        col.setContentsMargins(0, 0, 0, 0)

        row1 = QHBoxLayout()
        row1.setSpacing(0)
        row1.setContentsMargins(0, 0, 0, 0)
        row1.addWidget(self._field_label("Vehicle"))
        row1.addSpacing(6)
        self.vehicle_buttons = {}
        for key, text in (("vtol", "VTOL"), ("copter", "Copter / Drone")):
            btn = QPushButton(text)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setFixedHeight(field_h)
            btn.setMinimumWidth(64 if key == "vtol" else 112)
            btn.clicked.connect(
                lambda checked, k=key: self.select_interface_manually(k))
            row1.addWidget(btn)
            self.vehicle_buttons[key] = btn
        row1.addStretch()
        col.addLayout(row1)

        row2 = QHBoxLayout()
        row2.setSpacing(6)
        row2.setContentsMargins(0, 0, 0, 0)
        self.vehicle_auto_btn = QPushButton("AUTO")
        self.vehicle_auto_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.vehicle_auto_btn.setFixedSize(52, field_h - 4)
        self.vehicle_auto_btn.clicked.connect(self.return_to_auto_selection)
        row2.addSpacing(8)
        row2.addWidget(self.vehicle_auto_btn)
        self.vehicle_status_label = QLabel("")
        self.vehicle_status_label.setFixedHeight(field_h)
        row2.addWidget(self.vehicle_status_label, stretch=1)
        col.addLayout(row2)

        widget = QWidget()
        widget.setLayout(col)
        widget.setFixedWidth(262)
        self._refresh_vehicle_selector()
        return widget

    @staticmethod
    def _vehicle_button_style(active, warn, side):
        """One half of the segmented VTOL | Copter control. Active is a gold
        fill (gold = "this is the one that is up" across the app); active
        but NOT the connected vehicle turns the warning amber and keeps
        the fill, so it is still obvious which interface is showing."""
        radius = ("border-top-left-radius: 4px; border-bottom-left-radius: 4px;"
                  " border-top-right-radius: 0; border-bottom-right-radius: 0;"
                  if side == "left" else
                  "border-top-right-radius: 4px; border-bottom-right-radius: 4px;"
                  " border-top-left-radius: 0; border-bottom-left-radius: 0;"
                  " border-left: none;")
        if active:
            colour = INTERFACE_WARN if warn else HIT_GOLD
            hover = "#F29B45" if warn else "#E5C43A"
            return (f"QPushButton {{ background-color: {colour};"
                    f" color: #12100F; border: 1px solid {colour}; {radius}"
                    f" padding: 0 10px; font-size: 12px; font-weight: bold; }}"
                    f"QPushButton:hover {{ background-color: {hover}; }}")
        return (f"QPushButton {{ background-color: transparent;"
                f" color: {TEXT_MUTED}; border: 1px solid {PANEL_EDGE};"
                f" {radius} padding: 0 10px; font-size: 12px; }}"
                f"QPushButton:hover {{ background-color: {PANEL};"
                f" color: {TEXT}; }}")

    def _vehicle_auto_style(self, auto):
        if auto:
            return (f"QPushButton {{ background-color: rgba(212,176,46,40);"
                    f" color: {HIT_GOLD}; border: 1px solid {HIT_GOLD};"
                    f" border-radius: 4px; font-size: 10px;"
                    f" font-weight: bold; letter-spacing: 1px; }}")
        return (f"QPushButton {{ background-color: transparent;"
                f" color: {TEXT_MUTED}; border: 1px solid {PANEL_EDGE};"
                f" border-radius: 4px; font-size: 10px; letter-spacing: 1px; }}"
                f"QPushButton:hover {{ color: {TEXT};"
                f" border: 1px solid {TEXT_MUTED}; }}")

    def _detected_vehicle_text(self):
        """How the detected vehicle is named to the operator."""
        det = self.detected_vehicle_type
        if det in VEHICLE_PROFILES:
            return VEHICLE_PROFILES[det]["label"]
        if det == "unsupported":
            fam = self.detected_vehicle_family or "unknown"
            return fam.replace("type_", "MAV_TYPE ")
        return None

    def interface_mismatch(self):
        """True while a vehicle is identified on the link and it is not
        the one the displayed interface flies (including a vehicle neither
        interface supports). The displayed interface is then a preview and
        its flight commands are disabled."""
        if self.mav_thread is None or self.detected_vehicle_type is None:
            return False
        return self.detected_vehicle_type != self.selected_interface

    def _refresh_vehicle_selector(self):
        """Restyle the selector, the map warning and every flight control
        from the three state fields. The single place that does, so the
        header, the banner and the enabled state cannot disagree."""
        if not hasattr(self, "vehicle_buttons"):
            return
        mismatch = self.interface_mismatch()
        for key, btn in self.vehicle_buttons.items():
            btn.setStyleSheet(self._vehicle_button_style(
                active=(key == self.selected_interface),
                warn=mismatch, side="left" if key == "vtol" else "right"))
            btn.setToolTip(
                f"Show the {VEHICLE_PROFILES[key]['label']} interface. Changes "
                "what the GCS displays only - the flight controller is never "
                "reconfigured.")
        auto = self.selection_mode == "auto"
        self.vehicle_auto_btn.setStyleSheet(self._vehicle_auto_style(auto))
        self.vehicle_auto_btn.setToolTip(
            "Automatic: the interface follows the connected vehicle" if auto
            else "Manual selection - click to return to automatic "
                 "(follow the connected vehicle)")

        shown = VEHICLE_PROFILES[self.selected_interface]["label"]
        detected = self._detected_vehicle_text()
        if self.mav_thread is None:
            text, colour = "\u25CF No vehicle connected", TEXT_MUTED
        elif detected is None:
            text, colour = "\u25CF Identifying vehicle...", TEXT_MUTED
        elif self.detected_vehicle_type == "unsupported":
            text, colour = f"\u26A0 {detected}: not supported", INTERFACE_WARN
        elif mismatch:
            text, colour = (f"\u26A0 {detected} detected - {shown} preview",
                            INTERFACE_WARN)
        else:
            text, colour = f"\u25CF {detected} detected", LINK_GREEN
        self.vehicle_status_label.setText(text)
        self.vehicle_status_label.setStyleSheet(
            f"color: {colour}; font-size: 11px; background: transparent;"
            f" border: none;{' font-weight: bold;' if mismatch else ''}")
        self.vehicle_status_label.setToolTip(
            f"Displayed interface: {shown} ({'automatic' if auto else 'manual'})"
            f"\nDetected vehicle: {detected or 'none'}"
            + (f" (system ID {self.detected_vehicle_id[0]})"
               if self.detected_vehicle_id else ""))

        banner = getattr(self, "interface_banner", None)
        if banner is not None:
            if mismatch:
                if self.detected_vehicle_type == "unsupported":
                    body = (f"The connected vehicle ({detected}) is not a VTOL "
                            "or a Copter. Flight commands are disabled.")
                else:
                    body = (f"Connected vehicle is a {detected}. {shown} flight "
                            f"commands are disabled - select {detected} or "
                            "AUTO to fly.")
                banner.setText(f"\u26A0  {shown.upper()} INTERFACE - PREVIEW "
                               f"ONLY.  {body}")
                banner.show()
            else:
                banner.hide()
            if hasattr(self, "map_container"):
                self.map_container._place_overlay_boxes()

        self._apply_flight_control_lock()
        if hasattr(self, "map_view"):
            self._apply_map_glyph()

    def _apply_flight_control_lock(self):
        """Enable the displayed interface's flight controls only when it
        matches the connected vehicle. Hidden interface's controls are
        disabled too: they are never on screen, and must not be reachable
        through a stale reference either."""
        mismatch = self.interface_mismatch()
        for profile, buttons in self.mode_buttons_by_profile.items():
            enabled = (profile == self.selected_interface and not mismatch)
            for btns in buttons.values():
                for btn in btns:
                    btn.setEnabled(enabled)
            for w in getattr(self, "takeoff_buttons", {}).get(profile, ()):
                w.setEnabled(enabled)
        self._refresh_mode_highlight()
        self._refresh_arm_button()

    def flight_command_allowed(self, what, interface=None):
        """The GUI half of the command lock (mavlink_thread re-checks the
        same thing against the vehicle at send time). True if `what`, a
        command built for `interface` (default: the one on screen), may go
        to the connected vehicle. Explains itself when it says no."""
        interface = interface or self.selected_interface
        det = self.detected_vehicle_type
        if self.mav_thread is not None and det == interface:
            return True
        if self.mav_thread is None:
            reason = "not connected"
        elif det is None:
            reason = "the connected vehicle has not been identified yet"
        elif det == "unsupported":
            reason = (f"the connected vehicle ({self._detected_vehicle_text()})"
                      " is not supported by this interface")
        else:
            reason = (f"the connected vehicle is a "
                      f"{VEHICLE_PROFILES[det]['label']}, not a "
                      f"{VEHICLE_PROFILES[interface]['label']}")
        msg = f"{what} blocked: {reason}"
        self.statusBar().showMessage(msg)
        if self.mav_thread is not None:
            self.log_message(msg, "warning")
        return False

    def select_interface_manually(self, interface):
        """Header button press. Display only - nothing is sent."""
        self.selection_mode = "manual"
        # Remember WHICH vehicle the choice was made on, so it survives a
        # link dropout of that same aircraft but not a different one
        # arriving on the port.
        self._manual_vehicle_id = self.detected_vehicle_id
        self._set_interface(interface, reason="manual")

    def return_to_auto_selection(self):
        """AUTO: hand interface choice back to vehicle detection."""
        was_manual = self.selection_mode == "manual"
        self.selection_mode = "auto"
        self._manual_vehicle_id = None
        if self.detected_vehicle_type in VEHICLE_PROFILES:
            self._set_interface(self.detected_vehicle_type, reason="auto")
        else:
            self._refresh_vehicle_selector()
        if was_manual:
            self.log_message("Interface selection: automatic", "info")

    def _set_interface(self, interface, reason="auto"):
        """Show the VTOL or the Copter interface. Swaps the control panes,
        the top telemetry strip, the horizon's profile and the map icon;
        the link, the camera and every window stay as they are."""
        if interface not in VEHICLE_PROFILES:
            return
        changed = interface != self.selected_interface
        self.selected_interface = interface
        self.mode_buttons = self.mode_buttons_by_profile[interface]
        if hasattr(self, "actions_panels"):
            self._apply_interface_widgets()
        if changed:
            label = VEHICLE_PROFILES[interface]["label"]
            how = "manual" if reason == "manual" else "automatic"
            self.log_message(f"Interface: {label} ({how})", "info")
            self.statusBar().showMessage(
                f"{label} interface ({how}) - display only, the flight "
                "controller is not changed")
        self._refresh_vehicle_selector()

    def _apply_interface_widgets(self):
        """Put the selected interface's widgets on the Data view."""
        prof = self.selected_interface
        mc = self.map_container
        old_actions, old_modes = self.actions_panel, self.flight_modes_panel
        new_actions, new_modes = (self.actions_panels[prof],
                                  self.modes_panels[prof])
        if new_actions is not old_actions:
            # Carry the operator's open/closed choice for each pane across.
            actions_open = not old_actions.isHidden()
            modes_open = not old_modes.isHidden()
            old_actions.hide()
            old_modes.hide()
            self.actions_panel, self.flight_modes_panel = new_actions, new_modes
            mc.actions_panel, mc.modes_panel = new_actions, new_modes
            new_actions.setVisible(actions_open)
            new_modes.setVisible(modes_open)
            mc.place_control_panels()
        self.takeoff_alt_edit = self.takeoff_alt_edits[prof]
        self.flight_box = self.flight_boxes[prof]
        mc.set_flight_box(self.flight_box)
        self.horizon_widget.update_field(profile=prof)
        self._apply_map_glyph()

    def map_glyph(self):
        """The aircraft drawn on the maps. The marker is live telemetry of
        a real aircraft, so once the link has identified one it is drawn
        as what it IS, even while the other interface is being previewed;
        with nothing identified it follows the interface on screen."""
        det = self.detected_vehicle_type
        prof = det if det in VEHICLE_PROFILES else self.selected_interface
        return VEHICLE_PROFILES[prof]["glyph"]

    def map_glyph_drawn(self):
        """The artwork drawn on the maps (assets/<glyph>.svg). The copter's
        is the team's animated drawing: its propellers always spin."""
        return self.map_glyph()

    def _apply_map_glyph(self):
        glyph = self.map_glyph_drawn()
        if getattr(self, "map_ready", False):
            self.map_view.page().runJavaScript(f"setDroneGlyph('{glyph}');")
        if getattr(self, "mission_planner_window", None) is not None:
            self.mission_planner_window.set_drone_glyph(glyph)

    def _on_vehicle_identity(self, data):
        """Telemetry carried vehicle / sysid / mav_type. Re-detect, then
        apply the selection rules:
          - automatic: show the detected vehicle's interface;
          - manual, same vehicle (a re-dial of the aircraft the choice was
            made on): keep the operator's choice;
          - manual, a different vehicle: back to automatic.
        """
        for key in ("vehicle", "sysid", "mav_type"):
            if key in data:
                self._vehicle_tele[key] = data[key]
        family = self._vehicle_tele.get("vehicle")
        if not family:
            return
        vid = (self._vehicle_tele.get("sysid"),
               self._vehicle_tele.get("mav_type"))
        detected = interface_for_vehicle(family) or "unsupported"
        if (detected, vid) == (self.detected_vehicle_type,
                               self.detected_vehicle_id):
            return
        self.detected_vehicle_type = detected
        self.detected_vehicle_family = family
        self.detected_vehicle_id = vid
        self.log_message(
            f"Vehicle identified: {self._detected_vehicle_text()} "
            f"(type {family}, system ID {vid[0]})", "notice")
        if self.selection_mode == "manual" and vid != self._manual_vehicle_id:
            self.selection_mode = "auto"
            self._manual_vehicle_id = None
            self.log_message("A different vehicle is connected - interface "
                             "selection returned to automatic", "warning")
        if (self.selection_mode == "auto"
                and detected in VEHICLE_PROFILES):
            self._set_interface(detected, reason="auto")
        else:
            self._refresh_vehicle_selector()
            if self.interface_mismatch():
                self.log_message(
                    f"{VEHICLE_PROFILES[self.selected_interface]['label']} "
                    f"interface does not match the connected "
                    f"{self._detected_vehicle_text()} - its flight commands "
                    "are disabled", "warning")

    def _clear_vehicle_detection(self):
        """The link is down: nothing is identified until the next heartbeat.
        The manual choice and the vehicle it was made on are kept, so a
        re-dial of the same aircraft finds the operator's view unchanged."""
        self.detected_vehicle_type = None
        self.detected_vehicle_family = None
        self.detected_vehicle_id = None
        self._vehicle_tele = {}
        self._refresh_vehicle_selector()

    def _refresh_connect_button(self, state):
        """The one place that styles the Connect button, so its states
        cannot drift apart the way they would with four call sites each
        setting the text inline.

        Green marks the STATE (link up), not the action - the label at
        that point reads "Disconnect". That is the usual convention for a
        status control, and it matches the Arm button beside it, which is
        likewise coloured for the state it is in rather than for the click
        it invites.

        Outlined rather than filled. A solid green block would put a
        second saturated colour next to Arm, and exactly one control in
        this header should look like it commands the aircraft.

        "reconnecting" gets gold, not green: the link is DOWN and being
        re-dialled at that moment, and showing green through a dropout
        would tell the operator their instruments are live while the
        numbers behind them are frozen.
        """
        if state == "connected":
            self.connect_btn.setText("Disconnect")
            self.connect_btn.setStyleSheet(
                f"QPushButton {{ background-color: rgba(63,168,95,40);"
                f" color: {LINK_GREEN}; border: 1px solid {LINK_GREEN};"
                f" border-radius: 4px; font-size: 12px;"
                f" font-weight: bold; }}"
                f"QPushButton:hover {{ background-color: rgba(63,168,95,80); }}")
        elif state == "reconnecting":
            self.connect_btn.setText("Disconnect")
            self.connect_btn.setStyleSheet(
                f"QPushButton {{ background-color: transparent;"
                f" color: {HIT_GOLD}; border: 1px solid {HIT_GOLD};"
                f" border-radius: 4px; font-size: 12px; }}"
                f"QPushButton:hover {{ background-color: {PANEL}; }}")
        elif state == "connecting":
            self.connect_btn.setText("Connecting...")
            self.connect_btn.setStyleSheet(self._neutral_button_style())
        else:
            self.connect_btn.setText("Connect")
            self.connect_btn.setStyleSheet(self._neutral_button_style())

    def _neutral_button_style(self):
        """A button that does something reversible and harmless. Outlined,
        never filled: filled means red now, and red means the aircraft."""
        return (
            f"QPushButton {{ background-color: transparent; color: {TEXT};"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 4px;"
            f" font-size: 12px; }}"
            f"QPushButton:hover {{ background-color: {PANEL};"
            f" border: 1px solid {TEXT_MUTED}; }}"
            f"QPushButton:pressed {{ background-color: #17140F; }}"
        )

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
            f"QTableWidget QComboBox {{ background-color: {PANEL}; color: {TEXT};"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 4px;"
            f" padding: 2px 4px; font-size: 11px; }}"
            f"QTableWidget QComboBox QAbstractItemView {{ background-color: {PANEL};"
            f" color: {TEXT}; selection-background-color: {HIT_RED};"
            f" selection-color: white; border: 1px solid {PANEL_EDGE};"
            f" outline: none; }}"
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
    # ----- Log tab: scrolling message log ---------------------------------
    def _build_log_tab(self):
        """A simple, read-only log screen. Every notable event the GUI
        already receives - connection changes, mode changes, arm/disarm,
        mission actions, and status messages from the vehicle - is written
        here with a timestamp and a severity colour, newest at the bottom.

        This is display-only: it shows what happened, it does not command
        anything."""
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.setContentsMargins(12, 12, 12, 12)
        outer.setSpacing(8)

        # header row: title + filter + controls
        top = QHBoxLayout()
        title = QLabel("Event Log")
        title.setStyleSheet(f"color: {TEXT}; font-size: 15px; font-weight: bold;")
        top.addWidget(title)
        top.addStretch()

        top.addWidget(self._field_label("Show"))
        self.log_filter_combo = QComboBox()
        self.log_filter_combo.addItems(["All", "Info+", "Warnings+", "Errors only"])
        self.log_filter_combo.setStyleSheet(self._combo_style())
        self.log_filter_combo.setFixedHeight(28)
        self.log_filter_combo.currentIndexChanged.connect(self._reapply_log_filter)
        top.addWidget(self.log_filter_combo)

        self.log_autoscroll_chk = QCheckBox("Auto-scroll")
        self.log_autoscroll_chk.setChecked(True)
        self.log_autoscroll_chk.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px;")
        top.addWidget(self.log_autoscroll_chk)

        clear_btn = QPushButton("Clear")
        clear_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        clear_btn.setFixedHeight(28)
        clear_btn.setStyleSheet(self._tab_button_style(active=False))
        clear_btn.clicked.connect(self._clear_log)
        top.addWidget(clear_btn)

        save_btn = QPushButton("Save to File")
        save_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        save_btn.setFixedHeight(28)
        save_btn.setStyleSheet(self._tab_button_style(active=False))
        save_btn.clicked.connect(self._save_log)
        top.addWidget(save_btn)

        outer.addLayout(top)

        # the log view itself
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(5000)   # cap memory
        self.log_view.setStyleSheet(
            f"QPlainTextEdit {{ background-color: #14110D; color: {TEXT};"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 6px;"
            f" font-family: 'Consolas','DejaVu Sans Mono',monospace;"
            f" font-size: 12px; padding: 6px; }}")
        outer.addWidget(self.log_view, stretch=1)

        # Preserve any records collected before this window existed (or from
        # a previous open), so closing/reopening the Log window keeps history.
        prior = getattr(self, "_log_records", None)
        self._log_records = prior if prior else []
        self._log_min_severity = 0       # index from the filter combo

        if self._log_records:
            for ts, severity, text in self._log_records:
                self._render_log_line(ts, severity, text)
        else:
            self.log_message("GUI started", "info")
        return page

    # severities: 0 debug/info, 1 notice, 2 warning, 3 error - higher = worse
    _LOG_COLOURS = {
        "debug":   "#7A8290",
        "info":    "#C7CDD6",
        "notice":  "#4D9FDC",
        "success": "#37C871",
        "warning": "#F5A623",
        "error":   "#E5484D",
    }
    _LOG_RANK = {"debug": 0, "info": 0, "notice": 1, "success": 1,
                 "warning": 2, "error": 3}
    # filter combo index -> minimum rank shown
    _LOG_FILTER_MIN = {0: -1, 1: 0, 2: 2, 3: 3}

    def log_message(self, text, severity="info"):
        """Central sink: append one timestamped line to the event log.
        Safe to call before the Log tab is built (records are buffered)."""
        ts = time.strftime("%H:%M:%S")
        if not hasattr(self, "_log_records"):
            # tab not built yet - stash so nothing is lost
            self._pending_log = getattr(self, "_pending_log", [])
            self._pending_log.append((ts, severity, text))
            return
        # flush anything buffered before the tab existed
        if getattr(self, "_pending_log", None):
            pending, self._pending_log = self._pending_log, []
            for p in pending:
                self._log_records.append(p)
                self._render_log_line(*p)
        self._log_records.append((ts, severity, text))
        self._render_log_line(ts, severity, text)

    def _render_log_line(self, ts, severity, text):
        # The record is already in _log_records, and _build_log_tab replays
        # that list on open - so when there is no view to draw into (window
        # never opened, or dropped by a theme rebuild) we simply skip.
        if not hasattr(self, "log_view"):
            return
        rank = self._LOG_RANK.get(severity, 0)
        if rank < getattr(self, "_log_min_severity", 0):
            return
        colour = self._LOG_COLOURS.get(severity, self._LOG_COLOURS["info"])
        tag = severity.upper()
        safe = (text.replace("&", "&amp;").replace("<", "&lt;")
                    .replace(">", "&gt;"))
        html = (f'<span style="color:#6C7480;">{ts}</span> '
                f'<span style="color:{colour};font-weight:bold;">'
                f'[{tag}]</span> '
                f'<span style="color:{colour};">{safe}</span>')
        self.log_view.appendHtml(html)
        if getattr(self, "log_autoscroll_chk", None) and \
                self.log_autoscroll_chk.isChecked():
            bar = self.log_view.verticalScrollBar()
            bar.setValue(bar.maximum())

    def _reapply_log_filter(self):
        idx = self.log_filter_combo.currentIndex()
        self._log_min_severity = self._LOG_FILTER_MIN.get(idx, -1)
        self.log_view.clear()
        for ts, severity, text in self._log_records:
            self._render_log_line(ts, severity, text)

    def _clear_log(self):
        self._log_records = []
        self.log_view.clear()
        self.log_message("Log cleared", "info")

    def _save_log(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Save event log",
            time.strftime("event_log_%Y%m%d_%H%M%S.txt"),
            "Text files (*.txt);;All files (*)")
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as fh:
                for ts, severity, text in self._log_records:
                    fh.write(f"{ts} [{severity.upper()}] {text}\n")
            self.log_message(f"Log saved to {path}", "success")
        except OSError as e:
            self.log_message(f"Could not save log: {e}", "error")

    def _tab_button_style(self, active, open_window=False):
        """Navigation reads as plain text with a rule under the live one,
        not as filled pills. The pills used to be red, which put the same
        colour on a tab change and on the control that arms the aircraft;
        red now appears exactly once in the header, on Arm.

        Every state keeps a 2 px bottom border - transparent when there is
        nothing to mark - so switching tabs never shifts the row by two
        pixels.
        """
        if active:
            return (
                f"QPushButton {{ background-color: transparent; color: {TEXT};"
                f" border: none; border-bottom: 2px solid {HIT_RED};"
                f" padding: 0 14px; font-size: 12px; font-weight: bold; }}"
            )
        if open_window:
            # This tab's window is open (possibly minimized): gold, so it
            # reads as "already up" without being confused either with the
            # Data view the main area is showing or with a vehicle command.
            return (
                f"QPushButton {{ background-color: transparent; color: {HIT_GOLD};"
                f" border: none; border-bottom: 2px solid {HIT_GOLD};"
                f" padding: 0 14px; font-size: 12px; }}"
                f"QPushButton:hover {{ color: {TEXT}; }}"
            )
        return (
            f"QPushButton {{ background-color: transparent; color: {TEXT_MUTED};"
            f" border: none; border-bottom: 2px solid transparent;"
            f" padding: 0 14px; font-size: 12px; }}"
            f"QPushButton:hover {{ color: {TEXT}; }}"
        )

    def _switch_tab(self, index):
        # index 0 = Data: the only real in-app view. It stays shown behind
        # everything else. Indexes 1/2/3 (Plan/Parameter/Log) are ACTIONS
        # that launch their own windows and leave the Data view in place.
        if index == 0:
            self.main_stack.setCurrentIndex(0)
            self._refresh_tab_highlights()
            return
        self._open_tool_window(index)
        self._refresh_tab_highlights()

    def _tool_window_for(self, index):
        """The window a tab launches, or None if it was never built."""
        if index == 1:
            return getattr(self, "mission_planner_window", None)
        if index == 4:
            return getattr(self, "_swarm_window", None)
        return getattr(self, "_tool_windows", {}).get(index)

    def _refresh_tab_highlights(self):
        """Data is always what the main area shows, so it stays filled. Plan /
        Parameter / Log are outlined while their own window is open - a
        minimized window still counts as open, and clicking its tab is how the
        operator gets it back."""
        for i, btn in enumerate(self.tab_buttons):
            win = self._tool_window_for(i)
            btn.setStyleSheet(self._tab_button_style(
                active=(i == 0),
                open_window=win is not None and win.isVisible()))

    def _open_tool_window(self, index):
        """Plan / Parameter / Log open as separate top-level windows.
        Built lazily on first use, then reused (and just re-shown)."""
        if index == 1:
            # Plan keeps its dedicated MissionPlannerWindow
            self.open_mission_planner()
            return
        if index == 4:
            self.open_swarm()
            return
        win = self._tool_windows.get(index)
        if win is None:
            if index == 2:
                content = self._build_parameter_tab()
                title = "HIT - Parameters"
            else:   # index == 3
                content = self._build_log_tab()
                title = "HIT - Event Log"
            win = ToolWindow(title, content, self)
            self._tool_windows[index] = win
        # The window may be minimised on the taskbar or buried behind the main
        # window; either way the tab button brings it back.
        present_window(win)
        if index == 2:
            self._auto_load_parameters()

    def open_swarm(self):
        """The Swarm window: several drones over their own links, separate
        from the single-vehicle connection in this header. Built on first
        use, then re-shown; it keeps running while hidden so the fleet stays
        supervised (see swarm_window.py)."""
        win = getattr(self, "_swarm_window", None)
        if win is None:
            from swarm_window import SwarmWindow   # imported on demand
            win = SwarmWindow(self)
            self._swarm_window = win
        present_window(win)

    def _auto_load_parameters(self):
        """Pull the vehicle's parameters the first time the Parameter window is
        opened on a live link, so the operator does not have to find Refresh to
        see an empty table's contents. Skipped once anything is cached or
        staged: reopening the window must never restart a download that has
        already run, nor discard typed-but-unwritten edits."""
        if self.mav_thread is None:
            return
        if self.last_known_params or self.pending_params:
            return
        self.refresh_parameters()

    def toggle_arm(self):
        """One button for both actions: what it does depends on the
        vehicle's real armed state, so the operator never has to pick
        between two buttons (or hit the wrong one)."""
        if self.armed:
            self.send_disarm()
        else:
            self.send_arm()

    @staticmethod
    def _status_line_style(color, bold=False):
        """The one look both readouts under the action buttons share:
        plain 9 px text on the bar itself, no chip and no border. Anything
        button-shaped beside a real button invites a click, and one of
        these buttons arms the aircraft."""
        return (f"color: {color}; font-size: 11px; background: transparent;"
                f" border: none; padding: 0 6px;"
                f"{' font-weight: bold;' if bold else ''}")

    def _set_link_status(self, text, active=False):
        """The line under the Connect button. One styling point, so the
        four states it can show cannot drift apart."""
        if not hasattr(self, "connect_status_label"):
            return
        self.connect_status_label.setText("\u25CF " + text)
        self.connect_status_label.setStyleSheet(self._status_line_style(
            HIT_GOLD if active else TEXT_MUTED))

    def _set_arm_status(self, armed):
        """The line under the Arm button, matching the link readout above
        it in size and shape. The only place that styles it, so the state
        cannot drift between startup, a disconnect and a telemetry update
        - it used to be written inline in all three.

        Armed gets a colour of its own: red, fixed rather than themed,
        because the bar stays dark in both Day and Night and 'is it
        armed?' should not be answered in a different colour by daylight.
        The horizon carries the loud version of this state (a filled
        badge and a red border); here it stays a quiet line, because the
        control that changes it is 4 px away."""
        if not hasattr(self, "arm_status_label"):
            return
        if armed is None:
            text, color, bold = "No data", TEXT_MUTED, False
        elif armed:
            text, color, bold = "ARMED", "#FF6B6B", True
        else:
            text, color, bold = "Disarmed", TEXT_MUTED, False
        self.arm_status_label.setText("\u25CF " + text)
        self.arm_status_label.setStyleSheet(
            self._status_line_style(color, bold))

    def _refresh_arm_button(self):
        """Keep the single button showing what a click will DO next: an
        armed vehicle offers 'Disarm'. Colour follows too - gold while
        armed (the state that needs attention), red when it will arm."""
        if not hasattr(self, "arm_btn"):
            return
        # Arming from an interface that does not match the vehicle is
        # locked (the interface is a preview). Disarm never is: it is safe
        # for every airframe and must always be one click away.
        locked = (not self.armed) and self.interface_mismatch()
        self.arm_btn.setEnabled(not locked)
        self.arm_btn.setToolTip(
            "Arming is disabled: the interface on screen does not match the "
            "connected vehicle" if locked else "")
        if locked:
            self.arm_btn.setText("Arm")
            self.arm_btn.setStyleSheet(
                f"QPushButton {{ background-color: #2A2624; color: #6E6762;"
                f" padding: 0px; border: 1px solid {PANEL_EDGE};"
                f" border-radius: 4px; font-size: 12px; font-weight: bold; }}")
            return
        if self.armed:
            self.arm_btn.setText("Disarm")
            self.arm_btn.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_GOLD}; color: #12100F;"
                f" padding: 0px; border-radius: 4px; font-size: 12px;"
                f" font-weight: bold; }}"
                f"QPushButton:hover {{ background-color: #E5C43A; }}")
        else:
            self.arm_btn.setText("Arm")
            self.arm_btn.setStyleSheet(
                f"QPushButton {{ background-color: {HIT_RED}; color: {TEXT};"
                f" padding: 0px; border-radius: 4px; font-size: 12px;"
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
        # same 1 Hz beat, and it is a plain in-process attribute read
        self._sync_offline_hint()

    def _store_map_layer(self, name):
        if name in ("street", "satellite"):
            self.current_layer = name

    def _poll_goto_request(self):
        """Detect a new right-click 'Go to this position' on the Data map."""
        if not self.map_ready:
            return
        self.map_view.page().runJavaScript(
            "getGotoRequest();", self._handle_goto_request)

    def _handle_goto_request(self, result_json):
        if not result_json:
            return
        try:
            data = json.loads(result_json)
        except (TypeError, ValueError):
            return
        seq = data.get("seq", 0)
        if seq <= 0 or seq == getattr(self, "_last_goto_seq", 0):
            return
        self._last_goto_seq = seq
        self._send_goto(data["lat"], data["lon"])

    def _clear_goto_marker(self):
        """Take the green target back off the map.

        The marker is dropped by the map's own click handler so the
        operator sees the point acknowledged instantly rather than after
        the 300 ms poll. That means it is on screen BEFORE this method has
        decided whether the command can actually be sent - so every path
        that declines to send has to remove it again, or the map shows a
        target the aircraft was never told about.
        """
        if getattr(self, "map_ready", False):
            self.map_view.page().runJavaScript("clearGotoMarker();")

    def _send_goto(self, lat, lon):
        """Command the vehicle to fly to a clicked position (GUIDED)."""
        if self.mav_thread is None:
            self._clear_goto_marker()
            self.statusBar().showMessage("Cannot go to position: not connected")
            return
        if not self.flight_command_allowed("Go to position"):
            self._clear_goto_marker()
            return
        interface = self.selected_interface
        if not self.armed:
            self._clear_goto_marker()
            self.statusBar().showMessage("Cannot go to position: vehicle is not armed")
            return
        # goto holds the current altitude (relative). Fall back to 20 m if
        # altitude has not been reported yet.
        alt = getattr(self, "drone_alt", None)
        if not isinstance(alt, (int, float)) or alt <= 0:
            alt = 20.0

        mode_note = ""
        if self.current_mode_name and self.current_mode_name != "GUIDED":
            mode_note = (f"\n\nVehicle is in {self.current_mode_name} mode. "
                         "Go-to requires GUIDED; the command will switch it "
                         "to GUIDED.")
        reply = QMessageBox.question(
            self, "Go To Position",
            f"Fly to:\n  Lat {lat:.6f}\n  Lon {lon:.6f}\n  Alt {alt:.0f} m "
            f"(current)" + mode_note + "\n\nProceed?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if reply != QMessageBox.StandardButton.Yes:
            # Operator said no at the confirmation: take the target back
            # off the map rather than leaving a point the aircraft is not
            # flying to.
            self._clear_goto_marker()
            return
        # ensure GUIDED, then send the goto
        if self.current_mode_name != "GUIDED":
            self.mav_thread.queue_set_mode(
                VEHICLE_PROFILES[interface]["modes"]["GUIDED"],
                interface=interface)
        self.mav_thread.queue_goto(lat, lon, alt, interface=interface)
        self.statusBar().showMessage(
            f"Go to {lat:.5f}, {lon:.5f} at {alt:.0f} m sent")
        self.log_message(f"Go-to commanded: {lat:.5f}, {lon:.5f} @ {alt:.0f} m",
                         "notice")

    def set_map_layer(self, name):
        """Called by the map's own LayerControl (via the URL bridge) and
        on rebuild, so Python and the map stay in agreement."""
        self.current_layer = name
        if self.map_ready:
            self.map_view.page().runJavaScript(f"setLayer('{name}');")

    # ----- Data tab --------------------------------------------------------
    def _build_data_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        self.map_view = QWebEngineView()
        self.map_view.setHtml(build_map_html())
        self.map_view.loadFinished.connect(self._on_map_loaded)

        # GPS quality lives in the status bar, permanently: showMessage()
        # only writes the transient area, so a connection message can never
        # cover these.
        self.hdop_box = StatusFields(
            ["HDOP", "Sat"],
            thresholds={"HDOP": (lambda v, lim: v > lim, MAX_HDOP_FOR_ARM),
                        "Sat": (lambda v, lim: v < lim, MIN_SATS_FOR_ARM)})
        # Link and armed state used to be a line of text under each of the
        # Connect and Arm buttons. The header is one row now with no space
        # for a second line, so both readouts moved down here beside GPS
        # quality - permanently, so a transient showMessage() can never
        # cover them. Nothing is lost: the buttons themselves still say
        # what a click will DO ("Disconnect", "Disarm"), and the horizon
        # carries the loud version of the armed state.
        self.connect_status_label = QLabel("")
        self.arm_status_label = QLabel("")
        self.statusBar().addPermanentWidget(self.arm_status_label)
        self.statusBar().addPermanentWidget(self.connect_status_label)
        self.statusBar().addPermanentWidget(self.hdop_box)
        self._set_link_status(
            "Connected" if self.mav_thread is not None else "Disconnected",
            active=self.mav_thread is not None)
        self._set_arm_status(self.armed)

        # Position along the map's bottom edge. Battery moved OUT of this
        # box and up into the flight box; what is left answers "where is
        # it".
        self.info_box = GridOverlayBox(
            ["Latitude", "Longitude", "Altitude"], columns=3)
        # Flight numbers along the map's TOP edge. Same widget class and
        # the same set_value() API as the box below, so nothing else in
        # the telemetry path needs to know there are two of them now.
        # One per interface: a QuadPlane is flown by airspeed, a copter by
        # vertical speed and throttle. Telemetry is written to both, so
        # switching interface shows current numbers immediately.
        self.flight_boxes = {
            "vtol": GridOverlayBox(
                ["GS", "AS", "To WP", "To Home", "Battery", "Volts",
                 "Current"], columns=7),
            "copter": GridOverlayBox(
                ["GS", "VS", "Throttle", "To WP", "To Home", "Battery",
                 "Volts", "Current"], columns=8),
        }
        self.flight_box = self.flight_boxes["vtol"]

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
        self._wire_gimbal_buttons()
        self._build_camera_settings_dialog()
        # Connect to whatever video source is available, without waiting
        # for the operator: probing happens on a worker thread shortly
        # after the window appears.
        self.camera_probe = None
        QTimer.singleShot(1200, self.start_camera_autodetect)
        # the artificial horizon floats over the map as a panel too, with
        # its own camera playing behind the attitude ball
        self.horizon_widget = AttitudeIndicator()
        self.horizon_view = HorizonView(self.horizon_widget)
        self.horizon_view.settings_btn.clicked.connect(
            self.open_hud_camera_settings)
        self.horizon_view.connect_btn.clicked.connect(self.toggle_hud_camera)
        self._build_hud_camera_settings_dialog()
        # Look for a second camera once the main one has had its turn, so
        # the two probes never race for the same device.
        QTimer.singleShot(4000, self.start_hud_camera_autodetect)

        self.map_container = MapOverlayContainer(
            self.map_view, self.camera_view, self.horizon_view,
            self.info_box, self.flight_box)
        map_container = self.map_container
        map_container.setMinimumHeight(300)

        # Actions and Flight Modes are no longer a fixed left column that
        # narrows the map by 158 px for the whole session; they float over
        # it. Built AFTER the container exists so they can be parented to
        # it directly.
        # One Actions pane and one Flight Modes pane per interface; the
        # two corner icons are shared and open whichever set is showing.
        self.takeoff_alt_edits = {}
        self.takeoff_buttons = {}
        self.actions_panels = {p: self._build_actions_panel(p)
                               for p in VEHICLE_PROFILES}
        self.modes_panels = {p: self._build_flight_modes_panel(p)
                             for p in VEHICLE_PROFILES}
        self.actions_panel = self.actions_panels["vtol"]
        self.flight_modes_panel = self.modes_panels["vtol"]
        self.takeoff_alt_edit = self.takeoff_alt_edits["vtol"]
        self.actions_toggle_btn = self._build_actions_toggle()
        self.modes_toggle_btn = self._build_modes_toggle()
        map_container.attach_control_panels(
            self.actions_panel, self.actions_toggle_btn,
            self.flight_modes_panel, self.modes_toggle_btn)
        for p in VEHICLE_PROFILES:
            if p != "vtol":
                for pane in (self.actions_panels[p], self.modes_panels[p]):
                    pane.setParent(map_container)
                    pane.hide()
        self.flight_boxes["copter"].setParent(map_container)
        self.flight_boxes["copter"].hide()

        # The "this interface is a preview" warning across the map.
        self.interface_banner = QLabel("")
        self.interface_banner.setWordWrap(True)
        self.interface_banner.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.interface_banner.setStyleSheet(
            f"background-color: rgba(60,34,12,235); color: {INTERFACE_WARN};"
            f" border: 1px solid {INTERFACE_WARN}; border-radius: 6px;"
            f" padding: 6px 14px; font-size: 12px; font-weight: bold;")
        map_container.set_warning_banner(self.interface_banner)
        # Re-apply the interface in force (a rebuild must not snap back to
        # VTOL while a Copter is connected).
        self._apply_interface_widgets()
        self._refresh_vehicle_selector()

        top_row = QHBoxLayout()
        top_row.setSpacing(8)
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
            # poll for right-click "Go to this position" requests
            if getattr(self, "_goto_timer", None) is None:
                self._last_goto_seq = 0
                self._goto_timer = QTimer(self)
                self._goto_timer.timeout.connect(self._poll_goto_request)
                self._goto_timer.start(300)
            # and for presses of the map's SAVE (download this area) control
            if getattr(self, "_download_timer", None) is None:
                self._download_timer = QTimer(self)
                self._download_timer.timeout.connect(self._poll_download_request)
                self._download_timer.start(400)
            self.set_map_layer(self.current_layer)
            self._apply_map_glyph()
            # draw any mission waypoints that arrived before the map loaded
            pending = getattr(self, "_pending_mission_wps", None)
            if pending is not None:
                self._pending_mission_wps = None
                self.show_mission_waypoints(pending)

    def show_mission_waypoints(self, waypoints):
        """Draw (or clear) the mission waypoints on the Data map. Called by
        the Plan screen when its waypoint list is committed with Write (or
        read from the vehicle), so both maps show the same mission."""
        wps = list(waypoints or [])
        if not self.map_ready:
            self._pending_mission_wps = wps    # draw once the Data map loads
            return
        self.map_view.page().runJavaScript("clearMissionWaypoints();")
        for idx, wp in enumerate(wps, start=1):
            # Same rule as the Plan map: only commands the aircraft flies to
            # are drawn. RTL and the DO_* family either carry no position at
            # all or carry one the vehicle never goes to.
            if not waypoint_drawn(wp):
                continue
            self.map_view.page().runJavaScript(
                f"addMissionWaypoint({idx}, {wp['lat']}, {wp['lon']});")

    def _panel_frame(self, title, floating=False):
        """floating=True gives the semi-transparent fill the overlay
        panels use, so the map stays readable underneath them - the same
        rgba the telemetry boxes use, for one look across every overlay."""
        frame = QFrame()
        if floating:
            frame.setStyleSheet(
                f"QFrame {{ background-color: rgba(30,27,26,235);"
                f" border: 1px solid {PANEL_EDGE}; border-radius: 8px; }}")
        else:
            frame.setStyleSheet(f"background-color: {PANEL}; border: 1px solid {PANEL_EDGE}; border-radius: 8px;")
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(10, 6, 10, 6)
        if title:
            heading = QLabel(title)
            heading.setStyleSheet(f"color: {HIT_RED}; font-size: 10px; font-weight: bold; letter-spacing: 1px; border: none;")
            layout.addWidget(heading)
        return frame, layout

    def _build_actions_panel(self, profile="vtol"):
        """Floats at the map's top-left. Stays open: these three are the
        ones wanted in a hurry, and a landing command behind a click to
        expand a pane is a landing command arriving late.

        One per interface (VEHICLE_PROFILES): VTOL lands with QLand/QRTL,
        Copter with Land/RTL/Brake."""
        spec = VEHICLE_PROFILES[profile]
        frame, layout = self._panel_frame(
            f"{spec['label'].upper()} ACTIONS", floating=True)
        frame.setFixedWidth(146)

        takeoff_row = QHBoxLayout()
        takeoff_row.setSpacing(3)
        takeoff_btn = QPushButton("  Takeoff")
        takeoff_btn.setIcon(_vector_icon("takeoff", color=HIT_GOLD))
        takeoff_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        takeoff_btn.setStyleSheet(self._mode_button_style(active=False))
        takeoff_btn.clicked.connect(
            lambda checked, p=profile: self.send_takeoff(p))
        alt_edit = QLineEdit(DEFAULT_TAKEOFF_ALT_M)
        alt_edit.setFixedWidth(36)
        alt_edit.setStyleSheet(self._edit_style()
                               + f"QLineEdit:disabled {{ color: #5E5853; }}")
        takeoff_row.addWidget(takeoff_btn, stretch=1)
        takeoff_row.addWidget(alt_edit)
        layout.addLayout(takeoff_row)
        layout.addSpacing(4)
        self.takeoff_alt_edits[profile] = alt_edit
        self.takeoff_buttons[profile] = (takeoff_btn, alt_edit)

        # Icons are keyed to what the aircraft DOES, not to the mode name:
        # QLand descends to the ground, QRTL returns to a place.
        buttons = self.mode_buttons_by_profile[profile]
        for mode_name, icon in spec["actions"]:
            btn = QPushButton("  " + spec["display"].get(mode_name, mode_name))
            btn.setIcon(_vector_icon(icon, color=HIT_GOLD))
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setStyleSheet(self._mode_button_style(active=False))
            btn.clicked.connect(lambda checked, m=mode_name, p=profile:
                                self.set_flight_mode(m, p))
            layout.addWidget(btn)
            buttons.setdefault(mode_name, []).append(btn)

        layout.addStretch()
        return frame

    def _build_flight_modes_panel(self, profile="vtol"):
        """Floats at the map's bottom-left, collapsed to an icon until
        asked for. Seven modes is a tall column to leave permanently over
        the map, and unlike the actions above, a mode change is a
        considered choice rather than a reflex."""
        spec = VEHICLE_PROFILES[profile]
        frame, layout = self._panel_frame(
            f"{spec['label'].upper()} MODES", floating=True)
        frame.setFixedWidth(146)
        buttons = self.mode_buttons_by_profile[profile]
        for mode_name in spec["mode_list"]:
            btn = QPushButton(spec["display"].get(mode_name, mode_name))
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setStyleSheet(self._mode_button_style(active=False))
            btn.clicked.connect(lambda checked, m=mode_name, p=profile:
                                self.set_flight_mode(m, p))
            layout.addWidget(btn)
            buttons.setdefault(mode_name, []).append(btn)
        layout.addStretch()
        return frame

    def _build_actions_toggle(self):
        btn = QPushButton()
        btn.setIcon(_vector_icon("actions", color=HIT_GOLD, size=20))
        btn.setToolTip("Actions")
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.setFixedSize(34, 34)
        btn.setStyleSheet(self._overlay_icon_style(open_state=True))
        btn.clicked.connect(self.toggle_actions_panel)
        return btn

    def toggle_actions_panel(self):
        self._toggle_overlay_pane(self.actions_panel,
                                  self.actions_toggle_btn, "actions")

    def _toggle_overlay_pane(self, panel, btn, icon_name):
        """Shared by both corner panes so they cannot behave differently.
        The icon becomes a cross while open, and gold, matching the tab
        style's "this is currently up" convention."""
        showing = not panel.isVisible()
        panel.setVisible(showing)
        btn.setIcon(_vector_icon("close" if showing else icon_name,
                                 color=HIT_GOLD if showing else TEXT, size=20))
        btn.setStyleSheet(self._overlay_icon_style(open_state=showing))
        if showing:
            panel.raise_()
        self.map_container.place_control_panels()

    def _build_modes_toggle(self):
        """The icon that opens the modes pane. Square, 34 px, sitting in
        the bottom-left corner where the pane itself will appear."""
        btn = QPushButton()
        btn.setIcon(_vector_icon("modes", color=HIT_GOLD, size=24))
        btn.setToolTip("Flight modes")
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.setFixedSize(34, 34)
        btn.setStyleSheet(self._overlay_icon_style(open_state=False))
        btn.clicked.connect(self.toggle_modes_panel)
        return btn

    def _overlay_icon_style(self, open_state):
        """Open state is marked with the gold used elsewhere for "this
        thing is currently up" (see the tab style), never with red."""
        edge = HIT_GOLD if open_state else PANEL_EDGE
        return (
            f"QPushButton {{ background-color: rgba(30,27,26,235);"
            f" border: 1px solid {edge}; border-radius: 6px; }}"
            f"QPushButton:hover {{ border: 1px solid {TEXT_MUTED}; }}"
        )

    def toggle_modes_panel(self):
        self._toggle_overlay_pane(self.flight_modes_panel,
                                  self.modes_toggle_btn, "modes")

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
            # Locked: the interface on screen is a preview of a vehicle
            # that is not the one connected.
            f"QPushButton:disabled {{ background-color: #211E1C;"
            f" color: #5E5853; }}"
        )

    def _refresh_mode_highlight(self):
        """Light the button of the vehicle's current mode - only in the
        interface that matches the vehicle. Mode names are not unique
        across firmwares (GUIDED, AUTO, LOITER...), so lighting them in a
        preview would claim a Copter mode is active on a QuadPlane."""
        live = (self.detected_vehicle_type
                if self.mav_thread is not None else None)
        for profile, buttons in self.mode_buttons_by_profile.items():
            for name, btns in buttons.items():
                active = (profile == live and name == self.current_mode_name)
                for btn in btns:
                    btn.setStyleSheet(self._mode_button_style(active=active))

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

        # Pod telemetry is independent of both the camera and the MAVLink
        # link, and reconnects on its own, so starting it here is safe even
        # when the pod is not powered yet.
        self.pod_thread = None
        if PodTelemetryThread is not None:
            self.pod_thread = PodTelemetryThread()
            self.pod_thread.sample.connect(self.on_pod_sample)
            self.pod_thread.link.connect(self.on_pod_link)
            self.pod_thread.start()
            self.pod_features = MT11Features(self.pod_thread, self)
            self.pod_features.feedback.connect(self.camera_view.set_status)
            self.pod_dock = PodSideDock(self.pod_features, self.camera_view,
                            panel=PANEL, text=TEXT, gold=HIT_GOLD, red=HIT_RED)
            self.pod_dock.reposition()
            self.reticle_drag = ReticleDrag(self.pod_thread, self.camera_view,
                                features=self.pod_features)


        self.camera_settings_dialog = QDialog(self)
        self.camera_settings_dialog.setWindowTitle("Camera Source")
        self.camera_settings_dialog.setStyleSheet(
            f"QDialog {{ background-color: {PANEL}; }}"
            f"QLabel {{ color: {TEXT}; font-size: 11px; }}")
        dlg_lay = QVBoxLayout(self.camera_settings_dialog)
        dlg_lay.setContentsMargins(12, 12, 12, 12)
        dlg_lay.setSpacing(6)

        self.camera_form = CameraSourceForm(self._combo_style,
                                            self._edit_style)
        dlg_lay.addWidget(self.camera_form)

        # Gimbal axis calibration lives here because it is a property of
        # the video source, and it is the only pod setting the operator
        # ever has to touch.
        if PodCalibrationDialog is not None:
            self.pod_calib_btn = self._make_button(
                "Calibrate Gimbal Axes", self.open_pod_calibration)
            dlg_lay.addWidget(self.pod_calib_btn)

        done = self._make_button("Done", self.camera_settings_dialog.accept)
        dlg_lay.addWidget(done)
        self.camera_settings_dialog.setFixedWidth(330)

        # Names the rest of the app (and the flight-check tools) already
        # use for the main camera's fields.
        self.camera_type_combo = self.camera_form.type_combo
        self.camera_source_stack = self.camera_form.stack
        self.camera_index_edit = self.camera_form.index_edit
        self.camera_url_edit = self.camera_form.url_edit
        self.gst_port_edit = self.camera_form.port_edit
        self.gst_codec_combo = self.camera_form.codec_combo
        self.gst_width_edit = self.camera_form.width_edit
        self.gst_height_edit = self.camera_form.height_edit
        self.gst_pipeline_edit = self.camera_form.pipeline_edit
        self.gst_status_label = self.camera_form.gst_status_label

    def _build_hud_camera_settings_dialog(self):
        """Source picker for the SECOND camera - the one that plays behind
        the artificial horizon. Kept separate from the main camera dialog
        so each feed is chosen (and lost) independently: a background
        camera dropping out must not disturb the main video panel."""
        # A theme switch rebuilds the whole Data tab and lands here again.
        # Stop any feed still running for the horizon we are replacing:
        # otherwise its capture thread lives on holding the device open,
        # and the freshly built horizon could never connect to it.
        previous = getattr(self, "hud_camera_thread", None)
        if previous is not None:
            try:
                previous.frame_ready.disconnect(self.on_hud_camera_frame)
            except (TypeError, RuntimeError):
                pass
            previous.stop()
        self.stop_hud_camera_probe()
        self.hud_camera_thread = None
        self.hud_camera_probe = None

        self.hud_camera_settings_dialog = QDialog(self)
        self.hud_camera_settings_dialog.setWindowTitle(
            "Horizon Background Camera")
        self.hud_camera_settings_dialog.setStyleSheet(
            f"QDialog {{ background-color: {PANEL}; }}"
            f"QLabel {{ color: {TEXT}; font-size: 11px; }}")
        dlg_lay = QVBoxLayout(self.hud_camera_settings_dialog)
        dlg_lay.setContentsMargins(12, 12, 12, 12)
        dlg_lay.setSpacing(6)

        intro = QLabel(
            "This camera is drawn behind the artificial horizon, so the "
            "attitude ball, pitch ladder and tapes sit over a live view "
            "from the aircraft.")
        intro.setWordWrap(True)
        intro.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        dlg_lay.addWidget(intro)

        # Default USB index 1: index 0 is normally the main camera, and one
        # device cannot feed two captures.
        self.hud_camera_form = CameraSourceForm(
            self._combo_style, self._edit_style, usb_default="1",
            auto_hint=("Tries the aircraft's GStreamer feed first, then any "
                       "network URL below, then local USB cameras - skipping "
                       "whatever the main camera is already using."))
        dlg_lay.addWidget(self.hud_camera_form)

        done = self._make_button("Done",
                                 self.hud_camera_settings_dialog.accept)
        dlg_lay.addWidget(done)
        self.hud_camera_settings_dialog.setFixedWidth(330)

    def _refresh_gst_capability(self):
        """Re-check which GStreamer route is available, on both forms."""
        for form in (getattr(self, "camera_form", None),
                     getattr(self, "hud_camera_form", None)):
            if form is not None:
                form.refresh_gst_capability()

    def camera_source_spec(self):
        """The source the operator has configured, as a spec dict."""
        return self.camera_form.spec()

    def camera_candidates(self):
        """Every plausible source for the main camera, best first."""
        return self.camera_form.candidates()

    def hud_camera_candidates(self):
        """Candidates for the background camera, minus the source the main
        camera currently holds open - one device cannot serve both."""
        in_use = None
        if self.camera_thread is not None:
            in_use = self.camera_thread.spec
        return self.hud_camera_form.candidates(exclude=in_use)

    def open_camera_settings(self):
        self.camera_settings_dialog.exec()

    def open_hud_camera_settings(self):
        self.hud_camera_settings_dialog.exec()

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
                if self.camera_type_combo.currentIndex() == 4:
                    self.camera_view.set_status(
                        "Enter the CVBS encoder's IP address first")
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
        self.camera_form.reflect(spec)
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
        # the picture's size and position just changed, so the reticle
        # has to be re-centred on it
        self.camera_view.refresh_pod_overlay()

    GIMBAL_SPEED = 40          # -100..100; moderate so a drag is controllable

    # Preset angles for the pad's arrows. Pitch limits are the MT11's own
    # (-90 down, +20 up) and are enforced again in cmd_set_angles. The
    # yaw figures are a guess: the pod's yaw travel is not published, so
    # these are simply "far enough to hit the stop". Adjust if your pod
    # turns further, or less.
    GIMBAL_PITCH_UP = -90.0
    GIMBAL_PITCH_DOWN = 20.0
    GIMBAL_YAW_LEFT = 90.0
    GIMBAL_YAW_RIGHT = -90.0

    # The pod's home attitude, in RAW pod angles - NOT calibrated display
    # angles. An arrow preset commands its own axis to a limit and sends
    # the other axis back to origin, so each press gives a known, exactly
    # repeatable attitude instead of a limit combined with whatever the
    # other axis happened to be doing. Pressing up then left therefore
    # lands in the same place as pressing left then up.
    #
    # These are CALIBRATED angles, where level is zero - the same frame
    # the OSD shows. The pod's own SET_ANGLE uses this frame too: the
    # calibration dialog commanded -90 and the display then read -90.2.
    # Sending raw field values here (this pod reads -179.9 while level)
    # asks for an attitude far outside the mechanical range, and the pod
    # clamps to its limit instead of going where it was told.
    GIMBAL_ORIGIN_YAW = 0.0
    GIMBAL_ORIGIN_PITCH = 0.0

    def _wire_gimbal_buttons(self):
        """Press-and-hold pan/tilt: pressed() starts the motion, released()
        stops it. A gimbal takes a speed and keeps going until told
        otherwise, so a plain clicked() would leave it slewing."""
        v = self.camera_view
        v.gimbal_pad.speed = self.GIMBAL_SPEED
        v.gimbal_pad.slew.connect(self._gimbal_rotate)
        v.gimbal_pad.stop.connect(self._gimbal_stop)
        v.gimbal_pad.centre.connect(self._gimbal_center)
        v.gimbal_pad.preset.connect(self._gimbal_preset)
        for name, btn in v.mode_btns.items():
            btn.clicked.connect(
                lambda _checked=False, m=name: self._gimbal_mode(m))
        v.zoom_in_btn.pressed.connect(lambda: self._gimbal_zoom(1))
        v.zoom_out_btn.pressed.connect(lambda: self._gimbal_zoom(-1))
        for b in (v.zoom_in_btn, v.zoom_out_btn):
            b.released.connect(lambda: self._gimbal_zoom(0))

    def _gimbal_rotate(self, yaw_speed, pitch_speed):
        if self.pod_thread is not None:
            self.pod_thread.cmd_rotate(yaw_speed, pitch_speed)

    def _gimbal_stop(self):
        if self.pod_thread is not None:
            self.pod_thread.cmd_stop()

    def _gimbal_center(self):
        if self.pod_thread is not None:
            self.pod_thread.cmd_center()

    def _gimbal_zoom(self, direction):
        if self.pod_thread is not None:
            self.pod_thread.cmd_zoom(direction)

    def _pod_angles(self):
        """Latest yaw/pitch in the calibrated frame, which is the frame
        SET_ANGLE expects. Zero if the pod has not reported yet."""
        last = getattr(self, "_last_pod_sample", None)
        if not last:
            return 0.0, 0.0
        return last.get("yaw", 0.0), last.get("pitch", 0.0)
    def _gimbal_mode(self, mode):
        if self.pod_thread is not None:
            self.pod_thread.cmd_motion_mode(mode)

    def _gimbal_preset(self, which):
        """Send the gimbal to a limit on one axis, origin on the other.

        Each arrow is a known destination rather than a relative nudge:
        up means "look up, facing forward", left means "look hard left,
        camera level". That makes the presets a way to recover a lost
        gimbal as much as a way to aim it - after a drag has left the
        camera pointing somewhere odd, one press puts it back on a
        defined attitude.
        """
        if self.pod_thread is None:
            return
        yaw, pitch = self.GIMBAL_ORIGIN_YAW, self.GIMBAL_ORIGIN_PITCH
        if which == "up":
            pitch = self.GIMBAL_PITCH_UP
        elif which == "down":
            pitch = self.GIMBAL_PITCH_DOWN
        elif which == "left":
            yaw = self.GIMBAL_YAW_LEFT
        elif which == "right":
            yaw = self.GIMBAL_YAW_RIGHT
        # cmd_goto, not cmd_set_angles: a single open-loop command left
        # pitch several degrees off after a long yaw slew, and left and
        # right disagreed because they travel different distances. This
        # re-checks and re-commands until it actually lands.
        self.pod_thread.cmd_goto(yaw, pitch)

    def open_pod_calibration(self):
        """Guided axis calibration, driven by the telemetry stream that is
        already running - a second socket to the pod would steal its
        replies and both links would look dead."""
        if PodCalibrationDialog is None:
            return
        if self.pod_thread is None:
            self.camera_view.set_status("Pod telemetry is not available")
            return
        PodCalibrationDialog(self.pod_thread, self,
                             panel=PANEL, text=TEXT,
                             gold=HIT_GOLD, red=HIT_RED).exec()

    @pyqtSlot(dict)
    def on_pod_sample(self, sample):
        self._last_pod_sample = sample
        self.camera_view.set_pod_sample(sample)
        self.camera_view.set_gimbal_controls_visible(True)
        self.camera_view.set_active_mode(sample.get("mode"))

    @pyqtSlot(bool, str)
    def on_pod_link(self, up, message):
        if not up:
            self.camera_view.set_pod_sample(None)
            self.camera_view.set_gimbal_controls_visible(False)
            # never leave the gimbal slewing on a link we no longer have
            self._gimbal_stop()

    # ---- background (HUD) camera: the video behind the horizon ----

    def stop_hud_camera_probe(self):
        probe = getattr(self, "hud_camera_probe", None)
        if probe is not None:
            self.hud_camera_probe = None
            probe.stop()

    def toggle_hud_camera(self):
        """Connect / disconnect the camera drawn behind the horizon."""
        if self.hud_camera_thread is None:
            if getattr(self, "hud_camera_probe", None) is not None:
                return                      # auto-detect already running
            spec = self.hud_camera_form.spec()
            if spec is None:
                if self.hud_camera_form.type_combo.currentIndex() == 2:
                    self.horizon_view.set_status("Enter a stream URL first")
                    return
                if self.hud_camera_form.type_combo.currentIndex() == 4:
                    self.horizon_view.set_status("Enter the encoder IP first")
                    return
                self.start_hud_camera_autodetect()
                return
            self.start_hud_camera(spec)
        else:
            # Same ordering as the main camera: drop our reference first so
            # a frame still queued in the event loop cannot repaint the
            # backdrop right after we clear it.
            thread = self.hud_camera_thread
            self.hud_camera_thread = None
            try:
                thread.frame_ready.disconnect(self.on_hud_camera_frame)
            except (TypeError, RuntimeError):
                pass
            thread.stop()
            self.horizon_widget.clear_live_background()
            self.horizon_view.connect_btn.setText("BG Cam")
            self.horizon_view.set_status("")

    def start_hud_camera(self, spec):
        """Open one specific source and stream it behind the horizon."""
        if self.hud_camera_thread is not None:
            return
        self.horizon_view.set_status("Connecting...")
        self.hud_camera_thread = CameraThread(spec.get("value"), spec=spec)
        self.hud_camera_thread.frame_ready.connect(self.on_hud_camera_frame)
        self.hud_camera_thread.status.connect(self.on_hud_camera_status)
        self.hud_camera_thread.start()

    def start_hud_camera_autodetect(self):
        """Find a second source for the horizon backdrop, off the GUI
        thread. Silent when nothing is found: the horizon simply keeps its
        still-photo background, which is a normal single-camera setup and
        not an error worth shouting about."""
        if self.hud_camera_thread is not None or \
                getattr(self, "hud_camera_probe", None) is not None:
            return
        self.horizon_view.set_status("Searching...")
        self.hud_camera_probe = CameraProbeThread(
            self.hud_camera_candidates())
        self.hud_camera_probe.found.connect(self._on_hud_camera_found)
        self.hud_camera_probe.none_found.connect(
            self._on_hud_camera_none_found)
        self.hud_camera_probe.start()

    @pyqtSlot(dict)
    def _on_hud_camera_found(self, spec):
        self.hud_camera_probe = None
        self.hud_camera_form.reflect(spec)
        self.start_hud_camera(spec)

    @pyqtSlot(str)
    def _on_hud_camera_none_found(self, message):
        self.hud_camera_probe = None
        self.horizon_view.set_status("No 2nd camera")

    def on_hud_camera_status(self, text):
        if text == "Connected":
            self.horizon_view.connect_btn.setText("BG Off")
            self.horizon_view.set_status("")
            return
        self.horizon_view.set_status(text)
        if text.startswith("Failed") or text.startswith("OpenCV not installed") \
                or text.startswith("Source opened") or text == "Camera feed lost":
            self.hud_camera_thread = None
            self.horizon_view.connect_btn.setText("BG Cam")
            # back to the blank horizon, so it never freezes on the last
            # frame of a feed that has already died
            self.horizon_widget.clear_live_background()

    @pyqtSlot(QImage)
    def on_hud_camera_frame(self, qimg):
        # Drop frames queued before the disconnect (see on_camera_frame).
        if self.hud_camera_thread is None:
            return
        self.horizon_widget.set_live_background(qimg)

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
            # home may have been reported long before this window existed
            if self.home_lat is not None:
                self.mission_planner_window.show_home(
                    self.home_lat, self.home_lon, self.home_alt, source="vehicle")
        present_window(self.mission_planner_window)

    def open_aerial_survey_dialog(self):
        """Open (or raise) the Aerial Survey dialog: enter/import aircraft
        and gimbal roll/pitch/yaw, compute the ground target, and drop a
        marker on the Data map - no separate tab or demo screen."""
        if not AERIAL_SURVEY_AVAILABLE:
            QMessageBox.warning(
                self, "Aerial Survey unavailable",
                "aerial_survey_marker.py / aerial_survey.py could not be "
                f"imported:\n{_AERIAL_SURVEY_IMPORT_ERROR}\n\n"
                "Make sure both files sit next to gcs_frontend_pyqt6.py.")
            return
        if self._aerial_survey_dialog is None:
            self._aerial_survey_dialog = AerialSurveyDialog(self)
        self._aerial_survey_dialog.refresh_live_defaults()
        self._aerial_survey_dialog.show()
        self._aerial_survey_dialog.raise_()
        self._aerial_survey_dialog.activateWindow()

    # ----- Parameter tab: live vehicle parameters ---------------------------
    def _build_parameter_tab(self):
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        # Two rows of controls: reading the vehicle and moving files on the
        # top row, changing the vehicle on its own row below. Write is the
        # only button here that alters the aircraft, so it does not sit in a
        # row of harmless ones.
        top = QHBoxLayout()
        top.addWidget(self._make_button("Refresh", self.refresh_parameters))
        top.addWidget(self._make_button("Load from File", self.load_parameters_from_file))
        top.addWidget(self._make_button("Save to File", self.save_parameters_to_file))
        self.param_count_label = QLabel("0 parameters loaded")
        self.param_count_label.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 11px; margin-left: 10px;")
        top.addWidget(self.param_count_label)
        self.param_progress = QProgressBar()
        self.param_progress.setFixedWidth(220)
        self.param_progress.setVisible(False)
        self.param_progress.setStyleSheet(
            f"QProgressBar {{ background-color: {PANEL}; color: {TEXT};"
            f" border: 1px solid {PANEL_EDGE}; border-radius: 4px;"
            f" font-size: 10px; text-align: center; }}"
            f"QProgressBar::chunk {{ background-color: {HIT_GOLD};"
            f" border-radius: 3px; }}")
        top.addWidget(self.param_progress)
        top.addStretch()
        layout.addLayout(top)

        write_row = QHBoxLayout()
        self.param_write_btn = self._make_button(
            "Write to Vehicle", self.write_pending_parameters)
        write_row.addWidget(self.param_write_btn)
        self.param_revert_btn = self._make_button(
            "Revert", self.revert_pending_parameters)
        write_row.addWidget(self.param_revert_btn)
        self.param_pending_label = QLabel("")
        self.param_pending_label.setStyleSheet(
            f"color: {HIT_GOLD}; font-size: 11px; font-weight: bold;"
            " margin-left: 10px;")
        write_row.addWidget(self.param_pending_label)
        write_row.addStretch()
        layout.addLayout(write_row)

        # A copter reports 800+ parameters. Without a filter the operator is
        # scrolling blind looking for one name.
        self.param_filter_edit = QLineEdit()
        self.param_filter_edit.setPlaceholderText("Filter by parameter name...")
        self.param_filter_edit.setStyleSheet(self._edit_style())
        self.param_filter_edit.textChanged.connect(self._apply_param_filter)
        layout.addWidget(self.param_filter_edit)

        hint = QLabel(
            "Click the gold text in the Options column to choose a setting - "
            "including ticking individual bits on a bitmask. The marked "
            "entry is the one in force; hover the cell to read the full list. "
            "Double-click a value to type it instead. Edits are staged (shown "
            "in gold) and only reach the aircraft when you press Write "
            "Changes to Vehicle. 'On Vehicle' is the value the flight "
            "controller confirmed it holds.")
        hint.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 10px;")
        hint.setWordWrap(True)
        layout.addWidget(hint)

        # Third column exists so a staged edit can never be mistaken for a
        # value the aircraft holds: "Value" is what will be written, "On
        # Vehicle" is what the FC last confirmed. They differ exactly while
        # an edit is pending.
        self.param_table = QTableWidget(0, 4)
        self.param_table.setHorizontalHeaderLabels(
            ["Parameter", "Value", "On Vehicle", "Options"])
        head = self.param_table.horizontalHeader()
        head.setSectionResizeMode(self.PCOL_NAME,
                                  QHeaderView.ResizeMode.Interactive)
        self.param_table.setColumnWidth(self.PCOL_NAME, 200)
        head.setSectionResizeMode(self.PCOL_VALUE,
                                  QHeaderView.ResizeMode.Fixed)
        self.param_table.setColumnWidth(self.PCOL_VALUE, 90)
        head.setSectionResizeMode(self.PCOL_ONVEH,
                                  QHeaderView.ResizeMode.Fixed)
        self.param_table.setColumnWidth(self.PCOL_ONVEH, 90)
        # Options stretches: enum labels are the long text here
        # ("3: Enable EKF3", "4: Sagetech MX Series").
        head.setSectionResizeMode(self.PCOL_OPTIONS,
                                  QHeaderView.ResizeMode.Stretch)
        self.param_table.setStyleSheet(self._table_style())
        self.param_table.itemChanged.connect(self._on_param_table_edited)
        self.param_table.cellClicked.connect(
            self._on_param_cell_double_clicked)
        layout.addWidget(self.param_table, stretch=1)
        # show any parameters already received before this window was opened
        self.param_rows = {}
        for name, value in self.last_known_params.items():
            self._show_param_row(name, value)
        # ...then re-apply any edits staged before it was closed, so the gold
        # rows and the Write button come back exactly as they were left.
        for name in list(self.pending_params):
            self._paint_param_row(name)
        self._update_pending_label()
        return tab

    def refresh_parameters(self):
        if self.mav_thread is None:
            self.statusBar().showMessage("Not connected")
            return
        # A refresh replaces the table with the vehicle's own values, so any
        # staged edit is about to vanish. Losing typed-but-unwritten changes
        # without warning is exactly the surprise this dialog exists to stop.
        if self.pending_params:
            reply = QMessageBox.question(
                self, "Discard Staged Changes?",
                f"{len(self.pending_params)} staged change(s) have not been "
                "written to the vehicle.\n\nRefreshing reloads the vehicle's "
                "values and discards them. Continue?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
            if reply != QMessageBox.StandardButton.Yes:
                return
            self.pending_params.clear()
            self._update_pending_label()
        self.param_table.blockSignals(True)
        self.param_table.setRowCount(0)
        self.param_table.blockSignals(False)
        self.param_rows = {}
        self.param_count_label.setText("0 parameters loaded")

        if hasattr(self, "param_progress"):
            # 0..0 is Qt's busy state: the FC has not told us how many
            # parameters it holds yet, and inventing a total would be a lie
            # about how much is left.
            self.param_progress.setFormat("Requesting...")
            self.param_progress.setRange(0, 0)
            self.param_progress.setVisible(True)
        self.mav_thread.queue_param_refresh()
        self.statusBar().showMessage("Requesting parameters from vehicle...")

    def on_param_received(self, name, value):
        """A value straight from the vehicle: either a refresh, or the
        read-back confirming a write. It is therefore the truth about the
        aircraft, and clears any pending edit for that name - the edit has
        landed (or the FC clamped it, and the clamped value is what's real)."""
        self.last_known_params[name] = value
        self.pending_params.pop(name, None)
        self._show_param_row(name, value)
        if self._settings_overlay is not None:
            self._settings_overlay.failsafe_page.on_param(name, value)

    def on_param_batch(self, items, received, total):
        """A chunk of a full refresh. Each value still goes through
        on_param_received, so a batched load and a single read-back reach the
        table by exactly one route - only the progress reporting is different."""
        for name, value in items:
            self.on_param_received(name, value)
        if hasattr(self, "param_table"):
            # The settle timer only updates the counters. Repaint here so the
            # rows are on screen even if that timer never runs.
            self.param_table.viewport().update()
            self.param_count_label.setText(
            f"{len(self.param_rows)} parameters loaded")

        if hasattr(self, "param_progress"):
            if total > 0:
                self.param_progress.setFormat("%v / %m parameters")
                self.param_progress.setRange(0, total)
                self.param_progress.setValue(min(received, total))
            self.param_progress.setVisible(True)
        self.statusBar().showMessage(
            f"Loading parameters: {received}"
            + (f" of {total}" if total else "") + "...")
        
    def _show_param_row(self, name, value):
        """Draw one parameter into the table. Split out from
        on_param_received because rebuilding the tab re-draws every cached
        row, and that must NOT be mistaken for the vehicle reporting them -
        going through on_param_received would clear every staged edit."""
        # the Parameter window may not be open yet; values are cached in
        # last_known_params and shown when it is first opened
        if not hasattr(self, "param_table"):
            return
        self.param_table.blockSignals(True)
        fresh = name not in self.param_rows
        if not fresh:
            row = self.param_rows[name]
        else:
            row = self.param_table.rowCount()
            self.param_table.insertRow(row)
            name_item = QTableWidgetItem(name)
            name_item.setFlags(Qt.ItemFlag.ItemIsEnabled)
            self.param_table.setItem(row, self.PCOL_NAME, name_item)
            self.param_rows[name] = row
        self.param_table.setItem(row, self.PCOL_VALUE,
                                 QTableWidgetItem(self._fmt_param(value)))
        on_veh = QTableWidgetItem(self._fmt_param(value))
        on_veh.setFlags(Qt.ItemFlag.ItemIsEnabled)   # never hand-editable
        self.param_table.setItem(row, self.PCOL_ONVEH, on_veh)
        self.param_table.blockSignals(False)
        if fresh:
            # Built once, when the row appears. A parameter's options never
            # change, so there is nothing to redo when a new value arrives.
            self._build_options_cell(row, name)
        self._paint_param_row(name)
        # a row arriving while a filter is active must respect that filter
        if self.param_filter_edit.text().strip():
            self._apply_param_filter(self.param_filter_edit.text(), only_row=row)
        self._defer_param_ui_settle()
        # a row arriving while a filter is active must respect that filter
        if self.param_filter_edit.text().strip():
            self._apply_param_filter(self.param_filter_edit.text(), only_row=row)
        self._defer_param_ui_settle()

    def _defer_param_ui_settle(self):
        """Re-count the rows, re-evaluate Write and hide the progress bar once
        the burst stops, instead of on each of 800+ arrivals - every one of
        those figures is stale a millisecond later.

        It deliberately does NOT freeze the table. An earlier version wrapped
        the burst in setUpdatesEnabled(False)/(True), which bought very little
        on top of the batching in mavlink_thread and made a timer that never
        fired indistinguishable from a failed load: the rows were all present
        and invisible. On the screen an operator reads before flight, a table
        that lies about being empty is worse than one that repaints too often.
        """
        if self._param_settle is None:
            self._param_settle = QTimer(self)
            self._param_settle.setSingleShot(True)
            self._param_settle.timeout.connect(self._settle_param_ui)
        self._param_settle.start(250)

    def _settle_param_ui(self):
        if not hasattr(self, "param_table"):
            return          # window was torn down mid-burst (theme rebuild)
        if hasattr(self, "param_progress"):
            self.param_progress.setVisible(False)
        self.param_count_label.setText(
            f"{len(self.param_rows)} parameters loaded")
        self._update_pending_label()
        self._apply_param_filter(self.param_filter_edit.text())
    @staticmethod
    def _fmt_param(value):
        """Trim MAVLink's float noise without hiding real precision: 1.0 reads
        as '1', but a genuine 0.0523 keeps its digits."""
        try:
            text = f"{float(value):.6f}".rstrip("0").rstrip(".")
            return text if text not in ("", "-") else "0"
        except (TypeError, ValueError):
            return str(value)
    def _build_options_cell(self, row, name):
        """Fill one row's Options cell.

        No widget in the cell: a parameter with named settings gets a gold,
        double-clickable line of text that opens ParamOptionDialog, and
        everything else gets the plain numeric range or nothing at all. This
        used to put a QComboBox in every such row - up to 800 live widgets on
        a copter, each parsing its own stylesheet, and a combo could not
        express a bitmask in the first place."""
        meta = param_options(name)
        units = meta.get("u")
        options = param_option_list(meta)
        if options is not None:
            text = options
            tip = f"{options}\n\n{name}: click to choose"
            colour = QColor(HIT_GOLD)
        else:
            rng = meta.get("r")
            colour = QColor(TEXT_MUTED)
            if rng and len(rng) >= 2:
                text = f"{rng[0]}  {rng[1]}" + (f"  {units}" if units else "")
                tip = (f"{name} accepts {rng[0]} to {rng[1]}"
                       + (f" {units}" if units else ""))
            else:
                text, tip = "", ""
        item = QTableWidgetItem(text)
        item.setFlags(Qt.ItemFlag.ItemIsEnabled)    # chosen, never typed into
        item.setForeground(colour)
        if tip:
            item.setToolTip(tip)
        self.param_table.blockSignals(True)
        self.param_table.setItem(row, self.PCOL_OPTIONS, item)
        self.param_table.blockSignals(False)

    def _on_param_cell_double_clicked(self, row, col):
        """Double-click in the Options column opens the settings dialog.

        Only the Options column: the Value cell next to it is a normal
        double-click-to-edit, and an operator who wants to type 7 must still
        be able to."""
        if col != self.PCOL_OPTIONS:
            return
        name_item = self.param_table.item(row, self.PCOL_NAME)
        if name_item is None:
            return
        name = name_item.text()
        meta = param_options(name)
        if not (_option_pairs(meta.get("v")) or _option_pairs(meta.get("b"))):
            return          # range-only or unknown: there is nothing to pick
        # The staged value if one is pending, so reopening the dialog shows
        # the edit the operator made rather than reverting them to the vehicle.
        current = self.pending_params.get(
            name, self.last_known_params.get(name, 0))
        dialog = ParamOptionDialog(name, meta, float(current), self)
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return
        # Deliberately NOT inside blockSignals: itemChanged is what stages the
        # edit, paints the row gold and enables Write Changes to Vehicle.
        self.param_table.setItem(
            row, self.PCOL_VALUE,
            QTableWidgetItem(self._fmt_param(dialog.value())))
        
    def _paint_param_row(self, name):
        """Gold + bold marks a row whose Value differs from the vehicle's.
        The colour is the only thing separating 'I typed this' from 'the
        aircraft is flying this', so it is driven purely off pending_params."""
        if not hasattr(self, "param_table"):
            return
        row = self.param_rows.get(name)
        if row is None:
            return
        pending = name in self.pending_params
        self.param_table.blockSignals(True)
        if pending:
            self.param_table.setItem(
                row, self.PCOL_VALUE,
                QTableWidgetItem(self._fmt_param(self.pending_params[name])))
        for col in (self.PCOL_NAME, self.PCOL_VALUE, self.PCOL_ONVEH):
            item = self.param_table.item(row, col)
            if item is None:
                continue
            font = item.font()
            font.setBold(pending)
            item.setFont(font)
            item.setForeground(QColor(HIT_GOLD) if pending else QColor(TEXT))
        self.param_table.blockSignals(False)

    def _update_pending_label(self):
        if not hasattr(self, "param_pending_label"):
            return
        n = len(self.pending_params)
        self.param_pending_label.setText(
            "" if n == 0 else
            f"{n} unsaved change{'s' if n != 1 else ''} - not on the vehicle yet")
        self.param_write_btn.setEnabled(n > 0)
        self.param_revert_btn.setEnabled(n > 0)

    def _apply_param_filter(self, text, only_row=None):
        if not hasattr(self, "param_table"):
            return
        needle = text.strip().upper()
        rows = ([only_row] if only_row is not None
                else range(self.param_table.rowCount()))
        for row in rows:
            item = self.param_table.item(row, self.PCOL_NAME)
            if item is None:
                continue
            self.param_table.setRowHidden(
                row, bool(needle) and needle not in item.text().upper())

    def _on_param_table_edited(self, item):
        """Stage the edit; do NOT send it. Writing to the aircraft is an
        explicit act (Write Changes to Vehicle), so a mistyped digit or a
        stray keystroke in a table of 800 rows cannot silently re-tune the
        flight controller."""
        if item.column() != self.PCOL_VALUE:
            return
        row = item.row()
        name_item = self.param_table.item(row, self.PCOL_NAME)
        if name_item is None:
            return
        name = name_item.text()
        try:
            value = float(item.text())
        except ValueError:
            self.statusBar().showMessage(
                f"Invalid value for {name} - must be a number")
            # Put the last good value back, or the table would keep showing
            # text that will never be written anywhere.
            self.param_table.blockSignals(True)
            self.param_table.setItem(row, self.PCOL_VALUE, QTableWidgetItem(
                self._fmt_param(self.pending_params.get(
                    name, self.last_known_params.get(name, 0)))))
            self.param_table.blockSignals(False)
            return
        on_vehicle = self.last_known_params.get(name)
        if on_vehicle is not None and abs(value - float(on_vehicle)) < 1e-9:
            # Typed back to the vehicle's own value: nothing to write.
            self.pending_params.pop(name, None)
        else:
            self.pending_params[name] = value
            self.statusBar().showMessage(
                f"{name} staged as {self._fmt_param(value)} "
                "- press Write Changes to Vehicle to apply")
        self._paint_param_row(name)
        self._update_pending_label()

    def write_pending_parameters(self):
        """Send every staged edit to the flight controller. Each one is
        verified against the FC's read-back in the worker, so the table only
        goes back to plain text for values the aircraft actually took."""
        if not self.pending_params:
            self.statusBar().showMessage("No staged changes to write")
            return
        if self.mav_thread is None:
            self.statusBar().showMessage("Not connected - cannot write parameters")
            return
        if not hasattr(self.mav_thread, "queue_param_set_many"):
            self.statusBar().showMessage(
                "This backend build cannot batch-write parameters")
            return
        n = len(self.pending_params)
        preview = "\n".join(
            f"  {name} : {self._fmt_param(self.last_known_params.get(name, '?'))}"
            f"  ->  {self._fmt_param(value)}"
            for name, value in list(self.pending_params.items())[:12])
        if n > 12:
            preview += f"\n  ... and {n - 12} more"
        reply = QMessageBox.question(
            self, "Confirm Parameter Write",
            f"Write {n} parameter(s) to the vehicle?\n\n{preview}\n\n"
            "Parameters change how the aircraft flies and take effect "
            "immediately. Some require a reboot to apply.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        )
        if reply != QMessageBox.StandardButton.Yes:
            return
        self.mav_thread.queue_param_set_many(self.pending_params)
        self.statusBar().showMessage(f"Writing {n} parameter(s) to vehicle...")
        self.log_message(f"Writing {n} parameter(s) to vehicle", "info")

    # ----- Settings popup ------------------------------------------------
    def open_settings(self):
        """Built fresh on every open, so it always carries the current
        theme and the vehicle's current values, never a stale page."""
        if self._settings_overlay is not None:
            return
        self._settings_overlay = SettingsOverlay(self)
        self._settings_overlay.closed.connect(self._on_settings_closed)
        self._settings_overlay.open_overlay()
        self._style_settings_button(open_=True)

    def _style_settings_button(self, open_):
        """Gold while the popup is up, the same mark a tab gets while its
        window is open."""
        self.settings_btn.setIcon(settings_icon(
            18, HIT_GOLD if open_ else TEXT_MUTED))
        style = self._neutral_button_style()
        if open_:
            style += (f"QPushButton {{ border: 1px solid {HIT_GOLD}; }}")
        self.settings_btn.setStyleSheet(style)

    def _on_settings_closed(self):
        overlay, self._settings_overlay = self._settings_overlay, None
        if overlay is not None:
            overlay.deleteLater()
        if hasattr(self, "settings_btn"):
            self._style_settings_button(open_=False)

    def on_param_get_done(self, missing):
        if self._settings_overlay is not None:
            self._settings_overlay.failsafe_page.on_read_done(missing)

    def on_param_write_progress(self, done, total, name):
        self.statusBar().showMessage(f"Writing parameters: {done}/{total} ({name})")

    def on_param_write_done(self, written, failures):
        """Report per-parameter, because a partial write is the dangerous
        case: some of the aircraft's config changed and some did not."""
        if failures:
            detail = "\n".join(
                f"  {name} -> {self._fmt_param(value)}: {reason}"
                for name, value, reason in failures[:12])
            if len(failures) > 12:
                detail += f"\n  ... and {len(failures) - 12} more"
            self.log_message(
                f"Parameter write: {written} written, {len(failures)} FAILED",
                "error")
            QMessageBox.warning(
                self, "Some Parameters Were Not Written",
                f"{written} parameter(s) written and confirmed by the vehicle.\n"
                f"{len(failures)} FAILED and still hold their old value:\n\n"
                f"{detail}\n\nThe failed rows stay marked as unsaved.")
        else:
            self.log_message(
                f"Parameter write: {written} confirmed by vehicle", "success")
            self.statusBar().showMessage(
                f"{written} parameter(s) written and confirmed")
        self._update_pending_label()
        if self._settings_overlay is not None:
            self._settings_overlay.failsafe_page.on_write_done(written, failures)

    def revert_pending_parameters(self):
        """Throw away staged edits and show the vehicle's values again."""
        if not self.pending_params:
            return
        names = list(self.pending_params)
        self.pending_params.clear()
        for name in names:
            row = self.param_rows.get(name)
            if row is not None and hasattr(self, "param_table"):
                self.param_table.blockSignals(True)
                self.param_table.setItem(row, 1, QTableWidgetItem(
                    self._fmt_param(self.last_known_params.get(name, 0))))
                self.param_table.blockSignals(False)
            self._paint_param_row(name)
        self._update_pending_label()
        self.statusBar().showMessage(
            f"Discarded {len(names)} staged change(s) - vehicle untouched")

    # ----- Parameter files (.param, Mission Planner compatible) -------------
    def save_parameters_to_file(self):
        """Write the vehicle's parameters to a .param file.

        Deliberately saves what the FC confirmed, NOT the staged edits: this
        file is a backup of the aircraft's configuration, and the whole point
        of taking one is to be able to get back to how the vehicle actually
        is. Staged edits are called out so that is never a silent surprise."""
        if not self.last_known_params:
            self.statusBar().showMessage(
                "No parameters loaded - press Refresh Parameters first")
            return
        default = os.path.join(
            os.path.expanduser("~"),
            f"gcs_params_{time.strftime('%Y%m%d_%H%M%S')}.param")
        path, _ = QFileDialog.getSaveFileName(
            self, "Save Parameters", default,
            "Parameter files (*.param);;All files (*)")
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write("# HIT Integrated GCS parameter dump\n")
                f.write(f"# Saved {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
                f.write(f"# {len(self.last_known_params)} parameters "
                        "as confirmed by the vehicle\n")
                for name in sorted(self.last_known_params):
                    f.write(f"{name},{float(self.last_known_params[name]):.6f}\n")
        except OSError as e:
            QMessageBox.critical(self, "Save Failed",
                                 f"Could not write {path}:\n{e}")
            return
        msg = f"Saved {len(self.last_known_params)} parameters to {path}"
        if self.pending_params:
            msg += (f" (the {len(self.pending_params)} staged change(s) were "
                    "NOT included - the file holds the vehicle's values)")
        self.statusBar().showMessage(msg)
        self.log_message(
            f"Saved {len(self.last_known_params)} parameters to file", "success")

    def load_parameters_from_file(self):
        """Read a .param file and STAGE it. Nothing is sent to the aircraft
        here - the operator reviews the gold rows and presses Write."""
        if not self.last_known_params:
            self.statusBar().showMessage(
                "Refresh Parameters first, so loaded values can be checked "
                "against the vehicle")
            return
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Parameters", os.path.expanduser("~"),
            "Parameter files (*.param *.parm *.txt);;All files (*)")
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                lines = f.readlines()
        except OSError as e:
            QMessageBox.critical(self, "Load Failed",
                                 f"Could not read {path}:\n{e}")
            return

        parsed, bad_lines = self._parse_param_file(lines)
        if not parsed:
            QMessageBox.warning(
                self, "Nothing Loaded",
                f"No parameters could be read from {os.path.basename(path)}.\n\n"
                "Expected lines like 'RTL_ALT,3000' or 'RTL_ALT 3000'.")
            return

        staged, unchanged, unknown = 0, 0, []
        for name, value in parsed.items():
            if name not in self.last_known_params:
                # Writing a name the FC does not have cannot succeed, and
                # each attempt costs a 5 s read timeout. Report, don't try.
                unknown.append(name)
                continue
            if abs(value - float(self.last_known_params[name])) < 1e-9:
                unchanged += 1
                continue
            self.pending_params[name] = value
            self._paint_param_row(name)
            staged += 1
        self._update_pending_label()

        summary = (f"Loaded {os.path.basename(path)}: {staged} change(s) staged, "
                   f"{unchanged} already matching")
        if unknown:
            summary += f", {len(unknown)} not on this vehicle"
        if bad_lines:
            summary += f", {bad_lines} unreadable line(s)"
        self.statusBar().showMessage(summary)
        self.log_message(summary, "warning" if (unknown or bad_lines) else "info")
        if staged:
            QMessageBox.information(
                self, "Parameters Loaded",
                f"{summary}.\n\nNothing has been sent to the vehicle yet. "
                "Review the highlighted rows, then press "
                "'Write Changes to Vehicle'.")
        else:
            QMessageBox.information(
                self, "Parameters Loaded",
                f"{summary}.\n\nNo staged changes - the file matches the "
                "vehicle (for the parameters it has).")

    @staticmethod
    def _parse_param_file(lines):
        """Accept both common layouts: Mission Planner's 'NAME,VALUE' (or
        whitespace-separated), and QGroundControl's 5-column
        'sysid compid NAME VALUE type'. Returns ({name: value}, bad_count)."""
        parsed, bad = {}, 0
        for raw in lines:
            line = raw.strip()
            if not line or line.startswith(("#", "//")):
                continue
            fields = [p for p in line.replace(",", " ").split() if p]
            if len(fields) >= 5 and fields[0].isdigit() and fields[1].isdigit():
                name, value_text = fields[2], fields[3]     # QGC layout
            elif len(fields) >= 2:
                name, value_text = fields[0], fields[1]     # MP layout
            else:
                bad += 1
                continue
            try:
                parsed[name.upper()] = float(value_text)
            except ValueError:
                bad += 1
        return parsed, bad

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
            self._refresh_connect_button("connecting")
            self._set_link_status("Connecting...")
            if self.map_ready:
                self.map_view.page().runJavaScript("clearPath();")
            self.mav_thread = MavlinkThread(conn_string, baud=baud)
            self.mav_thread.telemetry.connect(self.update_telemetry)
            self.mav_thread.position.connect(self.update_position)
            self.mav_thread.status.connect(self.on_status)
            self.mav_thread.mission_status.connect(self.on_mission_status)
            self.mav_thread.mission_downloaded.connect(self.on_mission_downloaded)
            # Optional backend capability, like home_position below: older
            # mavlink_thread builds have no mission-clear support.
            if hasattr(self.mav_thread, "mission_cleared"):
                self.mav_thread.mission_cleared.connect(self.on_mission_cleared)
            self.mav_thread.param_received.connect(self.on_param_received)
            if hasattr(self.mav_thread, "param_batch"):
                self.mav_thread.param_batch.connect(self.on_param_batch)
            if hasattr(self.mav_thread, "param_write_progress"):
                self.mav_thread.param_write_progress.connect(
                    self.on_param_write_progress)
                self.mav_thread.param_write_done.connect(
                    self.on_param_write_done)
            if hasattr(self.mav_thread, "param_get_done"):
                self.mav_thread.param_get_done.connect(self.on_param_get_done)
            if hasattr(self.mav_thread, "home_position"):
                self.mav_thread.home_position.connect(self.on_home_position)
            else:
                self.log_message(
                    "mavlink_thread has no home_position signal - the Plan "
                    "screen cannot show the vehicle's real home", "warning")
            self.mav_thread.start()
            self._refresh_vehicle_selector()     # "Identifying vehicle..."
        else:
            self.mav_thread.stop()
            self.mav_thread = None
            self._reset_connection_ui()
            self.statusBar().showMessage("Disconnected")

    def _reset_connection_ui(self):
        self._refresh_connect_button("disconnected")
        self._set_link_status("Disconnected")
        self.armed = None
        self._set_arm_status(None)
        for box in (self.hdop_box, self.info_box):
            for lbl in box.value_labels.values():
                lbl.setText("--")
        self.horizon_widget.clear_all()
        self.current_mode_name = None
        self.last_gps_sats = None
        self.last_hdop = None
        self.last_battery = None
        # False when the FC reads no pack voltage (on USB, no flight battery)
        self.battery_present = None
        self.last_gps_fix = None
        self.last_ekf_ok = None
        # Link down: re-detect the vehicle from its next heartbeat. This
        # also restyles every mode button (nothing is lit without a link)
        # and re-applies the flight-control lock.
        self._clear_vehicle_detection()

    def on_status(self, text):
        self.statusBar().showMessage(text)
        # mirror every status line into the event log with a severity
        low = text.lower()
        if text.startswith("Connection failed") or \
                text.startswith("Connection lost"):
            self.log_message(text, "error")
        elif "fail" in low or "error" in low or "reject" in low:
            self.log_message(text, "error")
        elif "warn" in low or "prearm" in low:
            self.log_message(text, "warning")
        elif text == "Connected":
            self.log_message("Connected to vehicle", "success")
        else:
            self.log_message(text, "info")
        # The link thread re-dials a dropped link itself, so "Connection lost"
        # is no longer terminal: while it is retrying the session is still
        # ours, and only the instrument values are stale. Tearing the session
        # down here would orphan the thread that is busy recovering it.
        retrying = ("reconnect" in low)
        if text in ("Connected", "Reconnected"):
            self._refresh_connect_button("connected")
            self._set_link_status("Connected", active=True)
        elif retrying:
            # Blank the instruments - the numbers on screen are from before
            # the dropout and must not be read as live - but keep the link.
            self._reset_connection_ui()
            self._refresh_connect_button("reconnecting")
            self.connect_status_label.setText("\u25CF Reconnecting...")
            self.connect_status_label.setStyleSheet(
                self._status_line_style(HIT_RED, bold=True))
        elif text.startswith("Connection failed") or text.startswith("Connection lost"):
            self._reset_connection_ui()
            self.mav_thread = None
            self._refresh_vehicle_selector()

    def on_mission_status(self, text):
        self.statusBar().showMessage(text)
        self.log_message(f"Mission: {text}", "notice")
        if self.mission_planner_window is not None:
            self.mission_planner_window.on_mission_status(text)

    def on_mission_downloaded(self, waypoints):
        if self.mission_planner_window is not None:
            self.mission_planner_window.on_mission_downloaded(waypoints)

    def on_mission_cleared(self, accepted):
        """The vehicle's mission is gone, so the Data map must not keep
        showing it. Cleared here rather than only in the Plan window, because
        the Data map has to end up empty even if the Plan window was closed
        (or was never opened) since the mission was drawn."""
        if accepted:
            self.show_mission_waypoints([])
            self.log_message("Mission cleared on vehicle", "warning")
        else:
            self.log_message(
                "Vehicle mission NOT cleared - it still holds the old mission",
                "error")
        if self.mission_planner_window is not None:
            self.mission_planner_window.on_mission_cleared(accepted)

    def _get_arm_safety_warnings(self):
        # Telemetry values can be the placeholder "--" (a string) when there
        # is no fix / no data / disconnected. Only compare real numbers, or a
        # str < int comparison raises TypeError and crashes the app.
        #
        # Missing data is itself a warning. This used to skip every check when
        # a value was not a number, so a GCS that had received no telemetry at
        # all - the state on any fresh connection, before the first GPS and
        # battery messages arrive - told the operator "All pre-arm checks
        # passed" without having checked one thing. Not knowing is not the
        # same as being fine, and this dialog is the last thing a human reads
        # before a propeller turns.
        warnings = []
        if not isinstance(self.last_gps_sats, (int, float)):
            warnings.append("No GPS satellite count received yet")
        elif self.last_gps_sats < MIN_SATS_FOR_ARM:
            warnings.append(f"Low GPS satellite count: {self.last_gps_sats} (recommended \u2265 {MIN_SATS_FOR_ARM})")
        if not isinstance(self.last_hdop, (int, float)):
            warnings.append("No GPS accuracy (HDOP) received yet")
        elif self.last_hdop > MAX_HDOP_FOR_ARM:
            warnings.append(f"Poor GPS accuracy (HDOP {self.last_hdop}, recommended \u2264 {MAX_HDOP_FOR_ARM})")
        if self.battery_present is False:
            warnings.append("No flight battery detected - the flight "
                            "controller reads no pack voltage")
        elif not isinstance(self.last_battery, (int, float)):
            warnings.append("No battery level received yet")
        elif self.last_battery < MIN_BATTERY_FOR_ARM:
            warnings.append(f"Low battery: {self.last_battery}% (recommended \u2265 {MIN_BATTERY_FOR_ARM}%)")
        # Fix type and EKF health: a 3D fix with few satellites still flies
        # badly, and a healthy-looking GPS with an unhappy EKF is exactly the
        # case that drifts on takeoff.
        if self.last_gps_fix in (None, "", "Unknown"):
            warnings.append("No GPS fix type received yet")
        elif self.last_gps_fix in ("No GPS", "No Fix", "2D Fix"):
            warnings.append(f"GPS fix is {self.last_gps_fix} (3D Fix or better needed)")
        if self.last_ekf_ok is None:
            warnings.append("No EKF status received yet")
        elif not self.last_ekf_ok:
            warnings.append("EKF is not healthy (attitude/velocity/position estimate)")
        return warnings

    def send_arm(self):
        if self.mav_thread is None:
            self.statusBar().showMessage("Cannot arm: not connected")
            return
        if self.armed:
            self.statusBar().showMessage("Vehicle is already armed")
            return
        if not self.flight_command_allowed("Arm"):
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
        self.mav_thread.queue_arm(True, interface=self.selected_interface)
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

    def _flight_value(self, name, value):
        """Write a top-strip value into every interface's strip, so the one
        switched to next is already current."""
        for box in getattr(self, "flight_boxes", {"": self.flight_box}).values():
            box.set_value(name, value)

    def update_telemetry(self, data):
        # Identity first: the rest of this update may depend on which
        # interface is now on screen.
        if any(k in data for k in ("vehicle", "sysid", "mav_type")):
            self._on_vehicle_identity(data)
        if "hdop" in data:
            self.hdop_box.set_value("HDOP", data["hdop"])
            self.last_hdop = data["hdop"] if isinstance(data["hdop"], (int, float)) else None
        if "gps" in data:
            self.hdop_box.set_value("Sat", data["gps"])
            self.last_gps_sats = data["gps"] if isinstance(data["gps"], (int, float)) else None
        if "gps_fix" in data:
            self.horizon_widget.update_field(gps_text=data["gps_fix"])
            self.last_gps_fix = data["gps_fix"]
        if "ekf_ok" in data:
            self.last_ekf_ok = data["ekf_ok"]
        if "lat" in data:
            self.info_box.set_value("Latitude", data["lat"])
        if "lon" in data:
            self.info_box.set_value("Longitude", data["lon"])
        if "alt_amsl" in data and isinstance(data["alt_amsl"], (int, float)):
            self.drone_alt_amsl = float(data["alt_amsl"])
        if "alt" in data:
            if isinstance(data["alt"], (int, float)):
                self.drone_alt = float(data["alt"])
            if self.drone_alt_amsl is not None:
                self.info_box.set_value(
                    "Altitude", f'{data["alt"]} m  ({self.drone_alt_amsl:.0f} AMSL)')
            else:
                self.info_box.set_value("Altitude", f'{data["alt"]} m')
            self.horizon_widget.update_field(altitude=data["alt"])
        if "speed" in data:
            self.horizon_widget.update_field(speed=data["speed"])
            self._flight_value("GS", f'{data["speed"]} m/s')
        if "wp_dist" in data:
            self._flight_value("To WP", _fmt_distance(data["wp_dist"]))
        if "dist_home" in data:
            self._flight_value("To Home", _fmt_distance(data["dist_home"]))
        if "battery_v" in data:
            v = data["battery_v"]
            self._flight_value("Volts", "--" if v is None else f"{v:.1f} V")
        if "battery_a" in data:
            a = data["battery_a"]
            # Shown in milliamps as asked. None means the flight controller
            # has never reported a current reading at all (no sensor
            # fitted); printing 0 mA there would claim the aircraft draws
            # nothing while it climbs on all four lift motors.
            self._flight_value(
                "Current", "--" if a is None else f"{a * 1000:.0f} mA")
        if "battery_present" in data:
            if data["battery_present"] is False and self.battery_present is not False:
                self.log_message("No flight battery detected (no pack voltage) - "
                                 "battery %, volts and current shown as --", "warning")
            self.battery_present = data["battery_present"]
        if "battery" in data:
            pct = data["battery"]
            # No battery monitor fitted reports "--"; "-- %" read as a value.
            self._flight_value(
                "Battery", f"{pct} %" if isinstance(pct, (int, float)) else "--")
            self.last_battery = data["battery"] if isinstance(data["battery"], (int, float)) else None
            self.horizon_widget.update_field(battery=data["battery"])
        if "roll" in data and "pitch" in data:
            self.horizon_widget.update_field(roll=data["roll"], pitch=data["pitch"])
            if isinstance(data["roll"], (int, float)):
                self.drone_roll = data["roll"]
            if isinstance(data["pitch"], (int, float)):
                self.drone_pitch = data["pitch"]
        if "heading" in data:
            self.horizon_widget.update_field(heading=data["heading"])
            self._push_drone_heading(data["heading"])
        if "vtol_state" in data:
            self.horizon_widget.update_field(vtol_state=data["vtol_state"])
        if "airspeed" in data:
            self.horizon_widget.update_field(airspeed=data["airspeed"])
            self._flight_value("AS", f'{data["airspeed"]} m/s')
        if "climb" in data:
            self.horizon_widget.update_field(climb=data["climb"])
            c = data["climb"]
            self._flight_value(
                "VS", f"{c:+.1f} m/s" if isinstance(c, (int, float)) else "--")
        if "throttle" in data:
            t = data["throttle"]
            self._flight_value(
                "Throttle", f"{t} %" if isinstance(t, (int, float)) else "--")
        if "wind_speed" in data:
            self.horizon_widget.update_field(wind_speed=data["wind_speed"])
        if "wind_dir" in data:
            self.horizon_widget.update_field(wind_dir=data["wind_dir"])
        if "mode" in data:
            if data["mode"] != self.current_mode_name:
                self.log_message(f"Flight mode: {data['mode']}", "notice")
            self.current_mode_name = data["mode"]
            self.horizon_widget.update_field(mode=data["mode"])
            self._refresh_mode_highlight()
        if "armed" in data:
            new_armed = data["armed"]
            if new_armed != self.armed:
                self.log_message(
                    "Vehicle ARMED" if new_armed else "Vehicle DISARMED",
                    "warning" if new_armed else "notice")
            self.armed = new_armed
            self.horizon_widget.update_field(armed=data["armed"])
            self._refresh_arm_button()
            self._set_arm_status(self.armed)

    @pyqtSlot(float, float)
    def update_position(self, lat, lon):
        self.drone_lat, self.drone_lon = lat, lon
        hdg = ("null" if self.drone_heading is None
               else f"{float(self.drone_heading):.1f}")
        if self.map_ready:
            self.map_view.page().runJavaScript(
                f"updateDrone({lat}, {lon}, {hdg});")
        # mirror the live marker onto the Plan map if it is open
        if self.mission_planner_window is not None:
            self.mission_planner_window.update_drone_position(
                lat, lon, self.drone_heading)
            self.mission_planner_window.center_on_drone(lat, lon)

    def on_home_position(self, lat, lon, alt):
        """HOME_POSITION from the vehicle - the authoritative home."""
        changed = (self.home_lat != lat or self.home_lon != lon)
        self.home_lat, self.home_lon, self.home_alt = lat, lon, alt
        if changed:
            self.log_message(
                f"Home position: {lat:.7f}, {lon:.7f}, {alt:.2f} m AMSL", "notice")
        if self.mission_planner_window is not None:
            self.mission_planner_window.show_home(lat, lon, alt, source="vehicle")

    def _push_drone_heading(self, heading):
        """Rotate the map icons to the vehicle's heading.

        ATTITUDE/VFR_HUD can arrive at 10-50 Hz. Pushing every sample across
        the Python->WebEngine bridge would flood it to redraw turns no one
        can see, so send only on a visible change and never faster than
        10 Hz. The icon's CSS transition smooths the gaps."""
        if not isinstance(heading, (int, float)):
            return
        heading = float(heading) % 360.0
        self.drone_heading = heading
        now = time.monotonic()
        if self._last_heading_sent is not None:
            delta = abs(heading - self._last_heading_sent)
            delta = min(delta, 360.0 - delta)    # 359 -> 1 deg is a 2 deg turn
            if delta < 2.0 or (now - self._last_heading_push) < 0.1:
                return
        self._last_heading_sent = heading
        self._last_heading_push = now
        if self.map_ready:
            self.map_view.page().runJavaScript(f"setDroneHeading({heading:.1f});")
        if self.mission_planner_window is not None:
            self.mission_planner_window.set_drone_heading(heading)

    def set_flight_mode(self, mode_name, interface=None):
        """Request a mode by name. The number comes from the table of the
        interface the button belongs to, and is sent only if that
        interface matches the connected vehicle."""
        interface = interface or self.selected_interface
        if self.mav_thread is None:
            self.statusBar().showMessage(f"Cannot set {mode_name}: not connected")
            return
        if not self.flight_command_allowed(f"Mode {mode_name}", interface):
            return
        mode_number = VEHICLE_PROFILES[interface]["modes"].get(mode_name)
        if mode_number is None:
            return
        self.mav_thread.queue_set_mode(mode_number, interface=interface)
        self.statusBar().showMessage(f"Requesting mode: {mode_name}...")

    def send_takeoff(self, interface=None):
        interface = interface or self.selected_interface
        if self.mav_thread is None:
            self.statusBar().showMessage("Cannot takeoff: not connected")
            return
        if not self.flight_command_allowed("Takeoff", interface):
            return
        guided = VEHICLE_PROFILES[interface]["modes"]["GUIDED"]
        edit = getattr(self, "takeoff_alt_edits", {}).get(
            interface, self.takeoff_alt_edit)
        try:
            alt = float(edit.text().strip())
        except ValueError:
            self.statusBar().showMessage("Invalid takeoff altitude")
            return
        if alt <= 0 or alt > 120:
            self.statusBar().showMessage("Takeoff altitude should be between 1 and 120 m")
            return

        # NAV_TAKEOFF is only accepted in GUIDED: sent in FBWA (or any other
        # mode) the vehicle rejects it and sits there, armed, on the pad.
        # Warning about the mode and then sending the command anyway just
        # produced that rejection, so switch first - the same thing right-click
        # Go-to already does before it commands a position.
        needs_guided = (self.current_mode_name and
                        self.current_mode_name != "GUIDED")
        mode_note = ("\n\nVehicle is in %s mode. Takeoff requires GUIDED; the "
                     "command will switch it to GUIDED." % self.current_mode_name
                     if needs_guided else "")

        warnings = []
        if not self.armed:
            warnings.append("Vehicle is not armed yet.")

        if warnings:
            msg = "Pre-takeoff check found issues:\n\n" + "\n".join(f"\u2022 {w}" for w in warnings)
            msg += mode_note + "\n\nSend takeoff command anyway?"
            reply = QMessageBox.warning(
                self, "Pre-Takeoff Safety Check", msg,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
        else:
            reply = QMessageBox.question(
                self, "Confirm Takeoff",
                f"All pre-takeoff checks passed.\n\nSend takeoff command to "
                f"{alt} m?" + mode_note,
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
        if reply != QMessageBox.StandardButton.Yes:
            return
        if needs_guided:
            self.mav_thread.queue_set_mode(guided, interface=interface)
            self.log_message(
                f"Takeoff: switching {self.current_mode_name} -> GUIDED first",
                "notice")
        self.mav_thread.queue_takeoff(alt, interface=interface)
        self.statusBar().showMessage(f"Sending takeoff to {alt} m...")

    def send_command(self, name):
        if self.mav_thread is None:
            self.statusBar().showMessage(f"Cannot {name}: not connected")
        else:
            self.statusBar().showMessage(f"{name}: (real command sending comes in a later phase)")

    def closeEvent(self, event):
        # Tool windows normally refuse to close (they just hide), so they
        # must be told this is a real shutdown - otherwise they stay on
        # screen after the main window is gone, backed by a stopped thread.
        for win in getattr(self, "_tool_windows", {}).values():
            win._force_close = True
            win.close()
        if self.mission_planner_window is not None:
            self.mission_planner_window.close()
        if getattr(self, "_swarm_window", None) is not None:
            self._swarm_window.shutdown()      # closes every swarm link
        # a tile download can easily still be running - stop it or the app
        # hangs on exit waiting for the worker
        if self._area_tile_thread is not None and self._area_tile_thread.isRunning():
            self._area_tile_thread.cancel()
            self._area_tile_thread.wait(5000)
        if self.mav_thread is not None:
            self.mav_thread.stop()
        # a probe may still be scanning sources - stop it first, or the
        # app lingers waiting on its worker thread
        self.stop_camera_probe()
        if self.camera_thread is not None:
            self.camera_thread.stop()
        self.stop_hud_camera_probe()
        if self.hud_camera_thread is not None:
            self.hud_camera_thread.stop()
        if getattr(self, "pod_features", None) is not None:
            self.pod_features.stop()
        if getattr(self, "pod_thread", None) is not None:
            self.pod_thread.stop()
            self.pod_thread.wait(3000)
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


def _set_windows_app_id():
    """Give the process its own taskbar identity on Windows.

    Without this every window we open is grouped under the host interpreter
    (python.exe) and inherits its icon. With it, the GCS window and each
    sub-window appear as GCS taskbar buttons - grouped under this app, each
    with its own live preview thumbnail. No-op off Windows."""
    if sys.platform != "win32":
        return
    try:
        import ctypes
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(
            "HIT.GroundControlStation")
    except Exception:
        pass    # cosmetic only - never block startup over a taskbar icon


def main():
    _set_windows_app_id()
    # Must be set before the QApplication is constructed - Qt reads it once.
    os.environ.setdefault("QT_SCALE_FACTOR", str(UI_SCALE))
    app = QApplication(sys.argv)
    app.setApplicationName("HIT Ground Control Station")
    app.setWindowIcon(app_icon())
    _install_crash_guard()
    window = GroundControlStation()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()