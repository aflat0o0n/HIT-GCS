# HIT Integrated GCS — Complete Project Context

**Purpose of this file.** A single self-contained briefing for an AI agent or model that
has never seen this repository. It describes the whole system — architecture, every
module, the UI layout, the exact colour theme, all data contracts between layers, the
threading model, and the rules that must not be broken. Read this before changing code.

**Authority.** Symbol names (classes, functions, signals, dict keys, JS functions) are
authoritative. Line numbers are anchors as of 2026-08 and drift as the code changes —
grep for the name, don't trust the number.

**Not covered here:** ArduPilot/MAVLink protocol semantics. Upstream docs
(ardupilot.org, mavlink.io) are the authority on vehicle behaviour.

---

## 1. What this project is

A desktop **Ground Control Station** for ArduPilot / MAVLink vehicles, specialised for
**VTOL / QuadPlane** aircraft, built by and for **Heavy Industries Taxila (HIT)**,
Pakistan. One operator window: connect to a vehicle (real telemetry radio or Mission
Planner SITL), watch live telemetry on a synthetic horizon and a map, fly the aircraft,
plan and upload missions, read/write parameters, and view a video feed — all working
**offline** in a field with no internet.

- Language: **Python 3.10+**. GUI toolkit: **PyQt6** (+ PyQt6-WebEngine).
- MAVLink: **pymavlink**. Optional service layer: **FastAPI + uvicorn**.
- Video: **OpenCV (cv2)**, optionally **GStreamer**.
- Maps: **Leaflet** (vendored locally) over locally-served raster tiles.
- Target platform: Windows primarily (also Linux). Not mobile — see §14.

Everything runs in **one process**: the PyQt6 GUI imports the MAVLink engine and drives
it in-process. There is no server to start and no web page to open for normal use.

---

## 2. Repository layout

```
HIT-integrated-GCS/
├── run.py                    # launcher — python run.py  (the normal entry point)
├── HIT_GCS.bat               # Windows double-click launcher
├── README.md                 # human-facing overview
├── docs/                     # 19-file human-facing wiki (~1850 lines)
├── GCS_Project/              # ===== FRONTEND =====
│   ├── gcs_frontend_pyqt6.py # 4.7k lines — the entire GUI. The main file.
│   ├── mavlink_thread.py     # Qt worker: signals/queue API over the Bridge
│   ├── swarm_window.py       # Swarm window: several drones at once (see §6.12)
│   ├── backend_link.py       # sys.path shim so GCS/ is importable
│   ├── download_tiles.py     # offline tile downloader (standalone script)
│   ├── download_leaflet.py   # fetches leaflet.js/.css into leaflet/
│   ├── clean_bad_tiles.py    # deletes corrupt tiles
│   ├── test_connection.py    # 21-line link smoke test
│   ├── assets/               # hit_logo.png, horizon_sky.jpg, vtol.svg
│   ├── leaflet/              # vendored leaflet.js + leaflet.css
│   ├── map_tiles/            # ~399 MB pre-packed street/ + satellite/ tiles
│   ├── camera_captures/      # photos/ and videos/ written at runtime
│   └── Mission Planner/      # bundled MP config + SITL binaries (external tool)
└── GCS/                      # ===== BACKEND =====
    ├── mavlink_bridge.py     # 979 lines — THE MAVLINK ENGINE (class Bridge)
    ├── swarm_engine.py       # multi-drone MAVLink engine, no Qt (see §6.12)
    ├── swarm_spacing.py      # keeping drones apart: give-way rules, spread-out, AVD params
    ├── GCS_backend_service.py# 480 lines — optional FastAPI REST + WebSocket
    ├── backend_inprocess.py  # starts FastAPI on a daemon thread
    ├── Drone_client.py       # Qt client that talks to the REST service over HTTP
    ├── main.py               # entry point for the REST-variant packaged build
    ├── GCS_launcher.py       # alternate launcher: spawns router + backend
    ├── connect_dialog.py     # connection dialog for the REST variant
    ├── test_flight.py        # end-to-end SITL flight test
    ├── gcs.spec              # PyInstaller spec
    ├── build_windows.bat / build_linux.sh
    └── gcs_config.example.json
```

### File sizes (orientation — where the code actually lives)

| File | Lines | Weight |
| --- | ---: | --- |
| `GCS_Project/gcs_frontend_pyqt6.py` | 4761 | 60% of the codebase. Everything UI. |
| `GCS/mavlink_bridge.py` | 979 | The flight engine. |
| `GCS/GCS_backend_service.py` | 480 | Optional REST wrapper. |
| `GCS/Drone_client.py` | 352 | REST-variant client (not used by the desktop app). |
| `GCS_Project/mavlink_thread.py` | 343 | GUI ⇄ engine adapter. |
| everything else | < 200 each | support scripts. |

---

## 3. Architecture and process model

### The normal (desktop) path — one process

```
run.py
  └─ sys.path += GCS_Project/
     └─ gcs_frontend_pyqt6.main()
          ├─ QApplication
          └─ GroundControlStation (QMainWindow)
               ├─ LocalTileServer  → http://127.0.0.1:8765  (serves leaflet/, map_tiles/, assets/)
               ├─ QWebEngineView   → Leaflet map HTML (built in-Python from a template)
               ├─ CameraThread     → OpenCV / GStreamer frames
               └─ MavlinkThread (QThread)          [GCS_Project/mavlink_thread.py]
                    └─ Bridge (in-process)         [GCS/mavlink_bridge.py]
                         └─ pymavlink → serial / TCP / UDP → flight controller
```

Import chain that makes the backend reachable from the frontend:

```
gcs_frontend_pyqt6.py:665   from mavlink_thread import MavlinkThread   # deliberate mid-file import
mavlink_thread.py:29        import backend_link        # side effect: sys.path += ../GCS
mavlink_thread.py:30        from mavlink_bridge import Bridge
```

`backend_link.py` searches sibling folders `GCS`, `HIL_GCS_v1.2`, `HIL_GCS` for
`mavlink_bridge.py`, and honours the `HIT_GCS_BACKEND_DIR` environment variable as an
override. It raises a fixable error message if the backend folder was moved.

### The optional (REST) path — not used by the desktop GUI

```
GCS_backend_service.py (FastAPI)  --HTTP/WS-->  any client (Drone_client.py, browser, phone)
        └─ Bridge  --MAVLink-->  flight controller
```

`mavlink_bridge.py` is the **single source of truth for flight logic**. The FastAPI
service is a thin optional wrapper. Never fork engine logic into the service or the GUI.

---

## 4. `GCS/mavlink_bridge.py` — the MAVLink engine

Pure pymavlink + threads. No Qt, no FastAPI, no HTTP. **Every command blocks until the
flight controller's real acknowledgment and returns the actual result. Nothing is
fire-and-forget.**

### Module constants

| Name | Default | Meaning |
| --- | --- | --- |
| `DEFAULT_CONNECTION` | `udp:127.0.0.1:14551` | env `GCS_CONNECTION` |
| `DEFAULT_BAUD` | `115200` | env `GCS_BAUD` |
| `ACK_TIMEOUT_S` | `3.0` | how long a command waits for COMMAND_ACK |
| `HEARTBEAT_STALE_S` | `5.0` | link considered stale |
| `HEARTBEAT_LOST_S` | `10.0` | supervisor reconnects after this silence |
| `GCS_SOURCE_SYSTEM` | `254` | env `GCS_SOURCE_SYSTEM` |
| `LOG_DIR` | env `GCS_LOG_DIR` | per-flight CSV logs |

**Why source_system 254 and never 255:** 255 is Mission Planner's ID. Using it makes the
FC or a router confuse this GCS with a Mission Planner running on the same link.

**GCS heartbeat.** `_heartbeat_loop` sends a `MAV_TYPE_GCS` HEARTBEAT at 1 Hz while
connected, bound to one link so a reconnect retires the old loop. ArduPilot's GCS
fail-safe (`FS_GCS_ENABL`) is driven by it, and only counts IDs in
`MAV_GCS_SYSID`..`MAV_GCS_SYSID_HI` (default 255). `FailSafePage` therefore adds 254 to
that range when GCS FailSafe is turned on (see §6.7). Without the heartbeat the fail-safe
fired on the ground and never fired in flight (ArduPlane 4.7 SITL,
`tools/failsafe_sitl_flight.py`).

### `class Bridge`

State lives in `self.state`, a flat dict returned (copied) by `snapshot()`:

```
lat, lon, alt_rel, alt_amsl
mode, armed
roll, pitch, yaw
groundspeed, airspeed, climb, throttle, heading
wind_speed, wind_dir
battery_v, battery_a, battery_pct
gps_fix, gps_fix_name, satellites, hdop
ekf_ok, ekf_flags
vehicle          # "copter" | "plane" | "vtol"
vtol_state       # "mc" | "fw" | "transition_to_fw" | "transition_to_mc" | "undefined"
landed_state     # 1 = on ground, 2 = in air  (EXTENDED_SYS_STATE)
current_wp, wp_dist
home_lat, home_lon, home_alt
last_heartbeat
link_alive       # derived in snapshot()
```

### Public API

| Method | Returns / notes |
| --- | --- |
| `connect(connection, baud=115200)` | Blocks up to 15 s for a heartbeat; raises `ConnectionError` if none. Hardens the UDP socket, pins the UDP peer, requests streams, starts the RX thread. |
| `disconnect()` / `teardown()` | Closes the link; `_want_link=False` so the supervisor won't fight it. |
| `start_supervisor(connection, baud)` | Auto-reconnect loop after `HEARTBEAT_LOST_S`. |
| `snapshot()` | dict of current vehicle state (see above). |
| `arm(bool)` | `{"accepted": bool, "result": str}` |
| `set_mode(str)` / `set_mode_number(int)` | same ack shape |
| `available_modes()` | modes valid for the connected vehicle family |
| `takeoff(alt_m)`, `land()`, `rtl(vtol_land=False)` | ack shape |
| `pause()`, `resume()` | ack shape |
| `change_speed(speed_ms, airspeed=True)`, `change_altitude(alt_m)` | ack shape |
| `goto(lat, lon, alt_m)` | GUIDED reposition |
| `set_home(use_current, lat, lon, alt)` | **alt is AMSL** (DO_SET_HOME param7) |
| `set_current_wp(seq)` | ack shape |
| `vtol_transition(to_fixed_wing: bool)` | ack shape |
| `mission_download(kind="mission")` | `list[dict]`, includes seq 0 (home) |
| `mission_upload(waypoints, on_progress=None)` | `{"accepted","result","items_uploaded","waypoints","takeoff_legs_added"}` — a positioned TAKEOFF is followed by a NAV_WAYPOINT at the same spot (`expand_takeoff_legs`), since ArduPilot ignores a takeoff item's lat/lon and would otherwise climb at home and skip that waypoint |
| `mission_clear(kind="mission")` | `{"accepted","result"}` — MISSION_CLEAR_ALL |
| `mission_start()` | begin AUTO |
| `param_fetch_all(timeout_s=60, on_param=None)` | `{"count_received","count_expected","complete"}`; `on_param(name, value)` fires per parameter as it lands |
| `param_get(name)`, `param_set(name, value)` | set is verified by read-back |
| `events_since(seq)` | STATUSTEXT ring buffer (200 entries) |

### Threading and locking

- `_rx_loop` runs on a daemon thread and owns all message parsing → `self.state`.
- **Only the flight controller's HEARTBEAT drives vehicle type, mode and armed.**
  `is_autopilot_heartbeat()` rejects GCS, companion computer
  (ONBOARD_CONTROLLER), gimbal, camera, ADS-B, battery, OSD and similar types, and
  `MAV_AUTOPILOT_INVALID`. `connect()` waits for an autopilot heartbeat, then sets
  `master.target_system/target_component` and `_autopilot_comp` from it. The RX loop
  ignores heartbeats from any other component, and lists them in
  `state["other_components"]`, which `mavlink_thread` reports once each as a
  status line.
- `_lock` serialises outgoing sends.
- `_subs` / `_subscribe()` / `_unsubscribe()` give mission and parameter protocol
  handlers their own message queues so they don't race the RX loop.
- Flight CSV logging starts on arm and stops on disarm (`_log_start` / `_log_stop`).

### Platform hardening (do not remove)

- `_harden_udp()` sets `SIO_UDP_CONNRESET` on Windows so an ICMP "port unreachable"
  from a dead peer cannot kill the UDP socket.
- `_pin_udp_peer()` pins outgoing packets to the peer that sent the first heartbeat.
  Without it, shared-port UDP sends every command twice, which shows up as
  `MAV_MISSION_INVALID_SEQUENCE` on mission upload.

---

## 5. `GCS_Project/mavlink_thread.py` — the GUI ⇄ engine adapter

A `QThread` that owns a `Bridge`, polls `snapshot()` at **10 Hz**, and emits only
**changed** fields. Its public contract is what the GUI is written against.

### Signals

| Signal | Payload |
| --- | --- |
| `telemetry(dict)` | changed fields only (see key list below) |
| `position(float, float)` | lat, lon — emitted when lat/lon change |
| `status(str)` | human-readable link/command status |
| `mission_status(str)` | mission protocol progress and results |
| `mission_downloaded(list)` | `[{"lat","lon","alt","command","frame","param1".."param4"}, ...]`, home (seq 0) stripped. The command/frame/params are carried through deliberately: flattening them made every item read back as a plain WAYPOINT, so Read-then-Write silently replaced the vehicle's TAKEOFF and RTL with waypoints |
| `mission_cleared(bool)` | True **only** when the vehicle acknowledged the erase |
| `param_received(str, float)` | one parameter, streamed during a refresh |
| `home_position(float, float, float)` | lat, lon, alt **AMSL** |
| `param_get_done(list)` | end of `queue_param_get_many`: the names the vehicle did not answer for |

### Queue API (thread-safe; the GUI calls these from the UI thread)

`queue_arm(bool, interface=None)` · `queue_set_mode(int, interface=None)` ·
`queue_takeoff(float, interface=None)` · `queue_goto(lat, lon, alt, interface=None)` ·
`queue_set_home(lat, lon, alt)` ·
`queue_mission_upload(list)` · `queue_mission_download()` · `queue_mission_clear()` ·
`queue_param_refresh()` · `queue_param_get_many(names)` · `queue_param_set(name, value)` · `stop()`

Commands go into a `queue.Queue` and are executed by `_process_command_queue()` at the
top of each 10 Hz tick, dispatched to `_do_*` handlers.

`interface` (`"vtol"` / `"copter"`) names the GUI interface a flight command was built
for. `_interface_refusal()` re-checks it against `bridge.state["vehicle"]` **at send
time** (via `interface_for_vehicle()`: plane/vtol → `"vtol"`, copter → `"copter"`,
anything else → `None`) and refuses with a `status` line on a mismatch. Disarm is
never refused. `None` skips the check.

### Telemetry dict keys (the exact contract `update_telemetry` reads)

```
hdop        float or "--"          gps          int satellites
gps_fix     str (see GPS_FIX_TYPES) battery     int percent or "--"
speed       float groundspeed      airspeed     float
roll, pitch, heading  float degrees
wind_speed, wind_dir  float
vtol_state  int 0-4 (MAV_VTOL_STATE)
mode        str      armed        bool
vehicle     str Bridge family ("plane"|"vtol"|"copter"|"type_<n>") or None
sysid, mav_type  int — vehicle identity (same aircraft vs a different one)
climb       float m/s (VFR_HUD)   throttle     int percent
battery_present  bool - False when the FC reads < 2 V or 65.535 V (no pack,
            e.g. FC on USB); battery / battery_v / battery_a are then --/None
home_lat, home_lon, home_alt   float or None
lat, lon    float (only when a fix exists)
alt         float relative        alt_amsl     float or None
```

Home fields are re-sent as a group whenever any one of them changes, so a partial
update can never leave the Plan screen with a half-updated home.

---

## 6. `GCS_Project/gcs_frontend_pyqt6.py` — the GUI (the main file)

Single module, ~8550 lines. Layout of the file, in order:

| Region | Contents |
| --- | --- |
| 81–330 | Configuration constants + **colour theme** + ArduPilot mode tables + safety thresholds |
| 328–555 | `_build_plan_commands()`, `plan_param_spec()` and the rest of the plan-command metadata |
| 558–1105 | Tile plumbing: `TileValidator`, `TileCache`, `LocalTileServer` |
| 1108–1365 | Map HTML/JS templates and their builders (`build_map_html`, `build_plan_map_html`) |
| 1371 | `from mavlink_thread import ...` (deliberate mid-file import) |
| 1385–1755 | `AttitudeIndicator` — the HUD, all QPainter |
| 1759–2240 | Camera stack: GStreamer helpers, `GstProcessReader`, `CameraProbeThread`, `CameraThread` |
| 2242–3125 | Overlay boxes, `CameraSourceForm`, `GimbalPad`, `PodOverlay`, `CameraView` |
| 3126–3550 | Floating-panel system: `HorizonView`, `FloatGlass`, `FloatingPanel`, `MapOverlayContainer` |
| 3552–3658 | Window helpers: `app_icon`, `SUBWINDOW_FLAGS`, `fit_to_screen`, `present_window`, `_refresh_main_tabs` |
| 3660–3728 | `ToolWindow` — hosts Parameter / Log as independent windows |
| 3730–4004 | `PanelHandle` (the collapse/resize strip) and `WaypointTable` (drag-to-reorder grid) |
| 4006–5548 | `MissionPlannerWindow` — the Plan screen |
| 5550–5788 | Terrain elevation, tile maths, `TileDownloadThread`, `AreaDownloadDialog` |
| 5790–8492 | `GroundControlStation` — the main window (the bulk of the file) |
| 8494–8553 | `_install_crash_guard`, `_set_windows_app_id`, `main()` |

Line numbers drift with every change; the class and function names are what to search for.

### 6.1 Configuration constants (top of file)

| Constant | Value | Meaning |
| --- | --- | --- |
| `TILE_MIN_ZOOM` / `TILE_MAX_ZOOM` | 12 / 16 | zoom range with real tiles behind it |
| `AUTO_TILE_DOWNLOAD` | `True` | download tiles on first run, no prompt |
| `AUTO_TILE_SOURCE` | `"OpenStreetMap + Esri (no key)"` | key into `TILE_SOURCES` |
| `AUTO_TILE_API_KEY` | `""` | only for keyed providers (e.g. MapTiler). No dialog by design. |
| `AUTO_TILE_RETRIES` / `_RETRY_SECONDS` | 2 / 120 | field GCS may get connectivity minutes later |
| `MAP_CENTER_LAT/LON` | 33.675, 72.95 | Taxila / Rawalpindi, Pakistan |
| `LOCAL_TILE_PORT` | 8765 | the built-in HTTP server |
| `COVERAGE_MIN/MAX_LAT/LON` | 33.55–33.80, 72.75–73.15 | **must match `download_tiles.py`** |
| `MIN_SATS_FOR_ARM` | 6 | pre-arm check |
| `MAX_HDOP_FOR_ARM` | 2.0 | pre-arm check |
| `MIN_BATTERY_FOR_ARM` | 20 (%) | pre-arm check |
| `DEFAULT_TAKEOFF_ALT_M` | `"10"` | prefilled in the Actions panel |
| `HEARTBEAT_TIMEOUT_SECONDS` | 5 | link-loss threshold |

**Mode tables.** `PLANE_MODES` maps ArduPilot **Plane/QuadPlane** custom_mode numbers to
names (0 MANUAL … 25 LOITER_ALT_QLAND). `FLIGHT_MODE_NUMBERS` is the reverse.
`MODE_LIST = ["QSTABILIZE","MANUAL","GUIDED","CRUISE","AUTO"]` is what the Flight Modes
panel shows. **QuadPlane mode numbering is completely different from Copter's** — do not
substitute Copter tables.

`COPTER_MODES` / `COPTER_MODE_NUMBERS` / `COPTER_MODE_LIST` are the ArduCopter
equivalents for the Copter interface. `VEHICLE_PROFILES["vtol"|"copter"]` ties each
interface to its mode table, mode list, display names, Actions rows and map glyph
(`assets/vtol.svg` / `assets/copter.svg`). Always resolve a mode through the profile of
the interface whose button was pressed, never through a global table.

### 6.2 The map layer (Leaflet in QWebEngineView)

Two HTML templates, each a Python string with `__PLACEHOLDER__` tokens filled by
`_fill_map_template()`: `__DRONE_GLYPH_FN__`, `__CENTER_LAT__`, `__CENTER_LON__`,
`__PORT__`, `__MIN_ZOOM__`, `__MAX_ZOOM__`, `__COV_*__`.

- `DATA_MAP_HTML_TEMPLATE` → `build_map_html()` — the Data screen map.
- `PLAN_MAP_HTML_TEMPLATE` → `build_plan_map_html()` — the Plan screen map.
- `DRONE_GLYPH_JS` is defined **once** and injected into both, so the two maps cannot
  drift apart. The aircraft icon is `assets/vtol.svg`, served over the local tile server
  (it is ~750 kB of path data; inlining it would put a copy in each map's HTML), drawn
  nose-up at 0° so the CSS rotation angle *is* the compass heading.

Tiles are loaded from `http://127.0.0.1:8765/map_tiles/{street|satellite}/{z}/{x}/{y}.{png|jpg}`.
Leaflet itself is served from `http://127.0.0.1:8765/leaflet/`. Nothing hits the internet
at runtime.

#### Python → JavaScript API (called with `page().runJavaScript(...)`)

| Function | Map | Purpose |
| --- | --- | --- |
| `setLayer('street'\|'satellite')` | both | switch base layer |
| `updateDrone(lat, lon, hdg)` | both | move the aircraft marker, extend the trail |
| `setDroneHeading(hdg)` | both | rotate the icon only |
| `clearPath()` | data | wipe the flight trail (on connect) |
| `addMissionWaypoint(index, lat, lon)` | data | draw a committed mission waypoint |
| `clearMissionWaypoints()` | data | erase the mission overlay |
| `addWaypointMarker(index, lat, lon)` | plan | draggable, right-click-deletable; `index` is the 1-based TABLE ROW and is stored as `m.wpIndex` (rows whose command has no position are never drawn) |
| `clearWaypointMarkers()` | plan | erase all plan markers |
| `recenter(lat, lon)` | plan | centre the planning map |
| `setHomeMarker(lat, lon)` / `clearHomeMarker()` | plan | home marker |

#### JavaScript → Python (polled, because QWebChannel is not used)

| Read | Poller | Interval |
| --- | --- | --- |
| `activeLayer` (a JS variable) | `_poll_map_layer` → `_store_map_layer` | 1000 ms |
| `getGotoRequest()` → JSON `{seq,lat,lon}` | `_poll_goto_request` → `_handle_goto_request` | 300 ms |
| `getPlanEvents()` → JSON `{clickSeq,clickLat,clickLon,dragSeq,dragIndex,dragLat,dragLon,delSeq,delIndex}` | `MissionPlannerWindow._poll_map_click` → `_handle_plan_events` | 400 ms |

Each event carries a monotonically increasing `seq`; Python stores the last one it saw
(`_last_click_seq`, `_last_drag_seq`, `_last_del_seq`, `_last_goto_seq`) and ignores
repeats. **This is the only mechanism for map→Python events — preserve the seq pattern.**

### 6.3 `AttitudeIndicator` — the HUD

A single `QWidget` drawn entirely in `paintEvent` (~260 lines of QPainter): artificial
horizon, roll/pitch, compass strip, speed and altitude tapes, wind arrow, battery, GPS
fix text, armed state, flight mode, VTOL state. Fed by `update_field(**kwargs)`; reset by
`clear_all()`. Optionally composites `assets/horizon_sky.jpg` behind the horizon
(`background_horizon_frac = 0.30` is where the horizon sits in that photo).

Fixed instrument colours (deliberately **not** theme-swapped — real ADIs don't change
sky/ground for day/night):

| Constant | Value |
| --- | --- |
| `SKY_COLOR` | `QColor(40, 105, 175)` natural sky blue |
| `GROUND_COLOR` | `QColor(87, 74, 40)` earthy brown |
| `MARKER_COLOR` | `QColor(212, 176, 46)` gold aircraft symbol |
| `ARMED_COLOR` | gold `(212,176,46)` |
| `DISARMED_COLOR` | white |

Theme-aware members read at construction: `LINE_COLOR = TEXT`, `BORDER_COLOR = PANEL_EDGE`,
`TAPE_BG = PANEL` at alpha 215.

**Rule: nothing in this widget is simulated. Every value comes from a real MAVLink
message.** If a value is unknown it shows `--`, never a plausible-looking number.

### 6.4 Camera stack

| Piece | Role |
| --- | --- |
| `cv2_has_gstreamer()` | is OpenCV built with the GStreamer backend |
| `gst_launch_path()` | path to `gst-launch-1.0`, if the runtime is installed |
| `default_gst_pipeline(port=5600, codec="h264")` | the standard UDP downlink pipeline |
| `GstProcessReader` | reads raw BGR frames from a `gst-launch-1.0` subprocess (fallback when cv2 lacks GStreamer); exposes `read()` like `cv2.VideoCapture` |
| `CameraProbeThread` | tries every candidate source, best first, 2.5 s each; emits the first that produces frames |
| `CameraThread` | the live capture worker; also handles snapshots and recording |
| `AnalogFrameFixer` | for an `"analog"` spec (CVBS encoder): deinterlaces and corrects 720×576 / 720×480 to the camera's 4:3 or 16:9 shape |
| `CameraView` | the floating video widget: video label, status label, and a 30 px control strip (`STRIP_H = 30`) with ⚙ settings, Connect, 📷 photo, REC |

**Source spec dict** — the shape passed around everywhere:

```python
{"kind": "usb",     "value": 0,                 "label": "USB camera 0"}
{"kind": "network", "value": "rtsp://...",      "label": "network stream"}
{"kind": "network", "value": "rtsp://...",      "label": "CVBS encoder",
 "analog": {"deinterlace": True, "aspect": 4/3}}   # analog camera via CVBS encoder
{"kind": "gst",     "value": "<pipeline>",      "label": "...", "width": 1280, "height": 720}
```

Auto-detect order (`camera_candidates()`): configured GStreamer pipeline → default
H.264 then H.265 UDP pipelines on the configured port → configured network URL → CVBS
encoder (once its IP is set) → USB
indices 0,1,2. Auto-detect starts 1200 ms after the window appears; the operator is never
asked first.

Captures are written to `camera_captures/photos/` and `camera_captures/videos/`.

### 6.5 Floating panel system

`FloatingPanel` is a draggable, mouse-resizable container; `FloatGlass` is a transparent
overlay that sits on top of it and catches mouse events **because a `QWebEngineView`
swallows them**. The glass also paints the chrome: gold border, corner tag chip, resize
handles.

| Constant | Value | Meaning |
| --- | --- | --- |
| `EDGE` | 10 px | grab band along each edge |
| `CORNER` | 26 px | corner squares — the easiest resize target |
| `CLICK_SLOP` | 5 px | movement still counting as a click, not a drag |
| `WHEEL_STEP` | 1.12 | scale factor per mouse-wheel notch |

`MapOverlayContainer` composes the Data screen: a full-size main view, a clickable
picture-in-picture panel, the HUD panel, and two telemetry overlay boxes. Clicking the
PiP calls `swap_views()` — map and camera trade places. `set_content(widget,
reserve_bottom=N)` keeps the bottom N px (the camera's control strip) clickable.

Corner tags: the PiP shows **"MAP"** when the camera is fullscreen; it shows **no tag**
when it holds the camera, and the HUD panel has **no tag** — a video feed and an
artificial horizon are self-evident and the chip only ate into the instrument.

### 6.6 Windows

All three sub-windows are **independent native top-level windows** — no Qt parent, so
each gets its own Windows taskbar button, preview thumbnail and Alt-Tab entry.

```python
SUBWINDOW_FLAGS = (Qt.WindowType.Window
                   | Qt.WindowType.WindowMinimizeButtonHint
                   | Qt.WindowType.WindowMaximizeButtonHint
                   | Qt.WindowType.WindowCloseButtonHint)
```

**Do not add `Qt.WindowType.Tool` and do not give them a Qt parent.** A tool-styled or
owned window is skipped by the Windows taskbar (no button, no thumbnail) and Windows
refuses to draw a minimize box on a tool frame. Because they are unparented, Python must
hold the reference (`_tool_windows`, `mission_planner_window`), and each sets
`WA_QuitOnClose = False` so closing one can never quit the GCS.

| Window | Class | Opened by |
| --- | --- | --- |
| Parameters | `ToolWindow` (index 2) | Parameter tab button |
| Event Log | `ToolWindow` (index 3) | Log tab button |
| Mission Planning | `MissionPlannerWindow` | Plan tab button |
| Swarm | `SwarmWindow` (`swarm_window.py`, index 4) | Swarm tab button |

`ToolWindow.closeEvent` **hides** rather than destroys, so the built content and its live
signal wiring are reused on reopen; `_force_close = True` is set by the main window's
`closeEvent` to let a real shutdown through. `present_window(win)` reopens a window from
any state — it clears only the minimised bit, so a maximised window is not shrunk.

### 6.7 `GroundControlStation` — the main window

Title `HIT - Ground Control Station`, 1300×820. Structure:

```
┌ header (76 px) ─────────────────────────────────────────────────────────┐
│ logo | HEAVY INDUSTRIES TAXILA / red rule / "Ground Control Station"     │
│                          Type ▾ | [COM+Baud | IP+Port] | Day/Night       │
├ tab bar (44 px) ────────────────────────────────────────────────────────┤
│ Data  Plan  Parameter  Log  ⌖ ⚙        ● status | Connect | Arm         │
├ main stack ─────────────────────────────────────────────────────────────┤
│ ┌ Actions (150) ┐  ┌ MapOverlayContainer ────────────────────────────┐   │
│ │ Takeoff [alt] │  │  map (full width)                               │   │
│ │ QLand         │  │    ┌ camera PiP ┐   ┌ HUD ┐                     │   │
│ │ QRTL          │  │    └────────────┘   └─────┘                     │   │
│ ├ Flight Modes ─┤  │  [HDOP|Sat]            [Lat|Lon|Alt|Battery]    │   │
│ │ QStabilize    │  └─────────────────────────────────────────────────┘   │
│ │ Manual/Guided │                                                        │
│ │ Cruise/Auto   │                                                        │
├ status bar ─────────────────────────────────────────────────────────────┤
```

**The main area only ever shows the Data view.** Tab indices 1/2/3 are *actions* that
open their own windows; `_switch_tab` calls `_open_tool_window(index)` and the main stack
stays on index 0. `_refresh_tab_highlights()` styles Data as filled (it is what the main
area shows) and outlines Plan/Parameter/Log while their window is open — a minimised
window still counts as open, and clicking its tab is how it comes back.

Connection cluster: `Type` selects Serial / TCP / UDP and a `QStackedWidget` swaps
COM+Baud (page 0) for IP+Port (page 1), so only relevant fields are ever visible.
Defaults: TCP `127.0.0.1:5762` (Mission Planner SITL), serial `COM3` @ 57600.
`_build_connection_string()` returns `(port, baud)` for serial or `("tcp:ip:port", None)`
for network.

**Settings** (`settings_btn`) is an icon-only gear (`settings_icon()`, painted, not the
U+2699 glyph) straight after the Aerial Survey button, which follows the Log tab, sized
and styled like that button; `_style_settings_button()` turns it gold while the popup is
open. `open_settings()` builds a fresh `SettingsOverlay` each time: a child
widget covering the whole main window (dimmed backdrop, painted in `paintEvent`) with a
centred panel at `FRACTION = 0.70` of the window, minimum `MIN_W x MIN_H` (620 x 480),
clamped to the window less a `GUTTER`. An event filter on the main window refits it on
every resize and maximize. It closes on the ✕ button, Esc (a `QShortcut` with
`WidgetWithChildrenShortcut` context) or a press on the backdrop. The overlay does not
set `WA_StyledBackground`, because the main window's bare `background-color` rule would
then paint it opaque. `add_page(name, widget)` adds a side-panel tab.

`FailSafePage` is the only page: Mission Planner's Plane fail-safe controls bound to
`BATT_LOW_VOLT`, `BATT_LOW_MAH`, `BATT_LOW_TIMER`, `BATT_FS_LOW_ACT`, `THR_FS_VALUE`,
`THR_FAILSAFE`, `FS_GCS_ENABL`, `FS_SHORT_ACTN` and `FS_LONG_ACTN`. On open it
shows `last_known_params` and then calls `MavlinkThread.queue_param_get_many()`. That
reads just these names and emits `param_received` per value and `param_get_done(missing)`
at the end. Edits are staged and written with `queue_param_set_many` after a confirm. The
page hears results through the main window's `on_param_received`, `on_param_get_done`
and `on_param_write_done`. With **GCS FailSafe** on, the page also reads
`MAV_GCS_SYSID`/`MAV_GCS_SYSID_HI` (or `SYSID_MYGCS` before 4.7) in a follow-up read. If
they leave out this GCS's ID (`mavlink_bridge.GCS_SOURCE_SYSTEM`), it stages the fix as
`id_staged` and writes it first. The rest is written `ID_SETTLE_MS` (2.5 s) later, so
heartbeats have arrived under the new ID before `FS_GCS_ENABL` goes on. The choices for `BATT_FS_LOW_ACT` and `THR_FAILSAFE` (the Radio dropdown) are
hard-coded ArduPlane lists, because `param_meta.json` carries the Sub list for those names.

Street/satellite switching lives **on the map** (a Leaflet control), not in the header,
so there is one control that can never disagree with the map.

**Vehicle interface selector** (`_build_vehicle_selector`, left of the connection
cluster): a segmented `VTOL | Copter / Drone` pair (`vehicle_buttons`), an `AUTO` button
(`vehicle_auto_btn`) and a detection line (`vehicle_status_label`). Three state fields:
`detected_vehicle_type` (`"vtol"|"copter"|"unsupported"|None`, from telemetry `vehicle`,
authoritative for commands), `selected_interface` (`"vtol"|"copter"`, what is displayed)
and `selection_mode` (`"auto"|"manual"`). `_on_vehicle_identity()` re-detects on every
identity change: auto → show the detected interface; manual → kept only while
`(sysid, mav_type)` equals `_manual_vehicle_id` (the vehicle the click was made on),
otherwise back to auto. `_reset_connection_ui()` → `_clear_vehicle_detection()` clears
detection on link loss but keeps the manual choice for a re-dial of the same aircraft.
`_set_interface()` → `_apply_interface_widgets()` swaps `actions_panels[p]` /
`modes_panels[p]` (the corner toggles are shared), `flight_boxes[p]`
(`MapOverlayContainer.set_flight_box`), `takeoff_alt_edit`, the horizon's `profile`, and
the map glyph (`map_glyph()`: the detected vehicle when known, else the interface).
`_refresh_vehicle_selector()` is the single place that styles the selector, shows the
amber `interface_banner` (`MapOverlayContainer.set_warning_banner`) and applies
`_apply_flight_control_lock()`. While `interface_mismatch()`, the displayed
interface's buttons and Arm are disabled (Disarm never is), and every sender
(`set_flight_mode`, `send_takeoff`, `_send_goto`, `send_arm`, `FailSafePage.write`) goes
through `flight_command_allowed()` first and passes `interface=` to the queue for the
send-time re-check. Acceptance test: `tools/vehicle_selector_check.py`.

### 6.8 Event log

`log_message(text, severity="info")` is the central sink. Records are buffered in
`_log_records` and replayed when the Log window is first opened, so nothing is lost
before the window exists.

| Severity | Colour | Rank |
| --- | --- | --- |
| `debug` | `#7A8290` | 0 |
| `info` | `#C7CDD6` | 0 |
| `notice` | `#4D9FDC` | 1 |
| `success` | `#37C871` | 1 |
| `warning` | `#F5A623` | 2 |
| `error` | `#E5484D` | 3 |

Timestamps render in `#6C7480`. Filter combo maps index → minimum rank via
`_LOG_FILTER_MIN = {0: -1, 1: 0, 2: 2, 3: 3}` (All / Info+ / Warnings+ / Errors only).
Log text is HTML-escaped before rendering. `_save_log()` writes a timestamped .txt.

### 6.9 Mission planning (`MissionPlannerWindow`)

Mission Planner's arrangement: the map fills the window (`map_view`, geometry-managed,
lowered), and two bars float **over** it. Nothing here is in a Qt layout — `_place_panel()`
sets all four geometries, so showing, hiding or resizing a bar never moves the map under it.

| Widget | Where | Holds |
| --- | --- | --- |
| `home_bar` (`#homeBar`) | one row across the top, `sizeHint().height()` | HOME + source label, Lat / Lon / **Alt AMSL**, **Pick** · **Drone Pos** · **Set on Vehicle**, and the **Mission x.xx km** total (`mission_len_label`) pushed to the far right of the bar - the top-right corner of the screen |
| `map_view` | the whole window, behind both bars | the Plan map |
| `panel_handle` (`PanelHandle`) | `PANEL_HANDLE_W = 20` strip above the list | click to collapse, drag to resize, unread dot |
| `wp_panel` (`#wpPanel`) | across the bottom, `panel_h` tall | one toolbar row, the waypoint grid, the status line |

The toolbar row inside `wp_panel`, left to right: **Clear All** (plan only) · **Clear on
Vehicle** (MISSION_CLEAR_ALL) · **Read** · **Write** · the mission file path · **...** ·
**Load Mission** · **Save Mission** (JSON `[{lat,lon,alt,command,frame,param1..4}, ...]`).
Every control on both bars is `BAR_H` tall and only as wide as its own label.

The grid is `WP_COLUMNS`: `#`, **Command**, **P1**–**P4**, Latitude, Longitude,
**Alt rel (m)**, **Del**. Command is fixed at the width of the longest name in its
dropdown (measured with `QFontMetrics` in `__init__`, plus `COMMAND_CHROME`); the value
columns share whatever is left. P1–P4 are renamed and enabled per the selected row's
command (`PLAN_PARAM_NAMES` / `plan_param_spec`, documented in
[the user guide](docs/user-guide/mission-planning.md#the-p1p4-columns)). A floating **+**
sits on the empty row under the last waypoint, in the Command column, and follows the
grid.

Mission length is module-level and GUI-free: `haversine_m()` → `mission_path_points()`
→ `mission_length_m(waypoints, home)`, returning `(metres, legs, started_from_home)`.
Only `waypoint_on_path()` items count, 0/0 is treated as "never placed", home leads the
list when known, and the return leg is excluded. `_update_mission_length()` renders it;
it is called from `_refresh_wp_table()` (every rebuild path) plus `show_home()` and
`_on_wp_command_changed()`, the two paths that deliberately do not rebuild the table.
Covered by [`tools/mission_length_check.py`](tools/mission_length_check.py).

Waypoint dict shape everywhere: `{"lat", "lon", "alt", "command", "frame", "param1".."param4"}`
(alt defaults to 20.0 m relative; a click on the map adds `command` = `MAV_CMD_NAV_WAYPOINT`,
`frame` = 3, params 0).

#### The Command column

The dropdown is built from `PLAN_COMMANDS`, an ordered `[(label, cmd_id)]` list assembled
at import by `_build_plan_commands()`. It is declared in `_PLAN_COMMAND_SPEC` **by MAV_CMD
constant name** and resolved through `getattr(mavutil.mavlink, ...)` — no MAV_CMD number is
written out in this file. A constant the installed pymavlink lacks is dropped from the list
rather than guessed at. Order matches Mission Planner's own Command list.

Two derived sets drive the rest of the behaviour:

| Set | Meaning | Used by |
| --- | --- | --- |
| `PLAN_POSITIONAL_CMDS` | the item carries a real lat/lon | `waypoint_has_position()` → the table's Lat/Lon columns, `_keep()` |
| `PLAN_PATH_CMDS` ⊂ positional | the aircraft **flies to** it | `waypoint_on_path()` → markers and the flight-path line, on both maps |
| `PLAN_DELAY_CMDS` | the item's **param1 is a time in seconds** | the Delay column |

The positional/path split is the difference between *has* a coordinate and *goes* there.
`DO_SET_ROI`, `DO_SET_ROI_LOCATION`, `DO_SET_HOME` and `DO_LAND_START` all carry a real
coordinate — shown in the table, where it is true — but the vehicle never flies to it, so
they get no marker and no leg: threading the path line through an ROI would draw a route
that is never flown. (Mission Planner does draw an ROI marker off the path; this build
shows the coordinate in the table only.)

`plan_command_label(cmd)` names a command, falling back to `CMD <n>` — never a silent
`WAYPOINT`. A command read off a vehicle that is not in the list is appended to that row's
dropdown by number so it stays visible and selectable.

**Delay = param1, and only where param1 really is a delay.** Verified against the dialect's
own parameter text: WAYPOINT / SPLINE_WAYPOINT ("Hold time"), LOITER_TIME ("Loiter time"),
DELAY and CONDITION_DELAY ("Delay"). For every other command the cell shows `-`, is not
editable, and the stored param1 is left untouched — param1 on a TAKEOFF is the pitch angle
and on a DO_JUMP the target sequence number, so a "delay" typed into either would fly a
mission nobody planned.

**Rows off the flight path draw nothing.** RTL and the `DO_*` / `CONDITION_*` families get
no marker and no leg, on *both* maps. Because rows are skipped, `addWaypointMarker(index, ...)` is passed the
**table row number**, and the marker records it as `m.wpIndex`; drag and right-click-delete
report that, not the marker's slot in the array, which stops matching at the first skipped
row.

**Editing re-entrancy.** `_refresh_wp_table()` rebuilds every row and recreates the combo
boxes, so `_on_wp_command_changed` must NOT call it — that would destroy the widget still
emitting the signal. It updates only its own row's cells (and the markers, if the row gained
or lost a position). `self._table_updating` guards `_on_wp_table_edited` against the writes
both paths make.

#### Adding and removing waypoints, and drag-to-reorder

| Control | Method | Behaviour |
| --- | --- | --- |
| **−** at the end of each row | `delete_waypoint(row)` | Removes that row. No confirm — the vehicle's mission is untouched until Write, same as the map's right-click delete. The status line **names the command removed**, so a mis-click on a long plan is visible rather than just a row count ticking down. |
| **+ Add Waypoint** under the table | `append_waypoint()` | Adds one waypoint to the **end** of the mission per click. |
| drag a row | `WaypointTable.rowMoved` → `_move_waypoint(src, dest)` | Reorders the mission. |

`insert_waypoint_below(row)` still exists and does the placement work: a plain `WAYPOINT`
at the **midpoint of the leg it splits** (altitude averaged) so it lands on the path rather
than somewhere to hunt for; with no following waypoint, ~55 m north of the nearest
positioned one. `append_waypoint()` delegates to it with the last row, which is why
repeated clicks walk outward instead of stacking every new point on one spot, then rewrites
the status line — from that button it is an append, not an insert.

**Nothing ever lands at 0,0.** Both paths fall back to home, then the drone's fix, and
failing both they **say so and add nothing**. 0,0 is a real place in the Gulf of Guinea and
exactly the waypoint that must never reach an aircraft.

The row button comes from `_row_button()`, which binds the row at build time — safe only
because every change rebuilds the whole table, so a button never outlives its index. Its
glyph is `U+2212 MINUS SIGN`, not a hyphen and not an emoji: every standard font draws it
full-width and centred, so the control looks the same on every machine.

**Why the drag is intercepted.** `WaypointTable.dropEvent` does **not** let Qt perform the
move. `InternalMove` copies item *data* between rows, and every row owns a `QComboBox` in
its Command column — a widget, which would be left behind on the row it started on. Instead
`drop_row(pos)` resolves the drop point (lower half of a row = after it, past the last row =
the end) and `rowMoved` is emitted; the window reorders `self.waypoints` and rebuilds, which
is also what keeps markers and row numbers in step. `dest` is measured against the list
*before* the dragged row is removed, so `_move_waypoint` decrements it when moving downward,
and treats `dest in (src, src+1)` as "dropped back where it started".

Because a row is now the drag unit, **read-only cells still carry `ItemIsSelectable` and
`ItemIsDragEnabled`** (`CELL_FLAGS`) — a row that cannot be selected cannot be picked up, and
the coordinate columns are the easiest place to grab one. `ItemIsDropEnabled` is left off
throughout so the indicator lands between rows. Selection fills the whole row, so
`_table_style()` washes it in a dark `#4A1C1A` instead of full-strength `HIT_RED`, which
drowned the muted cells and the drawn icon.

**Key invariant — what the Data map shows.** The Data map mirrors the mission the
*vehicle* holds, never the plan being edited. It is updated only by `_sync_to_data_map()`,
which is called after **Write** (commit), after **Read** (download), and after an
**accepted** Clear-on-Vehicle. `Clear All` deliberately leaves the Data map alone and
says so in the status label.

The window polls the map at 400 ms only while visible (`showEvent` starts the timer,
`hideEvent` stops it) so a hidden planner does not query a web view 2.5×/s for clicks
that cannot happen.

### 6.10 Parameters

**Table columns:** `Parameter` · `Value` (editable) · `On Vehicle` (never editable) ·
`Options`. Indices are `PCOL_NAME/VALUE/ONVEH/OPTIONS` on `GroundControlStation`.

#### The Options column

Shows what each parameter accepts, the way Mission Planner does:

| Metadata | Cell |
| --- | --- |
| `Values` (named settings) | a **QComboBox** of `0: Disabled`, `1: Enabled`, … |
| `Range` | read-only text `low  high  units` |
| `Bitmask` | read-only text of the bit labels, full list in the tooltip |
| nothing | empty |

A dropdown appears **only where there is something to choose** — an empty combo box would
be furniture, not a control.

**Where the data comes from.** ArduPilot publishes `apm.pdef.json` (~2 MB per vehicle).
`tools/build_param_meta.py` fetches Copter/Plane/Rover/Sub, keeps only values, range,
bitmask and units, and writes `GCS_Project/param_meta.json` (~700 KB, 5 788 parameters).
It is read **from disk**: an operator on a runway has no internet, and a parameter screen
that only explains itself when online is no use where it is needed. Re-run the tool to
refresh it against a newer firmware release.

`param_metadata()` loads it **lazily and never fatally** — a missing or damaged file costs
the Options column and nothing else; the GCS still connects, reads, writes and flies.
`param_options(name)` returns `{}` for anything the table has never heard of.

**One route to the vehicle.** `_on_param_option_picked` does not write anything itself: it
puts the chosen number into the Value cell and lets `itemChanged` → `_on_param_table_edited`
stage it. So a dropdown pick and a typed number reach the aircraft by exactly one path, with
one set of rules — staged, painted gold, and sent only on **Write Changes to Vehicle**.

`_build_options_cell` runs **once, when the row is created** (a parameter's options never
change, and rebuilding the widget for each of 800 arriving values would throw it away 800
times). `_sync_options_cell` then points the dropdown at the current value on every update,
guarded by `self._param_options_updating` so that programmatic selection never looks like an
operator edit. A value the metadata does not list gets its **own entry** rather than snapping
to a neighbour — showing `Enabled` for a parameter the aircraft reports as 7 would be a lie
about the vehicle.

`Refresh Parameters` → `queue_param_refresh()`. Values stream in via `param_received` and
land in `last_known_params` **even when the Parameter window has never been opened**;
opening it replays the cache. A vehicle reports 800+ parameters, so a name filter is
mandatory (`_apply_param_filter`, case-insensitive substring, re-applied per arriving
row). Editing the Value column and pressing Enter sends `queue_param_set`, which the
Bridge verifies by read-back.

### 6.11 Offline maps

`LocalTileServer` serves the whole `GCS_Project/` folder over `127.0.0.1:8765`.
On startup, if `map_tiles/` is empty, `start_auto_tile_download()` fires 1200 ms later
with **no prompt** — an operator in the field with a blank map wants tiles, not a dialog.
`TileDownloadThread` walks `TILE_MIN_ZOOM..TILE_MAX_ZOOM` over the coverage box for both
street and satellite. The coarse zooms finish first, so the maps reload early
(`refresh_offline_maps()`) instead of waiting for the whole run. Failure retries up to
`AUTO_TILE_RETRIES` times, `AUTO_TILE_RETRY_SECONDS` apart.

`TILE_SOURCES` holds the provider URL templates and a `needs_key` flag.
`terrain_elevation(lat, lon)` reads SRTM `.hgt` files from `terrain/` if present.

### 6.12 Swarm (several drones at once)

Added on branch `dev+copter`. **Copters only:** `INTERFACE_FOR_FAMILY` in `swarm_engine.py`
maps only `copter`; any other airframe gets `interface = None`, so `_target()` refuses every
command, parameter and mission job to it (`not_in_swarm()` gives the reason). It is still
shown and still counted by `fleet_alarms`. User guide: `docs/user-guide/swarm.md`; design:
`docs/design/swarm-flow.md`, `docs/design/mesh-link.md`; history and pitfalls:
`docs/memory.md`.

**It is a separate top-level window, not part of the main screen.** The header's
fifth tab (`["Data","Plan","Parameter","Log","Swarm"]`) calls `open_swarm()`, which
imports `swarm_window.SwarmWindow` on demand and shows it with `present_window()`,
like Plan / Parameter / Log (`SUBWINDOW_FLAGS`, `dark_window_css()`). Closing it
**hides** it: links, heartbeats and alarms keep running. The main window's
`closeEvent` calls `_swarm_window.shutdown()`. **The Swarm window has its own links;**
the header connection (one drone, `MavlinkThread` + `Bridge`) is untouched. Never open
the same UDP port in both.

Two layers:

- **`GCS/swarm_engine.py` — `SwarmEngine`, no Qt.** Several `SwarmLink`s (UDP listen,
  TCP, serial, multicast radios via `GCS/mcast_link.py`), each with a receive thread and a
  1 Hz GCS heartbeat (sysid 254).
  Messages are sorted into one vehicle record per **SYSID**, autopilot heartbeats only;
  the same SYSID seen on two links/types sets `conflict` and blocks commands. Two FCs on
  the same SYSID on ONE link are caught by `_check_seq` (heartbeat rate, same packet number
  with different contents, backward counter jumps - both only between packets the drone's
  own `time_boot_ms` puts < 0.5 s apart, so a lossy LoRa link is not flagged - and two
  uptime clocks under one ID). Heartbeats with an undefined MAV_TYPE are ignored.
  `_check_uptime` watches each drone's `time_boot_ms`: a restart is logged (RESTARTED),
  two in 5 min or one while armed is an alarm, and telemetry rates are asked for again
  (also whenever heartbeats arrive with no time-stamped telemetry for 4 s). WDG /
  Internal-errors texts are flagged. `set_system_id` (Set ID button) renumbers one FC,
  refused on conflict / armed / ID in use; `_forget` drops the old ID. Link IDs
  are taken under `_llock` and a link is registered before `open()`.
  Commands: `command_long` (waits for the COMMAND_ACK from that SYSID; `resends=1`
  sends it again with the confirmation field counting up), `set_mode`,
  `action(kind)` (`ACTIONS`: hold/rtl/land = BRAKE/RTL/LAND; `auto` on a drone armed on
  the ground = `mission_start`), `arm`, `takeoff`. Mode changes, arm and disarm are resent once;
  with still no reply, the drone's reported state decides (`_confirm`, result
  `CONFIRMED`). Takeoff is never resent, only confirmed by a climb. A refusal
  carries the drone's latest STATUSTEXT as `reason`. Parameters: `param_get` (3 tries), `param_set`
  (up to 3 tries, verified by the echoed value), `readiness`, `rtl_alt_param`, `fs_gcs_param`.
  `READINESS_PARAMS` tries the ArduPilot 4.7 names first (`MAV_SYSID`, `RTL_ALT_M`,
  `FS_GCS_ENABLE`, `MAV_GCS_SYSID`). Reply waiters are **lists per key**
  so two concurrent waits for the same reply both get it. Pure helpers, unit-testable:
  `stagger()`, `link_state()`, `prearm_warnings()`, `fleet_alarms()`, `height_gap()` (height above
  take-off for drones launched within `SAME_FIELD_M` = 50 m, else GPS sea level, which is 5-10 m off
  per drone), `cell_count()` / `cell_volts()` (cells from the highest voltage seen, or the operator's
  setting; the voltage is averaged over a few seconds for the per-cell alarm).
- **`GCS_Project/swarm_window.py` — Qt.** `SwarmThread` polls `snapshot()` every 200 ms
  and runs commands on an 8-worker pool. Layout: links bar (chips) on top; **fleet panel
  on the left** with one `DroneCard` per drone in SYSID order (tick box, colour, LIVE /
  STALE / LOST / ID CONFLICT, a heart that flashes on each heartbeat, mode, armed, Alt,
  VS, GS, Home, Batt, Volts, GPS, HDOP, EKF, Thr); map in the centre (`SWARM_JS`, one
  marker per drone, alarm banner, a Fit-all button on the map); control panel on the right (selected-drone
  commands, RTL/LAND ALL, safety limits, return altitudes, readiness table, alarms);
  event log under the map only (side panels run full height). The three columns sit in
  `hsplit`; the middle one is `vsplit` (map over log) (QSplitters): the map has the only stretch, side panels start at `SIDE_SHARE` of the
  width within `SIDE_MIN`..`SIDE_MAX` (`_fit_panels()`, once at first show), and the
  operator can drag or collapse them. Keep fixed widths out of the panels: with
  `QT_SCALE_FACTOR` 1.2 on top of Windows display scaling, a 1920 px screen is only
  about 1280 logical px wide. `group(kind, everyone)` checks every drone first, asks one
  confirmation, never disarms an airborne drone, and staggers altitudes over the whole
  selection. Alarms clear only after `ALARM_HOLD_S` (3 s) clear.

**Keeping the drones apart** (2026-12-11): rules in `GCS/swarm_spacing.py` (no Qt), engine
`takeoff_staged` (automatic from `group("takeoff")` when two drones stand < 8 m apart: highest
first), `spread_out` (line / grid), `spacing_tick` and `traffic_tick` (called by `SwarmThread`
each loop with `spacing_cfg` set by the window), `apply_avoidance` (ArduPilot AVD_* / ADSB_TYPE).
Keep distance makes ONE drone of a too-close pair give way: never RTL / LAND / AVOID_ADSB /
pilot-flown / formation drones; a mission drone waits (BRAKE) and resumes, or moves aside when
the other is flying at it; a Guided / Brake drone moves; tie -> higher ID. ADS-B traffic to the
drones never reaches the drone it describes (`SwarmLink.heard`, `MulticastLink.radio_sids`).
Window: SPACING section. Tests: `tools/swarm_spacing_check.py`, `tools/swarm_spacing_flight.py`.

**Swarm missions on the Plan screen** (`GCS_Project/swarm_plan.py`): `SwarmPlanBar` sits in the
Plan screen's mission list when the Swarm window has drones. One mission per drone
(`missions[sysid]`; the drone being edited lives in the Plan screen's own `waypoints`);
`MissionPlannerWindow._swarm_drone()` routes Write / Read / Clear on Vehicle / map clicks to
the bar, which uses `SwarmEngine.mission_upload / mission_download / mission_clear` on a
`MissionJob` thread (one drone after another). Pure helpers (no Qt): `layer_alts`,
`shift_to_layer`, `copy_route`, `ensure_takeoff`, `route_3d`, `check_spacing`. Overlay JS
(`OVERLAY_JS`) draws the other drones' routes and live positions and recolours the active
markers. Test: `tools/swarm_plan_check.py`.

Acceptance test: `tools/swarm_check.py` (three ArduCopter SITL drones, 27 checks).

---

## 7. Colour theme and visual design system

### 7.1 The palette

Module-level globals, reassigned by `apply_theme_palette(palette)`. **Widgets read them
at construction time inside f-string stylesheets**, so a theme change requires a UI
rebuild (`_rebuild_ui()`), not a repaint.

| Global | Night (default) | Day | Role |
| --- | --- | --- | --- |
| `HIT_RED` | `#A81818` | `#A81818` | primary brand accent: active tab, panel headings, buttons, mission line |
| `HIT_RED_HOVER` | `#C41E1E` | `#C41E1E` | hover state |
| `HIT_GOLD` | `#D4B02E` | `#9C7A1E` | secondary accent: subtitle, armed state, flight trail, panel borders |
| `BG` | `#12100F` | `#F5F2EC` | window background |
| `PANEL` | `#1E1B1A` | `#FFFFFF` | panel / header / table background |
| `PANEL_EDGE` | `#3A302E` | `#D8D2C8` | 1 px borders and gridlines |
| `TEXT` | `#F0EDE8` | `#1A1815` | primary text |
| `TEXT_MUTED` | `#9A938C` | `#6B655F` | labels, hints, placeholder values |

The brand red is identical in both themes — it is the HIT identity colour, not a
theme colour. Gold darkens in Day mode for contrast on white.

### 7.2 Colours defined outside the palette

| Where | Value | What |
| --- | --- | --- |
| tab bar background | `#17140F` | darker than `PANEL`, both themes |
| table header background | `#17140F` | `QHeaderView::section` |
| inactive mode button | `#2A2624` | `_mode_button_style(active=False)` |
| flight trail polyline | `#D4B02E` | gold, weight 3 |
| mission line (Data map) | `#A81818` | red, weight 2, dashed `5,5` |
| waypoint line (Plan map) | `#D4B02E` | gold, weight 2, dashed `5,5` |
| HOME heading label | `#37C871` | green |
| log severities | see §6.8 | six fixed colours, not themed |
| HUD sky / ground / marker | see §6.3 | fixed instrument colours, not themed |
| panel chrome (FloatGlass) | `HIT_GOLD` | 2 px border, 3 px while resizing |
| tag chip background | `rgba(0,0,0,170)` | corner label |

### 7.3 Styling conventions

- **All styling is inline Qt stylesheets built with f-strings**, e.g.
  `f"color: {TEXT}; font-size: 11px;"`. There is no .qss file and no central stylesheet.
- Reusable style helpers on the main window: `_combo_style()`, `_edit_style()`,
  `_table_style()`, `_tab_button_style(active, open_window=False)`,
  `_mode_button_style(active)`, `_panel_frame(title)`, `_make_button(text, handler)`.
  `MissionPlannerWindow` carries its own smaller copies that mirror the same look.
- Typography: 17 px bold title, 12 px tab labels, 11 px body/labels, 10 px panel headings
  and mode buttons, 9 px status pills. Panel headings are `HIT_RED`, bold, uppercase,
  `letter-spacing: 1px`.
- Geometry: 8 px panel radius, 4–6 px control radius, 8 px layout spacing, 10 px content
  margins, 32 px control height in the header, 150 px fixed side panels. The Plan screen
  is laid out in rows over the map instead: `BAR_H = 24` for every control on its two
  toolbars, `PANEL_HANDLE_W = 20` for the strip, and the mission list opens
  `MissionPlannerWindow.PANEL_H = 250` tall (draggable, never closer than
  `MAP_KEEP_H = 160` to the home row).
- `UI_SCALE = 1.2` exists as a global scale hint.

### 7.4 Adding or changing a colour

1. If it is a brand/surface colour, add it to **both** `NIGHT_THEME` and `DAY_THEME`,
   declare the global, and assign it in `apply_theme_palette()`.
2. If it is a semantic colour that must not flip with the theme (an instrument, a
   severity), define it as a class constant next to its peers instead.
3. Anything read into an f-string stylesheet only takes effect on the next
   `_rebuild_ui()` — verify by toggling Day/Night.

---

## 8. Cross-cutting data contracts (quick reference)

```
Bridge.snapshot()            → flat state dict          §4
MavlinkThread.telemetry      → changed-keys-only dict   §5
waypoint                     → {"lat","lon","alt","command","frame","param1".."param4"}  §6.9
camera source spec           → {"kind","value","label"[,"width","height"][,"analog"]}  §6.4
map events (JS→Py)           → JSON with monotonic seq  §6.2
command results (Bridge)     → {"accepted": bool, "result": str}
```

### Threads and timers

| Worker | Type | Rate |
| --- | --- | --- |
| `Bridge._rx_loop` | daemon thread | message-driven |
| `MavlinkThread` | QThread | 10 Hz snapshot poll |
| `CameraThread` | QThread | frame-driven |
| `CameraProbeThread` | QThread | 2.5 s per candidate |
| `TileDownloadThread` | QThread | 0.12 s between tiles |
| `LocalTileServer` | ThreadingHTTPServer | on demand |
| map layer poll | QTimer | 1000 ms |
| go-to poll | QTimer | 300 ms |
| plan events poll | QTimer | 400 ms (visible only) |
| heading push | rate-limited | ≥2° change, ≤10 Hz |

---

## 9. Safety rules and invariants (do not break)

1. **Never fake telemetry.** Unknown values display `--`. No placeholder numbers, no
   interpolation, no simulated attitude.
2. **Commands are ack-verified.** The Bridge blocks for the FC's real
   COMMAND_ACK / MISSION_ACK / PARAM_VALUE read-back and returns the actual result.
   Do not add fire-and-forget paths.
3. **Destructive or safety-relevant actions confirm first**, with the real consequence
   spelled out: Arm, Disarm, Takeoff, Go-to, Write mission, Clear on Vehicle, Set Home.
4. **Pre-arm checks** (`_get_arm_safety_warnings`) compare only real numbers — telemetry
   can legitimately be the string `"--"`, and a `str < int` comparison would crash the
   app mid-flight.
5. **The crash guard stays.** `_install_crash_guard()` keeps an unhandled exception in a
   Qt slot from tearing down the GCS; the window stays up so the operator can hit RTL.
6. **The map must not lie.** Only draw mission waypoints the vehicle actually holds; only
   clear them on an accepted ack (`mission_cleared(True)`).
7. **Home altitude is AMSL**, because it is round-tripped into DO_SET_HOME param7.
   Emitting 0.0 would set home to sea level.
8. **`source_system` is 254**, never 255.
9. **Clean shutdown**: `closeEvent` force-closes tool windows, cancels a running tile
   download, stops the MAVLink thread, the camera probe, the camera thread, and the tile
   server — in that order.
10. **Optional backend capabilities are `hasattr`-guarded** (`mission_cleared`,
    `home_position`), so an older `mavlink_thread.py` still runs.
11. **The detected vehicle is authoritative for flight commands.** The VTOL / Copter
    selector changes the display only; it never writes to the flight controller. A
    command from an interface that does not match the connected vehicle is refused in
    the GUI (`flight_command_allowed`) and again at send time in `mavlink_thread`.
    Disarm is never blocked.

---

## 10. Code conventions

- **Comments explain *why*, never *what*.** Nearly every non-obvious block carries a
  short rationale, often naming the failure it prevents ("without this the planner would
  keep querying the web view 2.5 times a second forever"). Match this density and tone;
  do not add restating comments.
- Hyphens, not em-dashes, in comments and UI strings. Plain ASCII except deliberate
  Unicode glyphs (`●`, `⚙`, `📷`, `≥`).
- Private helpers are `_prefixed`; Qt slots are named `on_*` or `_on_*`.
- Builders are `_build_*` and return the widget; they are re-callable, because a theme
  change rebuilds the whole UI.
- Theme rebuild pattern (`_rebuild_ui`): snapshot widget values → close and drop the tool
  windows → **`delattr` the widget attributes** (deleteLater is deferred, so `hasattr`
  would keep returning True and a MAVLink callback would hit a destroyed C++ object) →
  rebuild → restore values. Data (`last_known_params`, `_log_records`) is deliberately
  kept so both windows repopulate.
- No test framework. `test_connection.py` and `GCS/test_flight.py` are manual scripts.

---

## 11. Running, building, testing

```bash
python -m pip install PyQt6 PyQt6-WebEngine pymavlink pyserial
python run.py                      # from the repo root — the normal way
# or double-click HIT_GCS.bat on Windows
```

Connection presets:

| Setup | Type | Address |
| --- | --- | --- |
| Mission Planner SITL, same PC | Network (TCP) | `127.0.0.1` : `5762` |
| Mission Planner UDP forward | Network (UDP) | `0.0.0.0` : `14550` |
| Real radio / autopilot | Serial | e.g. `COM7` @ `57600` |

Optional REST service:

```bash
pip install fastapi uvicorn requests websockets
GCS_CONNECTION="tcp:127.0.0.1:5760" python -m uvicorn GCS_backend_service:app --host 0.0.0.0 --port 8000
# interactive docs at http://localhost:8000/docs
```

Packaging: `pyinstaller gcs.spec --noconfirm` (one-folder bundle, entry point
`GCS/main.py`).

---

## 12. REST API surface (optional service)

`GET /status` · `POST /connect` · `POST /disconnect` · `GET /ports` · `GET /modes` ·
`GET /events?since=` · `GET /logs` · `GET /logs/{name}`

`POST /command/`: `arm` · `mode` · `takeoff` · `goto` · `rtl` · `land` · `pause` ·
`resume` · `speed` · `altitude` · `set_wp` · `set_home` · `transition` · `mission_start`

`GET|POST|DELETE /mission` (and the same trio for other mission kinds, e.g. fence and
rally, registered in a loop) · `GET /parameters` · `GET|PUT /parameters/{name}` ·
`WS /ws/telemetry` (10 Hz JSON state stream).

Every command endpoint blocks until the FC acknowledges and returns the real result.

---

## 13. Known gaps, stale references, and traps

- **`GCS/main.py` is not the real UI.** It is a small demo window for the REST-variant
  packaging pattern. The real application is `GCS_Project/gcs_frontend_pyqt6.py`.
- **`gcs.spec` lists `frontend/` and `gcs_panel.html`, which do not exist** in this
  repository. A PyInstaller build using it will fail on those data entries until they are
  removed or supplied.
- `GroundControlStation.send_command(name)` is a **stub** — it only prints "real command
  sending comes in a later phase". Live commands go through the `queue_*` methods.
- `COVERAGE_*` in the frontend must stay in sync with `download_tiles.py`'s
  `MIN_LAT/MAX_LAT/MIN_LON/MAX_LON` by hand; nothing enforces it.
- `map_tiles/` is ~399 MB of binary data — never rewrite or bulk-read it.
- `GCS_Project/Mission Planner/` contains third-party Mission Planner config and SITL
  binaries. It is not this project's code.
- `awais.md`, `saad.md`, `aaaamd`, `read.md` are scratch files with no content of value.
- There is no unit-test framework; changes are verified by running the app or by the
  stand-alone check scripts in `tools/` (offscreen Qt, some driving ArduPilot SITL).
  The list and last results are in `docs/memory.md` §4.

---

## 14. Porting note (asked frequently)

An Android port is a **UI rewrite, not a port**. `mavlink_bridge.py` (pure pymavlink) and
`GCS_backend_service.py` (REST/WS) run on Android unchanged, and the Leaflet map JS is
reusable in a WebView. But PyQt6 has no Android wheels, **Qt WebEngine does not exist on
Android at all** (both maps die with it), `cv2.VideoCapture` with DSHOW/GStreamer and the
`gst-launch-1.0` subprocess reader have no Android equivalent, and `pyserial` cannot open
a USB-OTG telemetry radio (that needs the Android USB Host API). The viable route is a
mobile web UI on the existing FastAPI service, with the transport swapped under
`mavutil.mavlink_connection`.

---

## 15. Glossary

| Term | Meaning |
| --- | --- |
| **GCS** | Ground Control Station — this application |
| **FC** | Flight controller — the autopilot on the aircraft |
| **HIT** | Heavy Industries Taxila, the organisation this is built for |
| **VTOL / QuadPlane** | Fixed-wing aircraft with vertical-lift rotors; ArduPilot Plane firmware with VTOL support |
| **SITL** | Software In The Loop — a simulated vehicle (via Mission Planner) |
| **AMSL / relative alt** | Above Mean Sea Level vs. above the home point |
| **HDOP** | Horizontal Dilution Of Precision — GPS accuracy; lower is better |
| **EKF** | Extended Kalman Filter — the FC's state estimator; `ekf_ok` gates safe flight |
| **AUTO / GUIDED / RTL / QRTL / QLAND** | ArduPilot flight modes: fly the stored mission / accept position commands / return to launch / VTOL return / VTOL land |
| **ACK** | The FC's acknowledgment of a command; every command here waits for one |
