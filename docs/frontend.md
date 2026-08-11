# Frontend guide

[← Documentation home](Home.md)

The frontend is the PyQt6 desktop application in
[`GCS_Project/`](../GCS_Project/). Almost everything lives in one large module,
[`gcs_frontend_pyqt6.py`](../GCS_Project/gcs_frontend_pyqt6.py), with the MAVLink
worker in [`mavlink_thread.py`](../GCS_Project/mavlink_thread.py).

This page maps the UI you see to the code behind it.

---

## Entry points

| Launcher | File | Notes |
| --- | --- | --- |
| `python run.py` | [`run.py`](../run.py) | Repo-root single-file launcher. |
| `HIT_GCS.bat` | [`HIT_GCS.bat`](../HIT_GCS.bat) | Windows double-click. |
| `python gcs_frontend_pyqt6.py` | inside `GCS_Project/` | Runs the GUI directly. |

All three end at `gcs_frontend_pyqt6.main()`.

---

## Main window

The application window is the `GroundControlStation` class (a `QMainWindow`). It builds:

- a **header** — HIT logo / title, connection fields, and the **Connect** / **Arm**
  actions;
- a **tab bar** (`_build_tab_bar`) — **Data · Plan · Parameter · Log** on the left,
  flight actions on the right (deliberately separated so a tab change is never
  mistaken for an arm command);
- a stacked content area whose main view is the **Data tab**.

Tab behaviour is a little unusual: the **Data** tab is the only in-place view. **Plan**,
**Parameter**, and **Log** open as their own **tool windows** (`ToolWindow`) over the
Data view (`_switch_tab` / `_open_tool_window`), so you can watch live telemetry while
planning or tuning.

### Theming

Two palettes — **Night** (default) and **Day** — are defined near the top of the module
(`NIGHT_THEME` / `DAY_THEME`) and applied by `apply_theme_palette`. `toggle_theme`
switches between them and `_rebuild_ui` re-applies the look.

---

## The Data tab (`_build_data_tab`)

The operator's primary screen. It combines:

- **Flight Modes panel** (`_build_flight_modes_panel`) — quick-select buttons for the
  VTOL-focused mode list (`MODE_LIST`: QStabilize, Manual, Guided, Cruise, Auto). The
  active mode is highlighted from live telemetry.
- **Actions panel** (`_build_actions_panel`) — takeoff, RTL, land, and related commands.
- **Map** — a Leaflet map in a `QWebEngineView` with HDOP / satellite and
  Lat / Lon / Alt / Battery overlays. See [Maps & offline tiles](user-guide/maps-and-offline-tiles.md).
- **Camera / Horizon** — the video feed and the synthetic attitude indicator, swappable
  in the same panel.

### Floating panels

The map, camera, and horizon live inside a `MapOverlayContainer` that hosts
**`FloatingPanel`** widgets. These are draggable, resizable, glass-styled panels
(`FloatGlass` handles the drag / resize / wheel-zoom interaction). `swap_views` swaps
the camera and horizon in and out of a panel.

### Synthetic attitude indicator

`AttitudeIndicator` is a custom-painted widget (an artificial horizon) that draws:

- a roll/pitch horizon with a sky/ground gradient (optionally over a background image);
- a **compass strip** with the live heading and a **wind arrow**;
- **speed** and **altitude** tapes (ground speed, airspeed, relative altitude);
- an **armed / disarmed** overlay and a bottom strip with flight mode, battery, and GPS
  fix.

All fields are fed from telemetry via `update_field`. See
[Telemetry & HUD](user-guide/telemetry-and-hud.md).

---

## The Plan tab & Mission Planning window

The **Plan** tab (`_build_plan_tab`) opens the **`MissionPlannerWindow`**
(`open_mission_planner`) — a full mission editor with its own map, home-position
controls, an editable waypoint table, and read / write / load / save actions. See
[Mission planning](user-guide/mission-planning.md).

Right-clicking the Data-tab map offers **"Go to this position"**, handled by
`_poll_goto_request` → `_handle_goto_request` → `_send_goto`. See
[Flight control](user-guide/flight-control.md).

---

## The Parameter tab (`_build_parameter_tab`)

A live table of vehicle parameters with a filter box. `refresh_parameters` requests a
full parameter fetch; `on_param_received` fills the table; `_on_param_table_edited`
writes a changed value back and shows the confirmed read-back. See
[Parameters](user-guide/parameters.md).

---

## The Log tab (`_build_log_tab`)

A scrolling, colour-coded message log. `log_message(text, severity)` appends lines;
a severity filter (`All / Info+ / Warnings+ / Errors only`) and **Clear** / **Save**
controls are provided. See [Logging](user-guide/logging.md).

---

## Camera subsystem

- `CameraView` — the video widget with capture / record controls.
- `HorizonView` — the artificial horizon plus a strip for its background camera.
- `CameraThread` — captures frames from the selected source and emits `QImage`s.
- `CameraProbeThread` — auto-detects a working source among USB / network / GStreamer
  candidates.
- `CameraSourceForm` — the source picker (type + fields, `spec()` / `candidates()`)
  shared by both cameras.
- `GstProcessReader` — reads frames from a GStreamer pipeline when OpenCV lacks
  GStreamer support.
- The **Camera Source** dialog (`_build_camera_settings_dialog`) selects Auto-detect,
  USB, Network (RTSP/HTTP), or GStreamer UDP for the main video panel; the **Horizon
  Background Camera** dialog (`_build_hud_camera_settings_dialog`) does the same for the
  second feed drawn behind the horizon (`toggle_hud_camera`,
  `AttitudeIndicator.set_live_background`).

Full details in [Camera & video](user-guide/camera-and-video.md).

---

## Map & tile subsystem

- `LocalTileServer` — a small HTTP server that serves offline tiles from
  `map_tiles/` to the Leaflet map.
- `build_map_html` / `build_plan_map_html` / `_fill_map_template` — generate the
  Leaflet HTML shown in the `QWebEngineView`.
- `TileDownloadThread` plus `deg2num` / `tile_range` / `count_tiles` — download offline
  tiles for a bounding box and zoom range.
- Standalone helpers: [`download_tiles.py`](../GCS_Project/download_tiles.py),
  [`download_leaflet.py`](../GCS_Project/download_leaflet.py),
  [`clean_bad_tiles.py`](../GCS_Project/clean_bad_tiles.py).

See [Maps & offline tiles](user-guide/maps-and-offline-tiles.md).

---

## The MAVLink worker (`mavlink_thread.py`)

[`mavlink_thread.py`](../GCS_Project/mavlink_thread.py) is the bridge between the GUI
and the engine. It is a drop-in replacement for an older self-contained thread, so its
public contract is fixed:

**Signals**

| Signal | Payload | Purpose |
| --- | --- | --- |
| `telemetry` | `dict` | Changed telemetry fields (10 Hz). |
| `position` | `float, float` | Latest lat / lon. |
| `status` | `str` | Human-readable status / command results. |
| `mission_status` | `str` | Mission upload / download progress. |
| `mission_downloaded` | `list` | Downloaded waypoints. |
| `param_received` | `str, float` | A parameter name / value. |

**Command methods** (all queue onto the worker, never block the GUI):
`queue_arm`, `queue_set_mode`, `queue_takeoff`, `queue_goto`, `queue_mission_upload`,
`queue_mission_download`, `queue_param_refresh`, `queue_param_set`, and `stop`.

Under the hood each of these calls the matching `Bridge` method — see the
[MAVLink Bridge API](reference/mavlink-bridge-api.md).
