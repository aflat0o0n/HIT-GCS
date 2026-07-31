# Architecture overview

[← Documentation home](Home.md)

The HIT Integrated GCS is deliberately simple to deploy: **the whole application runs
in one Python process**. The PyQt6 GUI imports the MAVLink engine directly and drives
it in-process. There is no server to start and no web page to open for normal use.

```
┌──────────────────────────────────────────────────────────────────┐
│  Python process  (started by run.py / HIT_GCS.bat)                 │
│                                                                    │
│   GCS_Project/gcs_frontend_pyqt6.py   ← PyQt6 GUI (main thread)    │
│        │  creates                                                  │
│        ▼                                                           │
│   GCS_Project/mavlink_thread.py       ← QThread worker            │
│        │  imports via backend_link.py                             │
│        ▼                                                           │
│   GCS/mavlink_bridge.py  (Bridge)     ← MAVLink engine            │
│        │  pymavlink                                                │
└────────┼───────────────────────────────────────────────────────┘
         │  MAVLink (TCP / UDP / serial)
         ▼
   Vehicle / SITL / telemetry radio
```

---

## The two layers

### Frontend — `GCS_Project/`

The user-facing PyQt6 application. See the [Frontend guide](frontend.md) for a full
tour.

- [`gcs_frontend_pyqt6.py`](../GCS_Project/gcs_frontend_pyqt6.py) — the entire GUI:
  the main window, tab bar, Data / Plan / Parameter / Log views, the synthetic
  horizon, the map, the camera view, floating panels, and tool windows.
- [`mavlink_thread.py`](../GCS_Project/mavlink_thread.py) — a `QThread` that owns the
  connection to the engine. It exposes a queue-based command API and emits Qt signals
  (`telemetry`, `position`, `status`, `mission_status`, `mission_downloaded`,
  `param_received`) back to the GUI.
- [`backend_link.py`](../GCS_Project/backend_link.py) — puts the sibling `GCS/` folder
  on `sys.path` so `from mavlink_bridge import Bridge` resolves. It also honours the
  `HIT_GCS_BACKEND_DIR` environment variable to relocate the backend.

### Backend — `GCS/`

The MAVLink engine and an optional network service. See the [Backend guide](backend.md).

- [`mavlink_bridge.py`](../GCS/mavlink_bridge.py) — the `Bridge` class: one MAVLink
  connection, a receive thread that maintains vehicle state, and ACK-aware commands
  (arm, mode, takeoff, goto, RTL, land, missions, parameters…). This is the heart of
  the system and is shared by both the desktop GUI and the FastAPI service.
- [`GCS_backend_service.py`](../GCS/GCS_backend_service.py) — an **optional** FastAPI
  app that wraps `Bridge` in a REST + WebSocket API and a browser test panel.
- [`backend_inprocess.py`](../GCS/backend_inprocess.py),
  [`main.py`](../GCS/main.py), [`Drone_client.py`](../GCS/Drone_client.py),
  [`GCS_launcher.py`](../GCS/GCS_launcher.py) — the packaging / service variant (see
  below).

---

## How the GUI talks to the engine

At runtime the flow is:

1. The GUI creates a `MavlinkThread(connection_string, baud)` and connects its Qt
   signals to slots that update the map, horizon, and readouts.
2. `MavlinkThread.run()` calls `Bridge.connect(...)`, which waits for a heartbeat.
3. The `Bridge` receive thread keeps `Bridge.snapshot()` current from incoming MAVLink
   messages.
4. The worker polls `snapshot()` at 10 Hz and emits **only changed fields** as a
   `telemetry` signal, so the GUI is not flooded with unchanged state.
5. GUI actions (Arm, Set Mode, Takeoff, Go-to, mission upload, parameter set…) are
   pushed onto the worker's command queue and executed against the single shared
   connection — never a second connection.

This single-connection discipline matters: SITL and most telemetry radios accept only
one MAVLink client, so all traffic multiplexes over one link.

---

## The FastAPI / packaging variant

There is a second way to run the engine, used mainly for **packaged builds** and for
exposing an **HTTP API** (for a phone, another PC, or Mission Planner sharing the
seat):

- [`main.py`](../GCS/main.py) starts the FastAPI backend **in-process** via
  [`backend_inprocess.py`](../GCS/backend_inprocess.py), then shows a PyQt window.
- [`Drone_client.py`](../GCS/Drone_client.py) is a Qt client that talks to that
  backend over HTTP instead of importing `Bridge` directly.
- [`GCS_launcher.py`](../GCS/GCS_launcher.py) is an alternate launcher that can spawn a
  MAVProxy router plus uvicorn as child processes.
- [`gcs.spec`](../GCS/gcs.spec) builds this variant with PyInstaller.

See [Backend](backend.md), the [REST API reference](reference/rest-api.md), and
[Build & packaging](development/build-and-packaging.md) for details.

> **Which one do I run?** For everyday operator use, run `python run.py` — the
> single-process desktop GUI. The FastAPI variant is for API access and packaged
> distribution.

---

## Threading model

| Thread | Owner | Responsibility |
| --- | --- | --- |
| Main / GUI | Qt | All widgets, painting, user input. |
| `MavlinkThread` | `QThread` | Command queue + 10 Hz telemetry polling. |
| Bridge RX loop | `Bridge` | Reads MAVLink, maintains vehicle state. |
| Tile download | `TileDownloadThread` | Fetches offline map tiles. |
| Camera | `CameraThread` / `CameraProbeThread` | Video capture and auto-detect. |
| Local tile server | `LocalTileServer` | Serves offline tiles to the Leaflet map. |

State is passed between threads via Qt signals (thread-safe) and thread-safe queues.
