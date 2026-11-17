# HIT Integrated Ground Control Station

A desktop **Ground Control Station (GCS)** for ArduPilot / MAVLink vehicles — with a
strong focus on **VTOL / QuadPlane** aircraft — built by / for **Heavy Industries
Taxila (HIT)**. It gives an operator a single window to connect to a vehicle (real
radio or Mission Planner SITL), watch live telemetry on a synthetic horizon and map,
fly it, plan and upload missions, read/write parameters, and view a camera / video
feed — all offline-capable in the field.

The whole application runs in **one Python process**: a PyQt6 GUI that drives the
MAVLink engine ([`GCS/mavlink_bridge.py`](GCS/mavlink_bridge.py)) directly in-process.
There is no separate server to start and no web page to open for normal use.

<p align="center"><img src="GCS_Project/assets/hit_logo.png" alt="HIT logo" width="120"></p>

---

## Quick start

### Requirements

- Python 3.10+
- Install the dependencies:

```bash
python -m pip install PyQt6 PyQt6-WebEngine pymavlink pyserial
```

### Run the app
 
From the repository root:

```bash
python run.py
```

On Windows you can instead double-click **`HIT_GCS.bat`**.

Once the window opens, press **Connect** and choose your link:

| Vehicle / setup | Connection type | Address |
| --- | --- | --- |
| Mission Planner SITL on the same PC | Network (TCP) | `127.0.0.1` port `5762` |
| A Mission Planner UDP forward | Network (UDP) | `0.0.0.0` port `14550` |
| A real radio / autopilot | Serial (COM + Baud) | e.g. `COM7` @ `57600` |

> **First run downloads offline map tiles** for the Taxila / Rawalpindi area
> automatically (see [Maps & offline tiles](docs/user-guide/maps-and-offline-tiles.md)).
> A pre-packed tile set already ships in `GCS_Project/map_tiles/`.

---

## Main features

- **Live telemetry HUD** — synthetic attitude indicator (artificial horizon) with
  speed/altitude tapes, compass strip, wind arrow, battery, GPS fix / satellites /
  HDOP, EKF health, and VTOL state, all updated at 10 Hz.
- **VTOL / Copter interfaces** — a header selector switches between the VTOL
  (QuadPlane) and Copter / Drone interfaces. It follows the connected vehicle
  automatically, and a manual choice that does not match the vehicle is a locked
  preview (see [Vehicle selector](docs/user-guide/vehicle-selector.md)).
- **Flight control** — Arm / Disarm (with pre-arm safety checks), flight-mode
  switching, Takeoff, **right-click "Go to this position"**, RTL, Land, Pause /
  Resume, change speed / altitude, Set Home, and VTOL transition.
- **Mission planning** — click-to-add waypoints on the map, an editable waypoint
  table, upload / download missions to the vehicle, and load / save mission files,
  in a dedicated Mission Planning window.
- **Parameters** — read, filter, edit, and write live vehicle parameters with
  confirmed read-back.
- **Maps** — online **and** offline map tiles (street / satellite toggle) served by
  a built-in local tile server, powered by Leaflet.
- **Camera / video** — USB cameras, RTSP / HTTP streams, and GStreamer UDP feeds with
  auto-detect; capture snapshots and record video.
- **Flexible UI** — draggable / resizable floating panels, pop-out tool windows, and a
  day / night theme.
- **Message log** — a filterable, savable log of every status and command event.
- **Offline-first** — pre-packed map tiles, a tile downloader, and no cloud
  dependency, so it works in a field with no internet.

A backend variant also exposes a **REST + WebSocket API** —
see [Backend](docs/backend.md) and the [REST API reference](docs/reference/rest-api.md).

---

## Documentation

The complete wiki lives in [`docs/`](docs/Home.md). Start here:

- **[Documentation home / index](docs/Home.md)**
- [Getting started](docs/getting-started.md)
- [Architecture overview](docs/architecture.md)
- **Frontend:** [Frontend guide](docs/frontend.md)
- **Backend:** [Backend guide](docs/backend.md)
- **User guide:** [Connections](docs/user-guide/connections.md) ·
  [Flight control](docs/user-guide/flight-control.md) ·
  [Mission planning](docs/user-guide/mission-planning.md) ·
  [Parameters](docs/user-guide/parameters.md) ·
  [Maps & offline tiles](docs/user-guide/maps-and-offline-tiles.md) ·
  [Camera & video](docs/user-guide/camera-and-video.md) ·
  [Telemetry & HUD](docs/user-guide/telemetry-and-hud.md) ·
  [Logging](docs/user-guide/logging.md)
- **Reference:** [REST API](docs/reference/rest-api.md) ·
  [Configuration](docs/reference/configuration.md) ·
  [MAVLink Bridge API](docs/reference/mavlink-bridge-api.md)
- **Development:** [Build & packaging](docs/development/build-and-packaging.md) ·
  [Testing with SITL](docs/development/testing-with-sitl.md)
- [Troubleshooting](docs/troubleshooting.md)

  rtsp://192.168.144.25:8554/video1


---

## Repository layout

| Path | What it is |
| --- | --- |
| [`run.py`](run.py) | Single-file launcher — runs the whole app in one process. |
| [`HIT_GCS.bat`](HIT_GCS.bat) | Windows double-click launcher. |
| [`GCS_Project/`](GCS_Project/) | The **frontend** — PyQt6 GUI, map, camera, tiles. |
| [`GCS_Project/gcs_frontend_pyqt6.py`](GCS_Project/gcs_frontend_pyqt6.py) | The main GUI application. |
| [`GCS_Project/mavlink_thread.py`](GCS_Project/mavlink_thread.py) | GUI worker that drives the MAVLink engine. |
| [`GCS/`](GCS/) | The **backend** — MAVLink engine + optional FastAPI service. |
| [`GCS/mavlink_bridge.py`](GCS/mavlink_bridge.py) | The MAVLink engine (`Bridge` class). |
| [`GCS/GCS_backend_service.py`](GCS/GCS_backend_service.py) | Optional FastAPI REST + WebSocket service. |

See the [Architecture overview](docs/architecture.md) for how these fit together.

## Related documentation

Because this GCS speaks MAVLink to ArduPilot, the upstream docs are the authority on
vehicle behaviour, flight modes, and parameters:

- [ArduPilot documentation](https://ardupilot.org/ardupilot/)
- [ArduPlane / QuadPlane](https://ardupilot.org/plane/)
- [Mission Planner](https://ardupilot.org/planner/)
- [MAVLink protocol](https://mavlink.io/)
