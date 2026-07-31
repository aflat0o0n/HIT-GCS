# Getting started

[← Documentation home](Home.md)

This page takes you from a clean checkout to a live connection.

---

## 1. Prerequisites

- **Python 3.10 or newer** (the code uses `str | None` type unions).
- A working display (the app is a desktop GUI).
- One of:
  - **Mission Planner SITL** (simulator) for testing without hardware, or
  - a real autopilot reachable over serial radio / TCP / UDP.

## 2. Install dependencies

The core GUI needs four packages:

```bash
python -m pip install PyQt6 PyQt6-WebEngine pymavlink pyserial
```

Optional extras:

| Package | Enables |
| --- | --- |
| `opencv-python` | USB / network camera capture and recording (see [Camera & video](user-guide/camera-and-video.md)). |
| `fastapi uvicorn requests websockets` | The optional [REST/WebSocket backend](backend.md). |
| `pyinstaller` | [Building a packaged executable](development/build-and-packaging.md). |

## 3. Run the app

From the repository root:

```bash
python run.py
```

What happens:

1. [`run.py`](../run.py) puts `GCS_Project/` on the import path and calls
   `gcs_frontend_pyqt6.main()`.
2. The GUI window opens (`HIT - Ground Control Station`).
3. If no offline map tiles are present, a background download starts for the
   Taxila / Rawalpindi area (this is configurable — see
   [Maps & offline tiles](user-guide/maps-and-offline-tiles.md)).

On **Windows**, double-click [`HIT_GCS.bat`](../HIT_GCS.bat) instead — it runs the
same thing and prints a hint if a Python module is missing.

## 4. Connect to a vehicle

Press **Connect** in the top-right of the window, then pick a connection type. See
[Connections](user-guide/connections.md) for the full detail; the common cases:

### Mission Planner SITL, same PC

1. In Mission Planner: **SIMULATION → Multirotor / Plane**, and leave the
   `ArduCopter.exe` / `ArduPlane.exe` window open.
2. In the GCS: **Network (TCP)**, host `127.0.0.1`, port `5762`.

> SITL and telemetry radios usually allow only **one** MAVLink client. This GCS uses
> a single shared connection for telemetry, commands, missions, and parameters, so it
> does not fight Mission Planner for the port.

### Real radio / autopilot

- **Serial (COM + Baud)** — pick the COM port (or `/dev/ttyUSB0` on Linux) and the
  baud rate (typically `57600` for a telemetry radio).

### A UDP forward

- **Network (UDP)** — host `0.0.0.0`, port `14550` to receive a forwarded stream.

When a heartbeat arrives, the status pill turns to **LINK OK** and telemetry begins.

## 5. Next steps

- [Fly the vehicle](user-guide/flight-control.md) — arm, set a mode, take off, go-to.
- [Plan a mission](user-guide/mission-planning.md).
- [Read & tune parameters](user-guide/parameters.md).
- [Set up a camera feed](user-guide/camera-and-video.md).

If something goes wrong, see [Troubleshooting](troubleshooting.md).
