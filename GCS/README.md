# GCS backend

This folder is the **backend** of the HIT Integrated Ground Control Station: the
MAVLink engine plus an optional network service. It is imported in-process by the
desktop GUI in [`../GCS_Project/`](../GCS_Project/) and can also run standalone.

> 📖 Full documentation is in the wiki: **[`../docs/Home.md`](../docs/Home.md)**.
> This page is a quick pointer.

## Contents

| File | What it is |
| --- | --- |
| [`mavlink_bridge.py`](mavlink_bridge.py) | The MAVLink engine (`Bridge` class) — one connection, vehicle state, ACK-aware commands. |
| [`GCS_backend_service.py`](GCS_backend_service.py) | Optional FastAPI REST + WebSocket service around `Bridge`. |
| [`backend_inprocess.py`](backend_inprocess.py) | Starts the FastAPI app on a daemon thread (packaging-safe). |
| [`main.py`](main.py) | Entry point for the packaged (FastAPI in-process) variant. |
| [`Drone_client.py`](Drone_client.py) | Qt client that talks to the backend over HTTP. |
| [`GCS_launcher.py`](GCS_launcher.py) | Alternate launcher that spawns router + backend. |
| [`test_flight.py`](test_flight.py) | End-to-end SITL flight test. |
| [`gcs.spec`](gcs.spec), [`build_linux.sh`](build_linux.sh), [`build_windows.bat`](build_windows.bat) | PyInstaller build. |
| [`gcs_config.example.json`](gcs_config.example.json) | Copy to `gcs_config.json` and edit. |
| [`Backend_execution_commands.md`](Backend_execution_commands.md) | Step-by-step SITL test procedure. |

## Run the API service

```bash
pip install fastapi uvicorn pymavlink pyserial requests websockets
GCS_CONNECTION="tcp:127.0.0.1:5760" \
    python -m uvicorn GCS_backend_service:app --host 0.0.0.0 --port 8000
# docs at http://localhost:8000/docs
```

## Learn more

- [Backend guide](../docs/backend.md)
- [REST API reference](../docs/reference/rest-api.md)
- [MAVLink Bridge API](../docs/reference/mavlink-bridge-api.md)
- [Configuration](../docs/reference/configuration.md)
- [Testing with SITL](../docs/development/testing-with-sitl.md)
- [Build & packaging](../docs/development/build-and-packaging.md)

> For everyday operator use, run the desktop GUI from the repo root: `python run.py`.
