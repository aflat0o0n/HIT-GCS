# Backend guide

[← Documentation home](Home.md)

The backend lives in [`GCS/`](../GCS/). It has two parts:

1. **The MAVLink engine** ([`mavlink_bridge.py`](../GCS/mavlink_bridge.py)) — always
   used, whether you run the desktop GUI or the network service.
2. **An optional FastAPI service** ([`GCS_backend_service.py`](../GCS/GCS_backend_service.py))
   — wraps the engine in a REST + WebSocket API.

---

## The MAVLink engine — `Bridge`

[`mavlink_bridge.py`](../GCS/mavlink_bridge.py) defines the `Bridge` class, the single
owner of the MAVLink connection. It:

- opens exactly **one** connection (`connect(connection, baud)`), waiting for a
  heartbeat and hardening UDP so shared-port setups don't double-send;
- requests the telemetry streams it needs at sensible rates (position/attitude at
  10 Hz, HUD at 5 Hz, status/GPS at 2 Hz, etc.) via `MAV_CMD_SET_MESSAGE_INTERVAL`;
- runs a **receive loop** on its own thread that keeps a `state` dict current;
- exposes `snapshot()` — a thread-safe copy of vehicle state plus `link_alive` and
  `connected`;
- issues **ACK-aware commands** that wait for the vehicle's acknowledgement and report
  whether it was accepted or rejected.

The full method list and the snapshot fields are documented in the
[MAVLink Bridge API reference](reference/mavlink-bridge-api.md). Highlights:

| Area | Methods |
| --- | --- |
| Connection | `connect`, `disconnect`, `teardown`, `snapshot`, `start_supervisor` |
| Flight | `arm`, `set_mode`, `set_mode_number`, `takeoff`, `goto`, `rtl`, `land`, `pause`, `resume` |
| Adjust | `change_speed`, `change_altitude`, `set_current_wp`, `set_home`, `vtol_transition` |
| Missions | `mission_download`, `mission_upload`, `mission_clear`, `mission_start` |
| Parameters | `param_fetch_all`, `param_get`, `param_set` |
| Events | `events_since`, `available_modes` |

Because the engine is a plain Python class, it is reused verbatim by the desktop GUI
(via [`mavlink_thread.py`](../GCS_Project/mavlink_thread.py)) and by the FastAPI
service.

---

## The FastAPI service — optional

[`GCS_backend_service.py`](../GCS/GCS_backend_service.py) exposes the engine over HTTP.
Run it when you want a **REST API** or a **WebSocket telemetry stream** — for example
to let a phone, a tablet, or a second PC (or Mission Planner) share the seat.

### Run it directly

```bash
pip install fastapi uvicorn pymavlink pyserial requests
cd GCS
GCS_CONNECTION="tcp:127.0.0.1:5760" \
    python -m uvicorn GCS_backend_service:app --host 0.0.0.0 --port 8000
```

Then:

- REST + WebSocket at `http://localhost:8000/`
- Interactive API docs (Swagger UI) at `http://localhost:8000/docs`

The connection can be set with the `GCS_CONNECTION` / `GCS_BAUD` environment variables,
via `gcs_config.json`, or at runtime through `POST /connect`. See
[Configuration](reference/configuration.md).

The endpoints (connect, status, command/*, mission, parameters, logs, events, and the
WebSocket telemetry feed) are documented in the
[REST API reference](reference/rest-api.md).

### Run it in-process

[`backend_inprocess.py`](../GCS/backend_inprocess.py) starts the same FastAPI app on a
daemon thread inside a GUI process — the pattern used for packaged builds, because
spawning uvicorn as a child process breaks under PyInstaller. It:

- reads host / port from `gcs_config.json` (defaults `0.0.0.0:8000`);
- picks a free port if the preferred one is busy;
- blocks until the server answers, then returns the URL the client should use.

Binding to `0.0.0.0` makes the API reachable from other devices; use `127.0.0.1` to
keep it local-only.

### The HTTP client

[`Drone_client.py`](../GCS/Drone_client.py) is a Qt client (`DroneClient`) that talks
to the FastAPI backend over HTTP and re-emits telemetry / command-result / connection
signals — the counterpart used by [`main.py`](../GCS/main.py) instead of importing
`Bridge` directly.

### The launcher

[`GCS_launcher.py`](../GCS/GCS_launcher.py) is an alternate stack launcher: it can
spawn a MAVProxy router and uvicorn as hidden child processes with `start_all()` /
`stop_all()`, health-checking them before the GUI appears. Configuration comes from
`gcs_config.json` (`drone_connection`, `drone_baud`, `backend_port`, `gcs_port`,
`mp_port`).

---

## Testing the backend

- [`test_flight.py`](../GCS/test_flight.py) — an end-to-end SITL flight test.
- [`Backend_execution_commands.md`](../GCS/Backend_execution_commands.md) — a
  step-by-step SITL test procedure (backend alone, then the full topology).

See [Testing with SITL](development/testing-with-sitl.md).

> **Never run the flight test against a real vehicle** — it commands an actual takeoff.
