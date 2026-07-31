# REST API reference

[← Documentation home](../Home.md) · [Reference](../Home.md#reference)

This page documents the **optional** FastAPI service,
[`GCS/GCS_backend_service.py`](../../GCS/GCS_backend_service.py). The desktop GUI does
**not** use it — it imports the `Bridge` engine in-process. Run the service when you
want to control the vehicle over HTTP / WebSocket from another machine (a phone, a
tablet, or a second PC).

Every command endpoint **blocks until the vehicle acknowledges**
(`COMMAND_ACK` / `MISSION_ACK` / `PARAM_VALUE` read-back) and returns the real result —
nothing is fire-and-forget.

---

## Running the service

```bash
pip install fastapi uvicorn pymavlink pyserial requests websockets
cd GCS
GCS_CONNECTION="tcp:127.0.0.1:5760" \
    python -m uvicorn GCS_backend_service:app --host 0.0.0.0 --port 8000
```

- Base URL: `http://localhost:8000/`
- Auto-generated interactive docs (Swagger UI): `http://localhost:8000/docs`

Set `GCS_AUTOCONNECT=1` (with `GCS_CONNECTION`) to have the service connect itself and
self-heal on startup. See [Configuration](configuration.md).

---

## Connection

| Method | Path | Body | Purpose |
| --- | --- | --- | --- |
| `POST` | `/connect` | `{connection?, baud?}` | Open a MAVLink link (falls back to env / config defaults). |
| `POST` | `/disconnect` | — | Close the link. |
| `GET` | `/status` | — | Connection flag + latest vehicle snapshot. |
| `GET` | `/ports` | — | List available serial ports. |

## Flight commands

| Method | Path | Body | Purpose |
| --- | --- | --- | --- |
| `POST` | `/command/arm` | `{"arm": true\|false}` | Arm / disarm. |
| `POST` | `/command/mode` | `{"mode": "GUIDED"}` | Set flight mode by name. |
| `POST` | `/command/takeoff` | `{"altitude": 10}` | Take off to altitude (m). |
| `POST` | `/command/goto` | `{"lat":…, "lon":…, "altitude":…}` | Fly to a point in GUIDED. |
| `POST` | `/command/rtl` | `{vtol_land?}` | Return to launch. |
| `POST` | `/command/land` | — | Land in place. |
| `POST` | `/command/pause` | — | Hold / loiter. |
| `POST` | `/command/resume` | — | Resume. |
| `POST` | `/command/speed` | `{"speed":…, airspeed?}` | Change speed (m/s). |
| `POST` | `/command/altitude` | `{"altitude":…}` | Change altitude (m). |
| `POST` | `/command/set_wp` | `{"seq":…}` | Set the active waypoint. |
| `POST` | `/command/set_home` | `{use_current?, lat?, lon?, alt?}` | Set home position. |
| `POST` | `/command/transition` | `{"fixed_wing": true\|false}` | VTOL transition (QuadPlane). |
| `POST` | `/command/mission_start` | — | Begin the AUTO mission. |
| `GET` | `/modes` | — | Available flight modes for the vehicle. |

## Missions, fences, rally points

| Method | Path | Body | Purpose |
| --- | --- | --- | --- |
| `GET` | `/mission` | — | Download the current mission. |
| `POST` | `/mission` | `{"waypoints":[…]}` | Upload a mission (verified). |
| `DELETE` | `/mission` | — | Clear the mission. |
| `GET` / `POST` / `DELETE` | `/fence` | `{"waypoints":[…]}` | Geofence polygon / circle items. |
| `GET` / `POST` / `DELETE` | `/rally` | `{"waypoints":[…]}` | Rally points (alternate QRTL landing spots). |

## Parameters

| Method | Path | Body | Purpose |
| --- | --- | --- | --- |
| `GET` | `/parameters` | — | Fetch the full parameter list. |
| `GET` | `/parameters/{name}` | — | Fetch one parameter. |
| `PUT` | `/parameters/{name}` | `{"value":…}` | Set a parameter, verified by read-back. |

## Logs & events

| Method | Path | Purpose |
| --- | --- | --- |
| `GET` | `/logs` | List available log files. |
| `GET` | `/logs/{name}` | Download a log file. |
| `GET` | `/events?since={seq}` | Vehicle events (STATUSTEXT / command results) since a sequence number. |

## Telemetry stream

| Protocol | Path | Purpose |
| --- | --- | --- |
| `WebSocket` | `/ws/telemetry` | Typed JSON frames at 10 Hz. |

Frames are typed so clients can route on `type` and ignore unknown types (forward
compatibility):

```jsonc
{ "type": "state", ... }   // full snapshot, 10 Hz
{ "type": "event", "seq": 12, "severity": 4, "severity_name": "WARNING",
  "text": "PreArm: ...", "time": 1690000000.0 }   // as STATUSTEXT arrives
```

On connect, the server backfills the last ~20 events so a (re)connecting client sees
recent context.

---

## Request body shapes

Defined as Pydantic models in
[`GCS_backend_service.py`](../../GCS/GCS_backend_service.py): `ConnectBody`, `ArmBody`,
`ModeBody`, `TakeoffBody`, `GotoBody`, `RtlBody`, `SpeedBody`, `AltitudeBody`,
`SetWpBody`, `SetHomeBody`, `TransitionBody`, `MissionBody`, `ParamSetBody`.

The command result shape mirrors the engine's — see the
[MAVLink Bridge API](mavlink-bridge-api.md) for the `accepted` / `result` / `confirmed`
fields.

---

Related: [Backend guide](../backend.md) · [Configuration](configuration.md)
