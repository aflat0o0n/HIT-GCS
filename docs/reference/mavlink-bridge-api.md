# MAVLink Bridge API reference

[← Documentation home](../Home.md) · [Reference](../Home.md#reference)

The `Bridge` class in [`GCS/mavlink_bridge.py`](../../GCS/mavlink_bridge.py) is the
MAVLink engine — the single owner of the connection and vehicle state. It is used
in-process by the desktop GUI (through
[`mavlink_thread.py`](../../GCS_Project/mavlink_thread.py)) and wrapped by the
[FastAPI service](rest-api.md).

This is a code-level reference. For task-oriented help, see the
[user guide](../Home.md#user-guide).

---

## Lifecycle

| Method | Description |
| --- | --- |
| `connect(connection=DEFAULT_CONNECTION, baud=115200)` | Open the link and wait up to 15 s for a heartbeat. Raises `ConnectionError` if none. Sets source system to 254 and requests telemetry streams. |
| `disconnect() -> dict` | Cleanly close the link. |
| `teardown()` | Stop threads and release the connection. |
| `start_supervisor(connection, baud=115200)` | Connect and self-heal (auto-reconnect) forever — used for autonomous / headless operation. |
| `snapshot() -> dict` | Thread-safe copy of vehicle state + `link_alive` + `connected`. |
| `events_since(seq) -> list` | Vehicle events (STATUSTEXT / results) since a sequence number. |
| `available_modes() -> dict` | Flight modes valid for this vehicle (copter and plane differ). |

## Flight commands

All command methods are **ACK-aware** — they issue the command and wait for the
vehicle's acknowledgement, returning a result dict (see below).

| Method | Description |
| --- | --- |
| `arm(arm: bool) -> dict` | Arm / disarm. |
| `set_mode(mode: str) -> dict` | Set mode by name (validates against the vehicle's mode map). |
| `set_mode_number(mode_number: int) -> dict` | Set mode by raw `custom_mode` number (what the GUI calls). |
| `takeoff(alt_m: float) -> dict` | Take off to altitude. |
| `goto(lat, lon, alt_m) -> dict` | Fly to a point in GUIDED. |
| `rtl(vtol_land=False) -> dict` | Return to launch. |
| `land() -> dict` | Land in place. |
| `pause() -> dict` / `resume() -> dict` | Hold / loiter and resume. |
| `change_speed(speed_ms, airspeed=True) -> dict` | Change target speed. |
| `change_altitude(alt_m) -> dict` | Change target altitude. |
| `set_current_wp(seq) -> dict` | Set the active waypoint. |
| `set_home(use_current, lat=0, lon=0, alt=0) -> dict` | Set home position. |
| `vtol_transition(to_fixed_wing: bool) -> dict` | QuadPlane hover ↔ forward-flight transition. |

## Missions

| Method | Description |
| --- | --- |
| `mission_download(kind="mission") -> list` | Download mission / fence / rally items. |
| `mission_upload(waypoints, kind="mission", on_progress=None) -> dict` | Verified upload with per-waypoint progress. |
| `mission_clear(kind="mission") -> dict` | Clear items on the vehicle. |
| `mission_start() -> dict` | Begin the AUTO mission. |
| `expand_takeoff_legs(waypoints) -> list` | Module function: adds the navigation leg a positioned takeoff needs. |

### Takeoff items get their leg added

ArduPilot's `NAV_TAKEOFF` / `NAV_VTOL_TAKEOFF` use only the **altitude** of their
mission item — the firmware climbs where the aircraft stands and ignores the item's
lat/lon. A plan whose first waypoint is a takeoff would therefore climb at home and fly
straight to waypoint 2, never visiting the position the takeoff was placed on.

`mission_upload(kind="mission")` runs `expand_takeoff_legs` over the list first: every
takeoff that carries a real lat/lon is followed by a `NAV_WAYPOINT` at that same
position, altitude and frame, so the drawn route is the flown route. The added item's
params are zeroed (a takeoff's `param1` is minimum pitch; a waypoint's is hold time).

The expansion is idempotent — a takeoff already followed by a leg to its own position is
left alone, so re-uploading a plan, or one read back off the vehicle, never stacks
duplicates. A takeoff with no position (lat/lon `0`) is left alone too. Fence and rally
uploads are never touched. The result dict reports `takeoff_legs_added`.

## Parameters

| Method | Description |
| --- | --- |
| `param_fetch_all(timeout_s=60, on_param=None) -> dict` | Fetch all params; returns `{count_received, count_expected, complete}`. |
| `param_get(name) -> dict` | Read one parameter. |
| `param_set(name, value) -> dict` | Write and verify by read-back; returns `{accepted, confirmed, …}`. |

---

## Result shapes

### Command results

ACK-aware commands return a dict describing the vehicle's response, e.g.:

```jsonc
{ "accepted": true, "result": 0 }        // accepted
{ "accepted": false, "result": 4 }       // rejected (MAV_RESULT code)
```

The GUI reports these directly ("… command accepted" / "rejected (N)").

### Parameter set

```jsonc
{ "accepted": true, "confirmed": 5.0 }   // vehicle stored 5.0
{ "accepted": false, "confirmed": 3.0 }  // vehicle still holds 3.0
```

`confirmed` is always the value the vehicle actually holds after the write, read back
from the FC — never an optimistic echo.

---

## Telemetry snapshot

`snapshot()` returns the vehicle state dict. Its fields are documented in
[Telemetry & HUD](../user-guide/telemetry-and-hud.md#telemetry-fields-reference).
Key extras added by `snapshot()`:

| Field | Meaning |
| --- | --- |
| `link_alive` | `True` while a heartbeat was seen within the stale window. |
| `connected` | Whether the link is open. |

---

## Module-level defaults

`mavlink_bridge.py` also exports `DEFAULT_CONNECTION`, `DEFAULT_BAUD`, and `LOG_DIR`,
imported by the backend service.

---

Related: [Backend guide](../backend.md) · [REST API](rest-api.md) ·
[Frontend worker](../frontend.md#the-mavlink-worker-mavlink_threadpy)
