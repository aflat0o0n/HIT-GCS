# Flight control

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

Once [connected](connections.md), the Data tab gives you the controls to fly the
vehicle. Every command is **ACK-aware**: the GCS waits for the vehicle's
acknowledgement and reports whether the command was **accepted** or **rejected** (with
the reason) in the status line and the [message log](logging.md).

> ⚠️ These commands move a real aircraft. Know your vehicle, airspace, and failsafes.
> ArduPilot's [flight modes](https://ardupilot.org/plane/docs/flight-modes.html) are
> the authority on what each mode does.

---

## Arm / Disarm

A single **Arm** button toggles: it arms when disarmed and disarms when armed, and its
label and colour always advertise the action a click will perform
(`toggle_arm` / `_refresh_arm_button`), driven by the real armed state from the
heartbeat.

### Pre-arm safety checks

Before arming, the GCS runs local safety checks (`_get_arm_safety_warnings`) against
these thresholds:

| Check | Threshold |
| --- | --- |
| Satellites | ≥ `MIN_SATS_FOR_ARM` (6) |
| HDOP | ≤ `MAX_HDOP_FOR_ARM` (2.0) |
| Battery | ≥ `MIN_BATTERY_FOR_ARM` (20 %) |

If a check fails you are warned before the arm command is sent. (The vehicle's own
pre-arm checks still apply and may reject the command regardless.)

---

## Flight modes

The **Flight Modes** panel offers quick-select buttons for the VTOL-focused list
(`MODE_LIST`): **QStabilize, Manual, Guided, Cruise, Auto**. The active mode is
highlighted from live telemetry (`set_flight_mode`).

The full set of ArduPlane modes the GCS understands is defined in `PLANE_MODES`
(Manual, Circle, Stabilize, Training, Acro, FBWA, FBWB, Cruise, Autotune, Auto, RTL,
Loiter, Takeoff, Guided, QStabilize, QHover, QLoiter, QLand, QRTL, QAutotune, QAcro,
Thermal, and more). Modes are sent by number via `Bridge.set_mode_number`.

---

## Takeoff

**Takeoff** sends `NAV_TAKEOFF` with an altitude of **zero** (`TAKEOFF_ALT_M`). There is
no altitude box beside the button and the GCS names no climb height of its own: how high
the aircraft goes is decided in the plan and by the aircraft's own takeoff parameters,
not typed at the moment of takeoff. The previous behaviour — flying to whatever number
sat in the box — is gone.

> A zero-altitude `NAV_TAKEOFF` is at the autopilot's discretion. ArduPilot may reject
> the command outright or accept it and not climb; the FC's ACK is reported in the log
> either way. Confirm on SITL what your airframe does with it before flying.

`send_takeoff` switches the vehicle to Guided if it is in another mode
(`NAV_TAKEOFF` is rejected outside Guided) and issues the command. The vehicle must be
armed. For VTOL aircraft this is a vertical takeoff.

There is no pre-takeoff confirmation dialog: pressing **Takeoff** sends the command.
The local safety checks run before **Arm** (see above), not here — the old takeoff
prompt only looked at the arm state, so it announced "All pre-takeoff checks passed"
without having checked anything else.

---

## Go-to (right-click "Go to this position")

Right-click anywhere on the Data-tab map to get **"Go to this position"**. The GCS:

1. captures the clicked lat/lon (`_poll_goto_request` → `_handle_goto_request`);
2. sends a GUIDED go-to at the current/target altitude (`_send_goto` →
   `Bridge.goto`).

This is the quickest way to redirect the aircraft to a point without editing a mission.

---

## RTL, Land, Pause / Resume

From the actions panel / commands (`send_command`, backed by the `Bridge`):

| Action | Effect |
| --- | --- |
| **RTL** | Return-to-launch (`Bridge.rtl`; VTOL land option available). |
| **Land** | Land in place (`Bridge.land`). |
| **Pause** | Hold / loiter at the current point (`Bridge.pause`). |
| **Resume** | Resume the mission / guided flight (`Bridge.resume`). |

---

## In-flight adjustments

The engine also supports (exposed via the backend API and internal calls):

- **Change speed** — `Bridge.change_speed(speed_ms, airspeed=…)`.
- **Change altitude** — `Bridge.change_altitude(alt_m)`.
- **Set current waypoint** — `Bridge.set_current_wp(seq)`.
- **Set home** — `Bridge.set_home(use_current | lat, lon, alt)` (also in the
  [Mission Planning window](mission-planning.md)).
- **VTOL transition** — `Bridge.vtol_transition(to_fixed_wing=…)` to switch a QuadPlane
  between hover and forward flight.

The current VTOL state (hover / fixed-wing / transitioning) is shown on the HUD — see
[Telemetry & HUD](telemetry-and-hud.md).

---

Related: [Connections](connections.md) · [Mission planning](mission-planning.md) ·
[MAVLink Bridge API](../reference/mavlink-bridge-api.md)
