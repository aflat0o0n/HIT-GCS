# Swarm missions on the Plan screen: build and test

[← Documentation home](../Home.md) · [User guide](../user-guide/mission-planning.md#swarm-missions-one-mission-per-drone) ·
[Full report (HTML)](../reports/swarm-mission-planning-report.html)

**Date:** 2026-11-22 · **Branch:** `dev+copter` · **Test:**
[`tools/swarm_plan_check.py`](../../tools/swarm_plan_check.py) · **17/17**

## What was built

- **Plan screen:** a **MISSION FOR** row when the Swarm window has drones.
  - It holds **This vehicle** (the header connection, unchanged) plus one chip per drone.
  - Each drone has its own mission. The other drones' routes show faint, with live drone markers.
  - **Write / Read / Clear on Vehicle** act on the selected drone through the Swarm link.
  - **Upload all** writes every drone's mission, one after another.
- **Automatic spacing:**
  - **Height layers:** a different height for each drone's mission, with the step never under the vertical limit + 1 m.
  - **Copy route to others:** sideways ≥ 1.5 × the horizontal limit, at least 15 m, per drone, on its own height.
  - **Check spacing:** every pair of routes, including the take-off climbs, against the horizontal **and** vertical limits.
  - **Before upload:** a takeoff is added if missing, and conflicts can be fixed with height layers.
- **Engine:** `SwarmEngine.mission_upload / mission_download / mission_clear`, which retry on a lossy link and run one transfer at a time per drone.
- **Swarm Auto on the ground:** sends `MAV_CMD_MISSION_START`.

## Test (three ArduCopter SITL drones, one shared UDP link, 3 % loss each way)

| Step | Result |
| --- | --- |
| Chips | One per drone on the Plan screen. |
| Drone 1 planned by map clicks | 4 waypoints at its layer (20 m). |
| Copy route | Drones 2 and 3 shifted 15 m / 30 m sideways, at 25 / 30 m. Check spacing: clear. |
| Drone 2 re-planned to cross drone 1 at 20 m | Check spacing reports it. |
| Upload all | The spacing dialog offered **Fix with height layers**; drone 2 moved to 25 m. All three written in 1.5 s over the lossy link. The referee read every mission back: identical. |
| This vehicle | Keeps its own plan; Write still uses the header link. |
| Fly | Guided, Arm, Auto: each drone took off from its mission and reached every waypoint at 20.0 / 25.0 / 30.0 m. No separation alarm. RTL ALL: all at home. |

## Bugs found and fixed while building

1. **Auto from the ground didn't take off.** An armed copter in AUTO on the
   ground waits for the pilot's throttle, then disarms after about 10 s. Swarm
   **Auto** now sends `MAV_CMD_MISSION_START` (Mission Planner's Start Mission)
   to grounded, armed drones.
2. **False "too close" on copied routes.** The spacing check drew a sloped
   climb from the take-off spot. It now models a vertical climb, then level
   flight.
3. **Chips cut off on a narrow window.** The tools moved to their own row,
   and each chip's minimum width is its label.
4. **Auto pressed right after Arm missed a drone.** The GCS still saw it as
   disarmed (the heartbeat was lost), sent a plain mode change, and the drone
   disarmed on the ground. Auto now waits up to 2 s for a grounded drone's
   armed state before choosing. Two further full runs: 17/17 each.

## Copters only

The Swarm is for copters only (the user's decision, 2026-11-22). A VTOL on a
swarm link:
- is shown but never commanded;
- gets no Plan-screen chip;
- can't appear in a swarm mission, which may not hold VTOL_TAKEOFF / VTOL_LAND
  items.

Checked by `tools/swarm_copter_only_check.py` (copter + QuadPlane SITL, 14/14).

## Earlier tests re-run after the change

These all passed:

| Test | Result |
| --- | --- |
| `copter_function_test` (includes Plan Write/Read on the header connection) | 57/57 |
| VTOL `sitl_interface_flight` | 27/27 |
| `swarm_check` | 27/27 |
| `swarm_ack_check` | 8/8 |
| `vehicle_selector_check` | 43/43 |
| `mission_length_check` | 28/28 |
| `takeoff_leg_check` | 9/9 |
| `battery_display_check` | 12/12 |
| `companion_heartbeat_check` | 8/8 |
| `button_audit` phase A | 76 buttons, 0 errors |
| `swarm_wheel_check`, `swarm_spin_width_check` | pass |

`waypoint_drag_check` is 6/9 under the offscreen platform on the old code as
well. It needs a real X display, which this environment cannot start.
