# HIT Integrated GCS — test and fix report

**Branch:** `claude/vtol-flight-simulation-test-pzhu09`
**Scope:** started as "does the new VTOL map symbol fly?", extended into Mission
Planner compatibility, a real mission flight, a full button audit, and four
fixes.
**Result:** 10 commits, 818 insertions / 32 deletions across 10 files.
Two of those files are application code; the rest is test tooling and notes.

---

## 1. How this was tested

Mission Planner itself is a Windows .NET GUI and cannot run in the Linux
container this work was done in. What Mission Planner's SIMULATION button
launches, however, is ArduPlane SITL — and ArduPilot publishes the same builds
for Linux. So the vehicle side of every test below is the **genuine ArduPlane
firmware**, configured as a QuadPlane, homed at Taxila (33.675, 72.95), with
SERIAL2 on **TCP 5762** — the exact port Mission Planner's SITL exposes and the
one the GCS's Connect defaults already point at.

The GCS itself was run unmodified and headless under Xvfb, driven by pressing
its real controls and answering its real confirmation dialogs.

One methodological note that matters: the map marker was never verified from
the Python side. Every check read the marker's state **out of the live Leaflet
page** — its `getLatLng()`, its CSS rotation transform, whether `vtol.svg` had
actually loaded (`complete && naturalWidth`), and the polyline length. The
application believing the aircraft moved proves nothing about what the operator
sees.

---

## 2. What was verified

### 2.1 The VTOL map symbol flies

Flown against a scripted quadplane sortie and, later, against real SITL.

| Check | Result |
| --- | --- |
| Marker position | Matched the vehicle to 7 decimal places across **843** position fixes |
| Rotation | Followed heading through the full circle (0 → 26 → 62 → 97 → 180 → 260 → 330 → 0) |
| `assets/vtol.svg` | Loaded from the tile server, `naturalWidth=150`, on both maps |
| Rendered size | 44 px on the Data map, 42 px on the Plan map |
| Flight path | Polyline grew to 843 points and drew the flown track |
| Plan map | Mirrored the same position and heading; home marker came from the vehicle |

### 2.2 Both Mission Planner topologies

The bridge has code for running alongside Mission Planner that had no test at
all. Both documented setups were flown with Mission-Planner-shaped traffic
injected on the same link — heartbeats from sysid 255 announcing
`MAV_TYPE_GCS`, and `COMMAND_ACK`s addressed to 255:

| Topology | Result |
| --- | --- |
| MP SITL, TCP `127.0.0.1:5762` | Marker flew the whole sortie; mode and armed state stayed the vehicle's |
| MP UDP forward, `0.0.0.0:14550` | Same |

Mission Planner's traffic is filtered correctly rather than driving the display.

### 2.3 A real mission, flown through the app's own controls

Load Mission → Write → Read back → Arm → Takeoff → AUTO → QRTL, on real
firmware, with a valid 4-waypoint plan at 50 m.

- Mission written and read back 4/4
- VTOL takeoff to 50 m
- AUTO around all four legs
- Mission end into QRTL, vertical landing, disarm at home

### 2.4 Every button in the application

A tool walks the live widget tree and clicks everything, disconnected and then
connected to SITL, recording exceptions, log lines, status text and dialogs.

**32 buttons, 0 exceptions.** Disconnected, every control declines gracefully.
Connected, commands are accepted and acknowledged; the Parameter tab read
**1546/1546** parameters from the vehicle.

Three structural things had to be handled to get honest coverage, each of which
initially hid buttons: Plan/Parameter/Log are **separate windows**, not tab
pages; the Day Mode toggle **rebuilds the central widget** and orphans widget
pointers; and **two buttons are labelled "Connect"** (the link and the camera).

---

## 3. Defects found

### Fixed (commit `cd40b3c`)

**1. The pre-arm dialog passed checks it never ran.** *Critical.*
`_get_arm_safety_warnings` only compared GPS satellites, HDOP and battery when
those values were already numbers. Before the first telemetry arrives — the
state of every fresh connection — each check was skipped and the operator was
told **"All pre-arm checks passed"**. It also never checked GPS fix type or EKF
health at all. Fixed: missing data is now a warning in its own right, and fix
type and EKF health are checked. EKF health was already tracked by the Bridge
but nothing forwarded it, so `mavlink_thread` now emits `ekf_ok`.

**2. A lost link ended the session.** *Critical.*
After 5 s without a heartbeat the link thread stopped and the operator had to
find the Connect button again, while the aircraft kept flying. A fade behind a
hill or a turn that puts the antenna edge-on costs that much routinely. Fixed:
an established link is re-dialled with backoff (1/2/5/10 s) until it returns or
the operator stops it. The GUI shows "Reconnecting", keeps the session, and
blanks the instruments so stale numbers are never read as live. A *first*
connect that fails is still reported and left alone — that is usually a wrong
address, and retrying forever would hide the mistake. Switchable via
`AUTO_RECONNECT` in `mavlink_thread.py`.

**3. Takeoff sent a command the vehicle rejects.** *Serious.*
It warned that the vehicle was not in GUIDED, then sent `NAV_TAKEOFF` anyway.
ArduPlane rejects that outside GUIDED, leaving an armed aircraft on the pad.
Fixed: it switches to GUIDED first, as right-click Go-to already did.

**4. The theme toggle claimed the link was lost.** *Serious.*
The rebuilt status bar hardcoded "Disconnected", so every day/night change told
a connected operator their link was gone — and invited them to press a button
labelled "Disconnect" to fix it. Fixed: the bar reports the real link state.

### Open — reported, not changed

| Finding | Why it was left |
| --- | --- |
| **Map marker shows no stale cue during a dropout.** Instruments blank, the map does not: the marker sat still for 39 s while the aircraft flew the rest of its mission, then jumped home. | Display decision |
| **Plan screen cannot express a VTOL takeoff/land item.** Missions store lat/lon/alt only and upload as `NAV_WAYPOINT`, so a plan saved from this GCS has no takeoff item and AUTO from the ground does nothing on a quadplane. `mission_upload` already accepts a per-item command — the gap is the Plan UI. | Needs a UI decision |
| **Marker heading is unreadable at 44 px.** Confirmed in flight: the traced SVG is a grey blob, nose and tail alike. Needs a nose cue, not more pixels. | Artwork decision |
| **Theme toggle discards the flight path** (39 polyline points → 4). | Small fix, same area as #4 |
| **Bridge rx loop busy-spins on a dead TCP socket** — 787k "EOF on TCP socket" lines in ~20 s, i.e. a pegged CPU exactly when the link is worst. Bounded by the new reconnect, but recurs on every drop. | Bridge change, not requested |
| **`GCS_Project/Mission Planner/`** is a committed copy of an MP user-data folder including a half-finished SITL download (12 MB, no `ArduPlane.exe`). Not a usable local SITL. | Someone added it deliberately |

---

## 4. Verification of the fixes

Each fix was re-tested on live SITL, and then all four were flown together
through a **mid-mission link cut**. Killing SITL would not have been a fair
test — the aircraft stops flying too — so `tools/flaky_link.py` relays TCP
between the GCS and SITL and can be cut on a timer while the vehicle keeps
flying.

```
t+120s  AUTO   alt 49.7   veh=(33.679482,72.953721)  hdg 90    trk 339
t+123s  AUTO   alt 49.7   last live sample
t+129s  ----   instruments blanked, session kept, GCS retrying
  ...   25 s cut
t+165s  QRTL   alt 54.8   veh=(33.675001,72.950073)  hdg 269   trk 365
t+384s  QRTL   alt 0.0    disarmed
```

At `t+165s` the link returned and the aircraft was **already home in QRTL** — it
had finished the mission while the GCS could not see it — and the GCS
re-acquired it there with no operator action. Before the change that session
would have been dead at `t+128s`.

Also confirmed in the same run: the arm dialog reported the missing battery
telemetry instead of claiming all checks passed, and takeoff worked straight
from FBWA with no mode button pressed.

A 25 s cut cost **39 s** of blind time: 5 s to notice the silence plus the
backoff ladder, so reconnection lands up to ~10 s after the radio returns.
Tunable via `RECONNECT_BACKOFF_S`.

**Regression:** the button audit was re-run after the fixes — 32 buttons, 0
exceptions, with Takeoff now logging "Takeoff command accepted" where the
pre-fix run logged "Takeoff command rejected (MAV_RESULT_FAILED)".

---

## 5. What was NOT tested

These gaps matter more for hardware readiness than any single defect above:

- **Serial and radio links entirely.** Everything ran over TCP/UDP loopback. Baud
  rates, real dropouts, partial packets, USB unplug — untested.
- **Parameter writes.** 1546 parameters were read; the write-with-readback path
  was not exercised.
- **Failsafes**, real RTL behaviour, geofence and rally uploads.
- **Camera and video** — OpenCV is not installed in the test container.
- **Long-duration stability** and flight log writing.
- Conditions were ideal throughout: RTK-fixed GPS, healthy EKF, zero packet loss.

---

## 6. Commits

| Commit | Subject |
| --- | --- |
| `ec9d1e7` | `tools/vtol_sim.py` + `tools/map_marker_flight_check.py`; marker flown end to end |
| `c04253c` | Cover both Mission Planner topologies in the sim and the marker check |
| `f072a3f` | Fly a real mission on real ArduPlane SITL through the app's own controls |
| `5ed25c8` | Add a button audit that clicks every control and reports what breaks |
| `cd40b3c` | **Survive a dropped link, and stop passing pre-arm checks that never ran** |
| `4ead591` | Add a cuttable link relay, and fly the fixes through a real dropout |
| plus 4 | `temp/progress.md` log entries |

Application code changed in one commit only (`cd40b3c`): `gcs_frontend_pyqt6.py`
(+85/-…) and `mavlink_thread.py` (+60/-…).

### Tools added

| Tool | Purpose |
| --- | --- |
| `tools/vtol_sim.py` | Scripted MAVLink quadplane; no Mission Planner or ArduPilot build needed |
| `tools/mission_flight_check.py` | Flies a plan on real SITL through the app's controls |
| `tools/map_marker_flight_check.py` | Samples the marker out of the live map page |
| `tools/button_audit.py` | Clicks every button, reports what breaks |
| `tools/flaky_link.py` | Cuttable TCP relay — tests link loss without stopping the vehicle |
| `tools/plans/taxila_circuit.json` | A valid 4-waypoint plan inside the offline tile coverage |

`docs/development/testing-with-sitl.md` documents how to fetch and run real
ArduPlane SITL on Linux and how to drive each tool.

---

## 7. Recommended next steps

1. Fix the remaining small items: stale-marker cue during a dropout, flight path
   preserved across a theme rebuild, and the rx busy-spin.
2. Decide on the Plan screen's mission commands — without a takeoff item, plans
   made in this GCS cannot be flown in AUTO on a quadplane.
3. Give the map marker a readable heading cue.
4. Before hardware: test over a real serial radio, and exercise parameter writes
   and failsafes. Those are the largest untested surfaces.
