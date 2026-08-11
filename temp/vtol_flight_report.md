# Does the VTOL fly correctly? — full-plan flight report

**Branch:** `claude/vtol-flight-analysis-ywze75`
**Question asked:** analyse the repo, fly the complete plan, report every step,
and report any issue.

**Short answer: yes — the aircraft flies the complete plan correctly, and the
GCS commands and displays it correctly. But for the whole of the first sortie
the operator's primary Lat / Lon / Altitude readout was clipped and showing a
latitude a whole degree wrong. That is now fixed and re-flown.**

---

## 1. How this was flown

Vehicle side is the **genuine ArduPlane firmware** (the same build Mission
Planner's SIMULATION button runs), configured as a QuadPlane, homed at Taxila
`33.675, 72.95`, SERIAL2 on **TCP 5762** — the port the GCS's Connect defaults
already point at.

```
./arduplane --model quadplane --home 33.675,72.95,520,0 \
    --defaults quadplane.parm --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2
```

The GCS ran unmodified and headless under Xvfb, driven by pressing its **real
controls** and answering its **real confirmation dialogs**.

The plan flown is the repo's own `tools/plans/taxila_circuit.json` — four
waypoints at 50 m forming a ~500 m box inside the offline tile coverage.

Two things this run does that the previous one did not:

- It **flies the plan to the end** instead of forcing QRTL on a wall-clock
  timer. It advances through the waypoint list by watching where the aircraft
  actually is, then lands and waits for disarm.
- It takes ground truth from a **second MAVLink connection on SITL SERIAL1
  (TCP 5761) that never touches the GCS**. So "the GCS says it flew the
  mission" and "the vehicle flew the mission" stay two independent statements.
  Everything in §3 is the vehicle's own account.

Tool: [`tools/vtol_full_flight.py`](../tools/vtol_full_flight.py). 19
screenshots and a JSON of every sample per run.

> One measurement trap worth recording: the observer link only gets
> `GLOBAL_POSITION_INT` at the default **1 Hz**, while the GCS asks for 10 Hz.
> Comparing the two raw made the GCS look ~22 m behind the aircraft in cruise.
> It is not — the *observer* was the stale one. Matching the GCS's position
> against the ground-truth track by position rather than by timestamp puts the
> GCS's lag at **0.00 s**.

---

## 2. Every step, as flown

Times are seconds from application start, second (verification) run.

| t | Step | Result |
| --- | --- | --- |
| 8 s | **Connect** — Network (TCP) 127.0.0.1:5762 | Connected; home received from vehicle |
| 22 s | **Plan** window opened | Empty plan map |
| 27 s | **Load Mission** ← `taxila_circuit.json` | "Loaded 4 waypoint(s) from file" |
| 32 s | **Write** → confirmed "Write 4 waypoint(s) to the vehicle?" | "Mission upload successful (4 waypoints)" |
| 46 s | **Read** back from the vehicle | 4/4 waypoints, **exact match** to the file |
| 60 s | **Arm** → dialog warned "No battery level received yet", confirmed | Vehicle ARMED |
| 70 s | **Takeoff** to 50 m → dialog: "Vehicle is in FBWA mode… will switch it to GUIDED" | Mode → GUIDED, takeoff accepted, VTOL climb |
| 90 s | **AUTO** once the climb passed 45 m | Mission started, transition to fixed wing |
| 110 s | **Waypoint 1** reached | alt 49.7 m |
| 127 s | **Waypoint 2** reached | alt 49.9 m |
| 145 s | **Waypoint 3** reached | alt 49.7 m |
| 159 s | **Waypoint 4** reached — plan complete | alt 49.3 m |
| 159 s | Vehicle ended the mission **itself** → RTL → QRTL | VTOL return and descent |
| 219 s | **Touchdown and disarm** at home | mode QRTL, alt 0.0 m |

Total: **3 min 39 s** from connect to disarm, all four legs flown.

---

## 3. What the vehicle itself reported

Straight off the independent link — this is the aircraft's account, not the
GCS's:

```
 60.8s  Throttle armed
 70.8s  mode GUIDED    VTOL Position1 / position2 started   (vertical climb)
 90.1s  mode AUTO      Mission: 1 WP
 90.1s  Transition started airspeed 0.7
 94.5s  Transition airspeed reached 18.2
 99.5s  Transition done                                     (now fixed wing)
108.8s  Reached waypoint #1 dist 87m   -> Mission: 2 WP
126.5s  Reached waypoint #2 dist 85m   -> Mission: 3 WP
144.1s  Reached waypoint #3 dist 88m   -> Mission: 4 WP
158.0s  Reached waypoint #4 dist 85m
158.0s  Mission complete, changing mode to RTL
159.0s  mode QRTL      VTOL airbrake -> position1 -> position2
174.7s  Land descend started
200.7s  Land final started
212.3s  SIM Hit ground at 0.4986 m/s
218.4s  Land complete / Throttle disarmed
```

A complete, correct QuadPlane sortie: vertical take-off, transition, four
fixed-wing legs, transition back, vertical landing at 0.5 m/s, disarm.

---

## 4. Did the GCS display it correctly?

| Check | Result |
| --- | --- |
| GCS flight mode vs vehicle flight mode | **71 / 71 samples matched** |
| Map marker position vs the app's position | max difference **0.00 m** over 71 samples |
| App position vs vehicle ground truth (cruise, ~26 m/s) | lag **0.00 s** |
| Map marker redraw rate | **9.0 – 10.0 Hz**, sustained |
| `assets/vtol.svg` loaded on the map | yes, every sample |
| Flight path polyline | grew to **851** points, drew the flown track |
| Mission waypoints drawn on the Data map | 4, after Write |
| Mission read back from the vehicle | 4/4, exact |
| Parameters (regression) | **1546 / 1546** read |
| Button audit (regression) | **32 buttons, 0 exceptions** |

The command path and the position path are sound. The problem was in what the
numbers *looked like*.

---

## 5. Issues

### 5.1 Fixed — the map telemetry readout clipped every number it showed

**Severity: high.** Present for the entire first sortie.

The Lat / Lon / Alt / Battery strip along the bottom of the map, and the
HDOP / Sat box beside it, size themselves to their contents — but the only
thing that ever ran that layout was `MapOverlayContainer._apply()`, on a
**resize**. So they were sized while every value was still the `--`
placeholder, and nothing re-sized them when real telemetry arrived.

Measured on the live application:

```
box laid out at 300 px   live values need 439 px
Latitude   '33.679483'          have  55px  need  76px   <-- CLIPPED
Longitude  '72.954561'          have  55px  need  76px   <-- CLIPPED
Altitude   '49.8 m  (570 AMSL)' have  55px  need 152px   <-- CLIPPED
```

What the operator actually read in flight, versus the truth:

| Field | Displayed | Actual |
| --- | --- | --- |
| LATITUDE | `3.67948` | 33.67948 |
| LONGITUDE | `2.95456` | 72.95456 |
| ALTITUDE | `\| (570` | 49.9 m (570 AMSL) |
| HDOP label | `HDO` | HDOP |

The latitude is not merely truncated — it reads as a **different place on
Earth, a whole degree out**, with nothing on screen to say a digit was cut.
Altitude, the number that matters most on a VTOL descent, was unreadable. Only
resizing the window ever corrected it.

![before and after](readout_before_after.png)

*Top: the readout during the first flight, at waypoint 2. Bottom: the same
moment of the same mission after the fix.*

**Fix:** `set_value()` now re-fits the box when the new text needs more room
than it has. The re-fit is deferred one turn of the event loop — at `setText`
time Qt has only *queued* the layout request, so the box's size hint (and, in
the grid box, its cells') is still the pre-`setText` one and adjusting
immediately just re-applies the width being grown past. Boxes only ever grow,
so the readout does not twitch and re-centre under the operator's eye in
flight.

Re-flown end to end: every value legible for the whole sortie, no resize.

### 5.2 Fixed — the Plan screen's Home fields hid the leading digit

**Severity: medium.** Same class of defect from the other direction.

`setText` leaves the cursor at the end of a `QLineEdit`, so a coordinate wider
than the field scrolls its **first** characters out of sight. Home
`33.6749999 / 72.9500002` displayed as `3.6749999 / 2.9500002`. These fields
are editable and feed **Set on Vehicle**.

**Fix:** cursor to position 0 after populating, and the coordinate fields
widened to fit seven decimals — the width taken back off the altitude field so
the row still fits its 320 px panel.

### 5.3 Open — a plan made in this GCS still cannot be flown from the ground

Unchanged from the previous report, and confirmed again here. The Plan screen
stores lat/lon/alt only and uploads **every** item as `NAV_WAYPOINT`
(`mavlink_bridge.py:723` already accepts a per-item command — the gap is the
Plan UI). So:

- There is no `VTOL_TAKEOFF` item. AUTO from the ground leaves a QuadPlane
  sitting on the pad. This flight only worked because the operator flow takes
  off manually first and *then* switches to AUTO.
- There is no `VTOL_LAND` item. The landing here came from ArduPlane's own
  end-of-mission behaviour (RTL) combined with `Q_RTL_MODE 1` turning that into
  a VTOL descent. **On a vehicle without `Q_RTL_MODE 1` set, the same plan ends
  in a fixed-wing RTL loiter, not a landing.** The plan does not land the
  aircraft; the vehicle's parameters do.

This is the largest remaining functional gap for VTOL mission planning.

### 5.4 Open — the map marker's heading is still unreadable

Confirmed again in flight at 44 px: the traced SVG reads as a grey blob, nose
and tail alike, so heading cannot be told from the marker alone
(`gcs_frontend_pyqt6.py:189`). Needs a nose cue or a heading tick, not more
pixels.

### 5.5 Open — carried forward, not re-tested in this run

- Map marker shows **no stale cue during a link dropout** while the
  instruments blank.
- The **Day/Night toggle discards the flight path** (39 polyline points → 4).
  Also observed here during the theme rebuild: `Uncaught ReferenceError:
  getGotoRequest is not defined` and `activeLayer is not defined` — the Python
  pollers keep firing at the map page while it is being replaced.
- Bridge rx loop **busy-spins on a dead TCP socket**.
- `GCS_Project/Mission Planner/` is a committed 12 MB copy of an MP user-data
  folder with a half-finished SITL download and no `ArduPlane.exe`.

### 5.6 Observations, not defects

- **Waypoints are "reached" at 85–88 m.** That is ArduPilot's `WP_RADIUS`, so
  the aircraft cuts each corner of the box by ~87 m. Correct behaviour, but it
  means this GCS's plans will not fly a tight box for survey work without
  `WP_RADIUS` being lowered on the vehicle.
- **Battery reads `-- %` throughout, and the pre-arm dialog warned "No battery
  level received yet".** That is the *simulator*: SITL reports
  `battery_remaining = -1`, `voltage_battery = 0`, because `BATT_MONITOR` is
  not set in `quadplane.parm`. The GCS behaved correctly — it warned rather
  than passing a check it could not run, which is the earlier pre-arm fix
  working as intended. It does mean the battery threshold path stayed
  untested.
- Takeoff correctly switched FBWA → GUIDED itself before commanding the climb.

---

## 6. What was not tested

- **Serial and radio links entirely** — everything ran over TCP loopback.
- **Parameter writes** — 1546 were read; the write-with-readback path was not
  exercised.
- **Failsafes**, geofence and rally uploads, battery thresholds.
- **Camera and video** — OpenCV is not installed in the test container.
- Conditions were ideal throughout: RTK-fixed GPS, 10 satellites, HDOP 1.2,
  healthy EKF, zero packet loss.
