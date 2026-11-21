# Testing with SITL

[← Documentation home](../Home.md) · [Development](../Home.md#development)

You can develop and test the whole GCS against a **simulated vehicle** (SITL —
Software-In-The-Loop) with no hardware. There are two ways to get SITL:

1. **Mission Planner's built-in simulator** (easiest on Windows).
2. **ArduPilot SITL** built from source (Linux / macOS) — see the
   [ArduPilot SITL docs](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html).

> ⚠️ The end-to-end flight test commands a real takeoff. **Never run it against a real
> vehicle.**

---

## Option A — Mission Planner SITL (desktop GUI)

1. Mission Planner → **SIMULATION** → pick a vehicle; keep the
   `ArduCopter.exe` / `ArduPlane.exe` window open.
2. Run the GCS: `python run.py`.
3. **Connect** → **Network (TCP)** → `127.0.0.1` port **`5762`**.

See [Connections](../user-guide/connections.md).

---

## Option B — ArduPilot SITL + the backend service

This mirrors the packaged topology. Full steps are in
[`GCS/Backend_execution_commands.md`](../../GCS/Backend_execution_commands.md); the
short version:

**Terminal 1 — the simulated drone**

```bash
cd ~/ardupilot
./build/sitl/bin/arducopter --model quad --speedup 4 \
    --home 33.6844,73.0479,500,0 --serial0 tcp:0
```

**Terminal 2 — the backend against SITL**

```bash
cd GCS
GCS_CONNECTION="tcp:127.0.0.1:5760" python3 -m uvicorn \
    GCS_backend_service:app --host 127.0.0.1 --port 8000
```

**Terminal 3 — connect and verify**

```bash
curl -X POST http://localhost:8000/connect -H 'Content-Type: application/json' -d '{}'
curl http://localhost:8000/status
```

Expect `{"connected":true,...}` and a status with a position fix, a mode, and
`"link_alive":true`. If you see "No heartbeat", SITL is still booting — wait ~20 s and
retry.

---

## Option C — the scripted VTOL simulator (no ArduPilot build)

[`tools/vtol_sim.py`](../../tools/vtol_sim.py) is a ~200-line MAVLink QuadPlane that
needs nothing but `pymavlink`. It listens where SITL does — TCP `127.0.0.1:5762` —
and flies a fixed sortie out of the Taxila map area: vertical take-off, transition to
fixed wing, a circuit through all four quadrants of heading, transition back, QLAND.
It models kinematics, not aerodynamics, so use real SITL for anything about vehicle
*behaviour*; this is for checking that the **GCS** displays a flight correctly.

```bash
python tools/vtol_sim.py     # then Connect: Network (TCP) 127.0.0.1 : 5762
```

### Checking the map marker against it

[`tools/map_marker_flight_check.py`](../../tools/map_marker_flight_check.py) runs the
real GUI against that simulator and, every 3 s, reads the marker's state **out of the
live Leaflet page** — position, the `.drone-rot` rotation, whether `assets/vtol.svg`
actually loaded, and the track length — rather than trusting the Python side. It
screenshots the display and opens the Plan window part-way through so the second map
is covered too.

```bash
python tools/vtol_sim.py &
python tools/map_marker_flight_check.py          # OUT_DIR=... RUN_MS=...
# headless: xvfb-run -a -s "-screen 0 1920x1200x24" python tools/map_marker_flight_check.py
```

---

## Option C2 — several copters for the Swarm window (Windows or Linux)

`python tools/run_swarm_sitl.py` (or double-click `SWARM_SITL.bat` on Windows)
starts N simulated copters (default 3) and joins them onto one UDP port (14550)
for the Swarm window. It finds or downloads the simulator itself. See
[Swarm → Try it on your PC](../user-guide/swarm.md#try-it-on-your-pc-with-simulated-drones).

## Option D — real ArduPlane SITL on Linux, no build

Mission Planner's SIMULATION button runs a prebuilt ArduPlane; the same builds
exist for Linux, so you can fly the genuine firmware without Mission Planner and
without compiling ArduPilot:

```bash
curl -o arduplane https://firmware.ardupilot.org/Plane/stable/SITL_x86_64_linux_gnu/arduplane
curl -O https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/default_params/quadplane.parm
printf 'Q_GUIDED_MODE 1\nQ_RTL_MODE 1\n' >> quadplane.parm   # VTOL guided takeoff + VTOL RTL
chmod +x arduplane
./arduplane --model quadplane --home 33.675,72.95,520,0 \
    --defaults quadplane.parm --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2
```

SERIAL2 binds TCP **5762** — the same port Mission Planner's SITL exposes, so
the GCS's Connect defaults reach it unchanged.

[`tools/mission_flight_check.py`](../../tools/mission_flight_check.py) then flies
a plan against it through the app's own controls — Load Mission, Write, Read
back, GUIDED, Arm, Takeoff, AUTO, QRTL — answering the confirmation dialogs and
sampling the map marker against the vehicle's reported position throughout:

```bash
xvfb-run -a -s "-screen 0 1920x1200x24" python tools/mission_flight_check.py
```

[`tools/plans/taxila_circuit.json`](../../tools/plans/taxila_circuit.json) is a
valid 4-waypoint box at 50 m inside the offline tile coverage, in the Plan
screen's own mission format.

> **Ordering matters on a QuadPlane.** A *GUIDED* takeoff must be sent in
> GUIDED — ArduPlane rejects `NAV_TAKEOFF` in FBWA, and the app only *warns*
> about the mode rather than switching it. A plan that carries its own takeoff
> item needs none of that: set row 1's Command to `VTOL_TAKEOFF` in the Plan
> screen, then arm in AUTO and the mission lifts off by itself.

### Proving a takeoff waypoint is flown, not skipped

A takeoff item has no position — ArduPilot uses only its altitude — so a plan
whose waypoint 1 is a takeoff would climb at home and fly straight to
waypoint 2 unless the GCS adds the missing leg (see
[`expand_takeoff_legs`](../reference/mavlink-bridge-api.md#missions)).
[`tools/takeoff_leg_flight.py`](../../tools/takeoff_leg_flight.py) flies that
on the real firmware, twice, and measures how close the aircraft came to each
planned waypoint:

```bash
# fresh SITL for each run, or run 2 starts wherever run 1 landed
python tools/takeoff_leg_flight.py fixed  out/     # engine as shipped
python tools/takeoff_leg_flight.py prefix out/     # expansion disabled
```

Position comes from a second MAVLink link (SERIAL1, tcp 5761) that never
touches the GCS. On the Taxila circuit the difference is unambiguous: with the
expansion disabled the aircraft's closest approach to waypoint 1 is ~342 m;
with the engine as shipped it is ~37 m, which is ArduPlane cutting the corner
at `WP_RADIUS`. Each run writes a `flight_<mode>.json` with the full track.

The bench equivalents, needing no SITL at all, are
[`tools/takeoff_leg_check.py`](../../tools/takeoff_leg_check.py) and
[`tools/mission_length_check.py`](../../tools/mission_length_check.py) — the latter
checks the Plan screen's distance arithmetic against a second derivation (the spherical
law of cosines) rather than against numbers the same code produced earlier.

### The whole Plan screen, then a flight

[`tools/plan_screen_acceptance.py`](../../tools/plan_screen_acceptance.py) is the
end-to-end one: it drives the home row and the bottom mission list (collapse and
drag-to-resize, both with real X11 mouse events via `xdotool`), the floating **+**, a
drag reorder, the takeoff command, the P1–P4 columns, the altitude labelling, Write and
Read — then arms in AUTO through the app's own controls and checks the vehicle flew to
every item.

Everything a widget's own mouse handlers implement is driven with the real pointer, not
with `QTest` or `QWidget.click()`: `PanelHandle` tells a click from a resize drag inside
`mousePressEvent`/`mouseReleaseEvent`, which `click()` never runs, and `QDrag.exec()`
grabs the pointer so synthetic drag events never arrive at all.

```bash
sudo apt-get install xdotool
xvfb-run -a -s "-screen 0 1920x1200x24" python tools/plan_screen_acceptance.py
```

It writes `acceptance.json` (results, run log, the mission as read back, closest
approach per item, full track) and a screenshot per phase. Start a fresh SITL first.

---


### Both interfaces, full sortie

[`tools/sitl_interface_flight.py`](../../tools/sitl_interface_flight.py) flies a
complete sortie through the VTOL (`VEHICLE=vtol`, ArduPlane `--model quadplane`)
or Copter (`VEHICLE=copter`, ArduCopter `--model quad`) interface and checks
each step against an observer link on TCP 5761. The latest results are in
[SITL flight report](sitl-flight-report.md).

### Copter interface, every control

[`tools/copter_function_test.py`](../../tools/copter_function_test.py) exercises
every Copter mode, action and safeguard on ArduCopter SITL. Results:
[Copter functional test](copter-function-test.md).

## End-to-end flight test

[`GCS/test_flight.py`](../../GCS/test_flight.py) is a full regression that drives
connect → position fix → parameter read/verified-write → GUIDED → arm → takeoff →
precision goto → mission upload/verified-download → AUTO → RTL → landing:

```bash
cd GCS
python3 test_flight.py
```

A healthy run ends with all steps passing. A failed "position fix" step usually means
the simulated GPS needed longer to converge — just rerun.

---

## Fail-safe flight test

[`tools/failsafe_sitl_flight.py`](../../tools/failsafe_sitl_flight.py) flies real
ArduPlane QuadPlane SITL out of Taxila, about 1.5 km north-east. It sets a fail-safe
through **Settings → Fail Safe** in the real GCS window, injects that failure, and
checks that the aircraft switches to RTL by itself and comes home. An observer on
SERIAL0 (tcp:5760) gives ground truth; the GCS uses SERIAL1 (tcp:5762).

| `SCENARIO` | Page sets | Failure injected |
| --- | --- | --- |
| `battery` | Low Battery 11.0 V, Low Timer 5 s, action RTL | `SIM_BATT_VOLTAGE` 10.5 |
| `radio` | Radio Enabled, FS Pwm 950, FailSafe Long | `SIM_RC_FAIL` 1 (receiver silent) |
| `gcs` | GCS FailSafe, FailSafe Long | the GCS disconnects |

Start a fresh SITL for each scenario. It needs a battery monitor: put `BATT_MONITOR 4`
in `failsafe_test.parm`.

```bash
./arduplane -w --model quadplane --home 33.675,72.95,520,0 \
    --defaults quadplane.parm,failsafe_test.parm --serial0 tcp:0 --serial1 tcp:2
SCENARIO=gcs python tools/failsafe_sitl_flight.py
```

It needs an X display with a window manager, and `xdotool`. Screenshots and
`report.json` (the checks, the vehicle's messages and the flown track) go to `$OUT_DIR`.

---

## Full production topology

[`GCS/GCS_launcher.py`](../../GCS/GCS_launcher.py) can bring up the whole stack (router
+ backend) and health-check it, then let a real Mission Planner join in parallel on a
spare seat (e.g. `udp:127.0.0.1:14550`). Again see
[`Backend_execution_commands.md`](../../GCS/Backend_execution_commands.md) for the
exact commands and the teardown check.

---

Related: [Connections](../user-guide/connections.md) · [Backend guide](../backend.md) ·
[Build & packaging](build-and-packaging.md)
