# SITL flight test: VTOL and Copter interfaces (2026-11-17)

[← Testing with SITL](testing-with-sitl.md)

Each airframe flew a complete sortie **twice** on real ArduPilot **V4.7.2 (fb773567)** SITL
(the prebuilt x86_64 binaries), driven through the GCS's own controls by
[`tools/sitl_interface_flight.py`](../../tools/sitl_interface_flight.py). A
second MAVLink link (TCP 5761), which the GCS never used, recorded what the
vehicle actually did. Flight 1 ran on GCS `67d1dcf`, and flight 2 on
`2432366` (which adds the battery-cell fix). The driver was `59fcbf7` both
times. The table shows flight 1; the repeat table below compares both
flights.

| | VTOL (ArduPlane `--model quadplane`) | Copter (ArduCopter `--model quad`) |
| --- | --- | --- |
| Checks | **27 / 27 passed** | **32 / 32 passed** |
| Auto-detected interface | VTOL (MAV_TYPE fixed wing, sysid 1) | Copter (quadrotor, sysid 1) |
| Preview lock (other interface) | GUIDED=4, LAND=9, STABILIZE=0, Arm, Takeoff tried; vehicle unchanged | QLAND=20, QHOVER=18, QLOITER=19, Arm, Takeoff tried; vehicle unchanged |
| Mission write / read-back | 4 / 4 identical | 4 / 4 identical |
| Takeoff | 40 m (VTOL) in 16 s | 25 m in 13 s |
| Go-to closest approach | 2.0 m (transition, fixed-wing leg, VTOL hover) | 0.1 m |
| Hold | QLoiter: 0.6 m drift, 0.0 m altitude change | Loiter and Brake: 0.0 m drift, 0.0 m altitude change |
| AUTO mission | 4 / 4 waypoints, 64 s, fixed-wing | 4 / 4 waypoints, 81 s |
| Return + land | QRTL action: 0.1 m from home, disarmed | RTL action: 0.0 m from home, disarmed |
| GCS altitude vs vehicle | 0.03 m median, 0.31 m max | 0.01 m median, 0.25 m max |
| GCS mode vs vehicle | 100 % of 205 samples | 100 % of 239 samples |

## Repeat flights

| | VTOL flight 1 | VTOL flight 2 | Copter flight 1 | Copter flight 2 |
| --- | --- | --- | --- | --- |
| Checks passed | 27/27 | 27/27 | 32/32 | 32/32 |
| Arm attempts | 1 | 1 | 2 | 2 |
| Takeoff climb | 16 s | 16 s | 13 s | 13 s |
| Go-to closest approach | 2.0 m | 2.6 m | 0.1 m | 0.2 m |
| AUTO mission time | 64 s | 64 s | 81 s | 81 s |
| Touchdown from home | 0.1 m | 0.0 m | 0.0 m | 0.0 m |
| Total sortie | 205 s | 205 s | 240 s | 238 s |
| Altitude error, median / max | 0.03 / 0.31 m | 0.04 / 0.44 m | 0.01 / 0.25 m | 0.01 / 0.33 m |
| Mode agreement | 100 % | 100 % | 100 % | 100 % |

No command from the non-matching interface reached either vehicle in any of
the four flights.

## Findings

- **Test rig, resolved.** On the first Copter run the GCS's Loiter command was
  correct (dataflash `MODE 5`, reason GCS command). Loiter is pilot-assisted,
  and with no RC transmitter SITL's throttle stick sits at minimum, so the
  copter descended and disarmed. AUTO was then refused ("Missing Takeoff
  Cmd"). The driver now feeds SITL's RC input with the throttle centred once
  airborne, and checks altitude in every hold. On a real aircraft, Loiter /
  QLoiter / AltHold / PosHold need the RC transmitter in hand.
- **VTOL mission end.** ArduPlane switched itself to RTL at the last waypoint
  (reason 8, mission end). The GCS's QRTL button then took it to QRTL
  (reason 2, GCS command) and it landed vertically at home.
- **Copter first arm refused** ("Need Position Estimate") while the EKF settled.
  The GCS warned first in its pre-arm dialog and showed the rejection. The
  second attempt armed.
- **Fixed:** the top-strip Battery cell printed `-- %` when the vehicle has no
  battery monitor. It now prints `--`, confirmed in every flight-2 sample.

## Not covered

This test used SITL, not hardware: no wind, ideal GPS, two runs per airframe.
It did not cover:

- the Plan screen's commands checked per airframe;
- a Copter fail-safe page;
- a manual VTOL transition command;
- link-loss reconnects in flight. `tools/vehicle_selector_check.py` covers the
  selector's reconnect logic.

## Reproduce

```bash
./arduplane -w --model quadplane --home 33.675,72.95,520,0 --defaults quadplane.parm \
    --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2 &
QT_QPA_PLATFORM=offscreen VEHICLE=vtol python tools/sitl_interface_flight.py
```

```bash
./arducopter -w --model quad --home 33.675,72.95,520,0 --defaults copter.parm \
    --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2 &
QT_QPA_PLATFORM=offscreen VEHICLE=copter python tools/sitl_interface_flight.py
```

`quadplane.parm` is ArduPilot's default with `Q_GUIDED_MODE 1` and
`Q_RTL_MODE 1` appended, as in [Testing with SITL](testing-with-sitl.md#option-d--real-arduplane-sitl-on-linux-no-build).
