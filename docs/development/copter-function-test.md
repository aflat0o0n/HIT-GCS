# Copter interface: functional test on SITL (2026-11-18)

[← Testing with SITL](testing-with-sitl.md)

[`tools/copter_function_test.py`](../../tools/copter_function_test.py) exercises
every Copter control and safeguard in the GCS on ArduCopter **V4.7.2
(fb773567)** SITL (`--model quad`). It checks each result on a second MAVLink
link (TCP 5761) that the GCS never uses. **Final run: 57 / 57 checks passed**
in one 5.8-minute session: three arm cycles and two flights.

| Area | Checks | What was proven |
| --- | --- | --- |
| A. Link and telemetry | 11 | Copter detected and Copter interface opened automatically. Battery, volts, sats, HDOP, position and mode match the vehicle. A forced link drop re-dials by itself and keeps a manual selection. |
| B. Interface lock | 4 | From a VTOL preview, all 9 VTOL modes plus Arm, Takeoff and Go-to were tried through the GUI and the worker queue: the vehicle was untouched, and each attempt was logged. |
| C. Ground guards | 5 | Go-to while disarmed, Takeoff to 0 / 150 / "abc" m, and Disarm while disarmed send nothing. |
| D. Parameters | 6 | 1369 parameters read. `WP_SPD` written 10 → 12, verified, and restored. A write to a missing parameter is reported as failed. The ArduPlane Fail Safe page refuses to write to a copter. |
| E. Mission and home | 7 | Write, Read back, Clear on Vehicle, re-Write. Set Home moved home 50.0 m north and back. |
| F. Arm / Disarm | 4 | Guided, Arm from the header, Disarm from the header on the ground. |
| G. Modes in flight | 14 | Takeoff, AltHold, Loiter, PosHold, Stabilize (all held altitude within 0.7 m), Brake, Go-to (2.3 m), Auto (4/4 waypoints), Smart RTL (retraces the path), Land where pressed (0.2 m), re-takeoff, RTL home (0.3 m). |
| H. Telemetry fidelity | 6 | Median error: altitude 0.01 m, position 0.03 m, heading 0.4°, vertical speed 0.0 m/s. Mode 100 %, throttle 98.8 %. |

## Findings

- **Fixed (`e5987a2`):** the Set Home confirmation said "520.09 m above home"
  for what is the altitude above sea level. It now says "m above sea level
  (AMSL)". The value sent was always correct.
- **ArduCopter 4.7 renamed `WPNAV_SPEED` to `WP_SPD`** (m/s). The GCS reports a
  write to the old name as failed and leaves it unsaved.
- **Smart RTL retraces the path backwards.** From the box's last waypoint its
  first leg is away from home, back toward waypoint 3.
- **AltHold / Loiter / PosHold / Stabilize take the RC throttle stick.** The
  test feeds SITL a simulated transmitter with the stick centred. Without RC,
  hold with Brake or Guided.

Not covered: real fail-safe triggers, serial/UDP links, camera and gimbal,
wind and GPS errors.

```bash
./arducopter -w --model quad --home 33.675,72.95,520,0 --defaults copter.parm \
    --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2 &
QT_QPA_PLATFORM=offscreen python tools/copter_function_test.py
```
