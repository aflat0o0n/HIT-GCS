# Swarm flight over ESP-NOW (two drones, SITL)

[← Documentation home](../Home.md) · [Swarm user guide](../user-guide/swarm.md) ·
[Full report (HTML)](../reports/swarm-esp-now-flight-report.html)

**Date:** 2026-11-20 · **Branch:** `dev+copter` · **Script:**
[`tools/swarm_mission_flight.py`](../../tools/swarm_mission_flight.py) ·
**Result: 21/21 checks passed**, 195 s.

## Setup

The link layout from the ESP-NOW discussion: one ESP32 at the ground station on
USB, and one ESP32 on each drone's TELEM port.

- Two ArduCopter SITL quads, system IDs 1 and 2, homes 20 m apart.
- The three ESP32 boards are a software model (`EspNowLink` in the script). The GCS sees
  **one serial port** (a pseudo-terminal) carrying both drones. Whole MAVLink
  messages are packed into packets of at most **250 bytes**, with longer ones
  split. **2 %** of packets are lost at random in each direction. Drone to
  ground is unicast; ground to drones is broadcast, with independent loss per
  drone. The model can also cut one drone off, as if it were out of range.
- A referee link per drone (SITL SERIAL1), never used by the GCS, records the
  track and judges every check.
- The Swarm window cannot upload missions yet, so each drone's box mission
  (takeoff and 5 waypoints) was loaded over the referee link before the
  flight.

## Flight (all from the Swarm window)

| Step | What happened |
| --- | --- |
| 1. Connect | One Serial link on the ground ESP's port. Both drones joined within 1 s, Copter, LIVE. |
| 2. Readiness | It found GCS 254 not heard, the GCS fail-safe off, and equal RTL altitudes on both drones. **Apply fail-safe** and **Write RTL altitudes** (30 / 35 m) fixed all of it, and the re-check was OK. |
| 3. Guided, Arm, Takeoff | The first Arm was refused, "Need Position Estimate" (EKF still settling), and the second click armed both. The first Takeoff to drone 1 was lost; the second click worked. The drones reached 20 m and 25 m. |
| 4. Auto | Both drones flew their own box missions at the same time. |
| 5. Hold drone 2 | Drone 2 went to BRAKE and stopped while drone 1 stayed in AUTO. Auto again resumed drone 2 at the same waypoint. |
| 6. Missions done | All 12 waypoints were reached. There was no separation alarm. The closest approach was 20.3 m. |
| 7. Drone 2 out of range | The GCS showed drone 2 LOST after 5 s and raised the alarm. The drone's own GCS fail-safe started RTL. Drone 1 was unaffected. Back in range, drone 2 was LIVE again. |
| 8. RTL ALL | Both returned at 30 / 35 m and landed 0.0 m from their own homes, then disarmed. |

## Link figures

| | Drone 1 | Drone 2 |
| --- | --- | --- |
| Packets drone→ground, lost | 1088, 25 (2.3 %) | 997, 75 (7.5 %, includes 11 s out of range) |
| Packets ground→drone, lost | 237, 11 | 237, 19 |
| Largest MAVLink message | 68 bytes | 68 bytes |
| Heartbeat age median / 95th pct | 0.79 / 1.31 s | 0.79 / 0.98 s |

Total traffic for both drones was 0.92 KB/s. No message needed splitting.

## Findings

1. **Fixed since this test: a lost acknowledgement shows as FAILED although the command
   worked.** (Fixed 2026-11-21: resend once, then confirm from the drone's own state; see
   `tools/swarm_ack_check.py`.) Auto to drone 2 at 92 s reached the drone, which resumed its
   mission, but the ACK was lost. The log said "Auto FAILED (TIMEOUT_NO_ACK)".
   `SwarmEngine.command_long` should resend once when no reply comes, and on a
   timeout the GCS should check the drone's reported mode or armed state before
   saying FAILED.
2. **Expected:** a lost command packet needs a second click. The window reports
   the timeout, so the operator knows to resend. Finding 1's resend would remove
   that click.
3. **Link:** the 250-byte ESP-NOW limit was not reached in flight. MAVLink file
   transfer (up to 280-byte messages) would need splitting in the real bridge
   firmware.
4. **Not covered:** real ESP32 boards (range, bursty loss, 2.4 GHz interference
   with the RC link), real aircraft, and mission upload from the Swarm window.

## Run it

```bash
QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \
    python tools/swarm_mission_flight.py      # LOSS=0.05 for 5 % packet loss
```

The results go to `./swarm_flight/`: `results.json`, `swarm_log.txt` and `shots/`.
