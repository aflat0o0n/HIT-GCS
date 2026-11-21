# Swarm on ESP32 radios: three-drone simulation

[← Documentation home](../Home.md) · [Swarm user guide](../user-guide/swarm.md) ·
[Full report (HTML)](../reports/swarm-esp32-simulation-report.html)

**Date:** 2026-11-21 · **Branch:** `dev+copter` · **Script:**
[`tools/swarm_esp32_sim.py`](../../tools/swarm_esp32_sim.py) ·
**Result: 23/23 checks passed** (second run), 358 s.

## What was simulated

This is the demo kit: an **ESP32-S3** at the ground station (one USB serial
port) and an **ESP32 DevKit** (WROOM-32, PCB antenna) on each of three drones,
talking **ESP-NOW**.

- Three ArduCopter SITL quads, system IDs 1–3, take-off spots 15 m apart.
- The ESP32-S3 is on a 2 m pole, 10 m behind the take-off line.
- The four ESP32 boards are a software model (`EspLink`):
  - 250-byte packets, with whole MAVLink messages packed into them;
  - drone to ground is unicast, ground to drones is broadcast;
  - **packet loss grows with each drone's slant distance** from the ESP32-S3,
    calibrated to typical PCB-antenna figures: about 1 % close in, 5 % at
    100 m, 50 % at 150 m, nearly all by 200 m (`loss_at()`).
- Each drone has a 60 m / 50 m geofence with action RTL.
- A referee link per drone (never used by the GCS) loads the missions, sets
  the fence and judges every check.

## Flight (all from the Swarm window)

| Step | Result |
| --- | --- |
| 1. Connect | One Serial link on the ESP32-S3. Three drones LIVE. |
| 2. Readiness | Apply fail-safe and RTL altitudes 30 / 35 / 40 m. All three OK. |
| 3. Arm, take off | 20 / 25 / 30 m. |
| 4. Missions | Three boxes within about 85 m of the ground ESP. Packet loss inside 80 m was 18 of 3266 packets (0.6 %), and the cards stayed LIVE. Drone 3's mission then heads 216 m out; **its 60 m fence turned it back** at 62 m from home (84 m from the ESP) while the link was still LIVE, and it landed at home. |
| 5. Range probe | Drone 3's fence off, flown out to 216 m. The GCS showed **STALE at 182 m** and **LOST at 230 m**. The drone's **own GCS fail-safe started RTL at 224 m**. The link was **LIVE again at 144 m** on the way back. Drones 1 and 2 stayed LIVE and in AUTO throughout. |
| 6. RTL ALL | All three landed at their own homes and disarmed. |

## Findings

1. **The geofence keeps the demo inside radio range.** Set it to about half
   the distance where the card first shows STALE in your own range test.
2. **Out of range, the drone saves itself,** but only because Apply
   fail-safe was used before take-off.
3. **Take-off spots must be further apart than the 10 m separation limit.** In
   the first run they were 10 m apart. Drones climbing and landing side by
   side triggered the separation alarm (correctly). With 15 m spacing, no
   alarm fired.
4. **Fixed:** near the edge of range a lost reply used to show a command as
   failed even when it worked. The GCS now resends once and then checks the
   drone's own state (see `docs/memory.md` §0, `tools/swarm_ack_check.py`).
5. **Not simulated:** real antennas and mounting, bursty loss, 2.4 GHz
   interference from the RC link, real ESP32 firmware.

The distances come from the model, not from real radios. Do the props-off
range test with the real boards before the demo.

## Run it

```bash
QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \
    python tools/swarm_esp32_sim.py
```

Results go to `./swarm_esp32/` (`results.json`, `swarm_log.txt`, `shots/`).
