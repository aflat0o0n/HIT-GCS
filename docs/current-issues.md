# Current issues: three-drone ESP32 bench (2026-11-24)

[← Documentation home](Home.md) · [Swarm user guide](user-guide/swarm.md) ·
[Project memory](memory.md)

This page records where the real-hardware swarm bench stands: what was found,
what the GCS now does about it, and what is still open on the drones. It
comes from the discussion of 2026-11-23 and 2026-11-24. Update it as issues
are closed.

## The setup

- **Ground:** one ESP32-S3 on the PC's USB (COM3, 115200 baud), running
  ESP-NOW ground firmware. It announces itself as system 254, component 68.
- **Air:** three drones, each with an ESP32 DevKit on a flight-controller
  TELEM port. Each ESP32 is **powered from the flight controller**.
- **Software:** the HIT GCS Swarm window, with one Serial link on COM3.
- **Flight controllers:** ArduPilot Copter, two board types. Their start-up
  messages report `free=651840` (drones 1 and 2) and `free=643680` (drone 3).
  Each drone has a u-blox GPS at 230400 baud.

## Status at a glance

| # | Issue | Status |
| --- | --- | --- |
| 1 | All drones on system ID 1: one card, one Arm armed two drones | **Fixed on the drones** (IDs 1, 2, 3 set in Mission Planner). GCS now detects it. |
| 2 | Drone 3 restarts by itself every ~33 s | **Open**, most likely the ESP32 powered from the FC |
| 3 | Drone 1 flight controller stops talking (its ESP32 stays on) | **Open**, most likely the same cause |
| 4 | Drone 3 will not arm: "RC not found" | **Open**, needs a bound receiver |
| 5 | Ground ESP32 uses system ID 254, the same as this GCS | Known, warned in the log; change it if the firmware allows |
| 6 | Drones armed indoors with no GPS fix and EKF BAD | Reminder: **props off** for all bench tests |

## 1. Two drones on the same system ID (fixed)

**Seen:** with two drones on one ESP32 ground station, the Swarm window showed
**one** card, and Arm armed **both** drones. All the drones were still on the
factory system ID 1.

**Why:** the GCS tells drones apart only by their MAVLink system ID. Two flight
controllers on the same ID look like one drone, and a command to that ID
reaches both. ArduPilot's ESP32 page says every vehicle on such a network needs
its own system ID.

**What the GCS does now:**
- **Detection:** it marks the card **ID CONFLICT** within about 3 s. It spots
  the two drones from heartbeats at twice the normal rate, packet numbers
  repeated with different contents, and a packet counter that jumps backwards.
- **Protection:** it blocks every command to that ID. The log says "TWO flight
  controllers are sending as system ID 1".
- **Set ID button** (SWARM READINESS): renumbers one drone over the radio. It
  is refused while the conflict is showing.

On the bench, a second drone being powered was caught within one second of it
starting.

**What was done on the drones:** each drone was given its own `MAV_SYSID` (1, 2,
3) in Mission Planner, one drone at a time. The Swarm window then showed three
separate cards. Arm went to each drone separately: drones 1 and 2 armed, and
drone 3 refused. Each air ESP32 now reports under its drone's ID (system 1, 2
and 3, component 68).

**Rule for the future:** set IDs with only one drone powered, or over USB.
Through the shared ESP32 link, a parameter written to an ID reaches every
powered drone that uses that ID.

## 2. Drone 3 restarts by itself every ~33 s (open)

**Seen (log of 2026-11-24):**

| Goes silent | Boots again | Off for | Then runs for |
| --- | --- | --- | --- |
| ~10:31:01 | 10:31:13 | ~12 s | ~47 s |
| ~10:32:00 | 10:32:12 | ~12 s | ~21 s |
| ~10:32:33 | 10:32:44 | ~11 s | ~22 s |
| ~10:33:06 | 10:33:18 | ~12 s | ~23 s |
| ~10:33:41 | 10:33:51 | ~10 s | … |

- The same ~33 s cycle was already seen on 2026-11-23, on a board of the same
  type (`free=643680`).
- Drone 3's LINK LOST alarm does **not** say "its radio is still heard". Its
  ESP32 goes silent too, so the **whole drone** loses power together.
- There is never a `WDG` or `Internal errors` message, so it is not a
  software crash (a watchdog reset restarts in about a second, not 12).
- The GCS sends it nothing that could cause a reboot. The Swarm window
  sends only its 1 Hz heartbeat and the telemetry-rate requests.

**Most likely cause:** the ESP32 DevKit is powered from the flight
controller's TELEM 5 V pin.
- **The load:** an ESP32 draws roughly 100-250 mA on average, with
  300-500 mA bursts when it transmits and more at start-up. Its on-board
  regulator turns the 5 V-to-3.3 V drop into heat.
- **The supply:** TELEM 5 V is a small supply shared with the board, the GPS
  and the receiver, and is often protected by a current limiter or
  self-resetting fuse.
- **The match:** "about 20 s on, about 12 s off" is typical of a regulator or
  fuse protecting itself and retrying. ArduPilot forum threads also report
  brown-outs from telemetry radios powered from the flight controller.

**Next steps (props off):**
1. Feel the BEC / power module while it cycles. Hot means overload.
2. Disconnect the 5 V wire to the ESP32 (keep GND, TX, RX) and power the
   ESP32 from a USB power bank. Run 10 minutes.
   - If there is no **RESTARTED** and no **LINK LOST**, the cause is confirmed.
   - If it still cycles, suspect the power module / BEC / board: swap the
     power module with drone 2.
3. If needed, measure 5 V on the TELEM / servo-rail pins and watch it dip
   before the drone goes silent.
4. Don't use USB to watch it: USB powers the flight controller and hides
   a power fault. Use the LEDs and the start-up tune instead.

## 3. Drone 1's flight controller stops talking (open)

**Seen (2026-11-24):**
- **10:23:27:** drone 1 boots and runs normally for about 5 minutes, and arms
  twice.
- **~10:28:15:** the flight controller goes silent. LINK LOST at 10:28:20
  says "its radio is still heard".
- **10:28:26:** it restarts (RESTARTED after 5 min), runs about 7 s, and
  stops again before its "GPS detected" line.
- **After that:** silent for more than 6 minutes, while its ESP32 keeps
  sending heartbeats.

**Reading:** the ESP32 (fed from the flight controller) keeps power, so the
board's 5 V is up. The flight controller's processor has hung, or keeps
resetting before MAVLink starts, or its TX wire to the ESP32 is loose. A short
dip on 5 V can reset the processor while the ESP32 survives it. So this is
probably the same overload as drone 3, showing differently.

**Next steps (props off):**
1. Look at the flight-controller LEDs: on, off, or a fault / restart pattern?
   Is the ESP32's LED on?
2. Reseat the TELEM connector; check TX→RX and RX→TX.
3. Power the ESP32 separately (as for drone 3), switch off and on, and run 10
   minutes.
4. For a record: set `LOG_DISARMED = 1`, and after the next stop download
   the onboard log and look at `POWR.Vcc` (board 5 V) for a dip. Set it back
   to 0 afterwards (the log fills the card).

## The fix to apply on all three drones

**Feed each ESP32 from its own 5 V BEC** running from the flight battery (5 V,
3 A is plenty):

- 5 V into the ESP32's **5V / VIN** pin, **never 3V3**. 5 V on 3V3 damages
  the ESP32 and can make it draw too much current. Check drones 1 and 3 now.
- **GND** common between the BEC, ESP32 and flight controller.
- **TX→RX and RX→TX** to the flight controller; the flight controller supplies
  no power to the ESP32.
- Do it on drone 2 as well. It works today with the same wiring, but it may
  be just inside its limit.

Flight-controller serial settings for the ESP32 (ArduPilot / DroneBridge
documentation), for TELEM2. Use `SERIAL1_` / `BRD_SER1_` for TELEM1.

| Parameter | Value |
| --- | --- |
| `SERIAL2_PROTOCOL` | 2 (MAVLink 2) |
| `SERIAL2_BAUD` | 115 (115200, the same as the ESP32 UART) |
| `BRD_SER2_RTSCTS` | 0 (no flow control unless RTS/CTS are wired) |
| `MAV_SYSID` | 1, 2, 3 (one per drone) |

ESP-NOW carries about 250 kbit/s, shared by all the drones.

**Done when:** all three drones are powered for 15 minutes and the Swarm
window shows no **RESTARTED** and no **LINK LOST**.

## 4. Drone 3 will not arm: "RC not found" (open)

Drones 1 and 2 arm, so they have working receivers; drone 3 has none, or none
bound. Bind a receiver to drone 3.

If one RadioMaster transmitter is bound to all three receivers with the same
ELRS binding phrase, **all three drones receive the same stick inputs at once**.
Give each drone its own model ID (Model Match), so the transmitter controls
one drone at a time.

## 5. Ground ESP32 on system ID 254

The ground ESP32-S3 sends heartbeats as system 254, the same ID this GCS
uses. ArduPilot counts any heartbeat from its GCS ID as the GCS. After **Apply
fail-safe**, a drone may keep hearing "the GCS" from the ground ESP32 even if
the GCS program stops, so the GCS-loss fail-safe would not trigger. Give the
ground ESP32 another system ID if its firmware allows; otherwise keep this in
mind.

## What the GCS gained from this bench (all pushed on `dev+copter`)

| Commit | Change | Test |
| --- | --- | --- |
| `7a5abba` | Detects two drones on one system ID on one link; blocks commands | `tools/swarm_dup_id_check.py` 7/7 |
| `8f13b4d` | **Set ID** button; **RESTARTED** warning and restart alarm; WDG / Internal errors flagged; telemetry asked for again after a restart (the card used to freeze) | `tools/swarm_setid_check.py` 15/15 (4 runs) |
| `3931b8d` | A parameter write is retried until the drone confirms it (a lost write once failed Apply fail-safe) | `tools/swarm_mission_flight.py` 21/21 (twice) |

The other swarm tests (window, readiness, links, missions, ESP32 simulation,
copters only) all passed after these changes.

**Not yet tested:** Set ID on firmware older than ArduPilot 4.7. Older
firmware needs a reboot after the change, and only a 4.7 simulator was
available here. Setting IDs in Mission Planner works on any version.

## Path to the first swarm flight

1. Power each ESP32 from its own BEC on all three drones; confirm 15 minutes
   with no RESTARTED / LINK LOST.
2. Bind drone 3's receiver; set up Model Match on the RadioMaster.
3. Props off: Swarm **Check**, **Apply fail-safe**, **Write staggered RTL
   altitudes**, then Guided / Arm / Disarm as a group.
4. Outdoors with GPS fix: one drone at a time, a short hover, then RTL.
5. Then two drones, then three, following the
   [flight guide](user-guide/swarm-flight-guide.md#on-real-drones-what-changes).

## Sources

- [ArduPilot: DroneBridge for ESP32](https://ardupilot.org/copter/docs/common-esp32-telemetry.html)
- [DroneBridge ESP32 configuration](https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration)
- [ArduPilot: Independent Watchdog and Crash Dump](https://ardupilot.org/copter/docs/common-watchdog.html)
- [ArduPilot forum: telemetry cable causes power failure](https://discuss.ardupilot.org/t/touching-the-telemetry-radio-serial-cable-causes-power-failure/66506)
- [ArduPilot forum: power module voltage fluctuating with telemetry](https://discuss.ardupilot.org/t/power-module-voltage-reading-fluctuate-over-telemetry/59078)
