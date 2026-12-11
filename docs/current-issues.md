# Current issues: three-drone ESP32 / LoRa swarm (updated 2026-12-03)

[← Documentation home](Home.md) · [Swarm user guide](user-guide/swarm.md) ·
[Project memory](memory.md)

This page records where the real-hardware swarm bench stands: what was found,
what the GCS now does about it, and what is still open on the drones. It
comes from the discussion of 2026-11-23 and 2026-11-24. Update it as issues
are closed.

## LoRa link (2026-12-02): false ID CONFLICT, fixed in the GCS

Three drones (IDs 1, 2, 3) with a LoRa module each, one LoRa ground module on COM6 at 115200. The
link carried only **~3 messages a second for all three drones**. Within minutes drones 1 and 3 showed
**ID CONFLICT** ("their packet counters interleave (13% backward jumps)") and drone 2 too, after one
heartbeat claiming "type 74" (no such MAV_TYPE: a garbled packet). Commands to all three were blocked.

| Seen | Cause | Fix |
| --- | --- | --- |
| ID CONFLICT on drones 1 and 3 | The duplicate-ID check read big jumps in the packet counter (0-255) as "backwards". A LoRa module drops most of the drone's output and sends what it kept in runs, so two packets that arrive together can be 129-255 apart in the counter, which looks like a backward step. | The counter is compared only between packets that the drone's own clock (`time_boot_ms`) says were sent < 0.5 s apart. New sign for a real duplicate: two different uptime clocks under one ID. |
| ID CONFLICT on drone 2 ("type 74") | One damaged packet that still passed the checksum | A heartbeat with an undefined type is ignored and logged once ("Ignored a garbled heartbeat"). A real second FC must send its own heartbeat 3 times within 60 s. |

**Next day (2026-12-03):** drones 1 and 3 flagged again, this time by *"the same packet numbers arrive with
different contents (3 times)"*, and all three drones went LINK LOST together every 12-14 s.

| Seen | Cause | Fix |
| --- | --- | --- |
| ID CONFLICT on drones 1 and 3 ("different contents, 3 times") | Three clashes were enough, and on a slow link they added up over minutes. A drone that restarts sends the same packet numbers at the same uptimes again, and a radio can pass on a damaged copy of a packet with a fresh checksum. | A clash counts only if both copies arrive < 2 s apart, and it takes clashes on >= 25 % of packets (at least 5) within 30 s. Two drones on one ID clash on most packets. Copies of a packet are compared by their values, so a copy re-framed as MAVLink 1 is a repeat. |
| All drones LINK LOST together every 12-14 s | Most likely the uplink: the GCS asked again ~30 times a minute for telemetry the slow link could not carry, and a LoRa module is half-duplex: while it sends, it hears nothing. | On a link slower than 20 msg/s, re-requests go one at a time, at most one every 5 s. |

Every swarm link is now recorded from the moment it opens, to `swarm_<date>_<time>_link<n>_<port>.tlog` in
the flight-log folder (`~/gcs_flight_logs`). Send that file with any new report.

Test: `tools/swarm_lora_link_check.py` (28/28). After updating: remove the link and add it again (this clears
the old flags). If a drone is still flagged, read the reason in the log. "two uptime clocks: ... running
X s and one running Y s" means there really are two flight controllers on that ID.

Still open on the drones (not GCS faults):
- **LoRa bandwidth.** About 1 message a second per drone gets through. The GCS asks each drone for ~10
  messages a second, and ArduPilot's own stream rates on that port add more, so the modules drop most
  of it and commands need retries. Lower the stream rates of the serial port the LoRa module is on
  (`SRn_*` for `SERIALn`, e.g. 1 Hz or 0), match `SERIALn_BAUD` to the module, and use the module's
  highest air rate that still gives the range you need.
- **Battery alarms on the bench.** Drone 1 reads 5.1 V and drone 2 4.4-4.6 V: that is the USB / 5 V supply,
  not a flight battery, so "CRITICAL, land it now" is expected with no pack connected.

## First three-drone flight (2026-11-25): issues and plan

All three drones flew together on the ESP32 link: Guided, armed, staggered takeoff to 10 / 15 / 20 m.
All three cards stayed **LIVE** (heartbeat 0.5 s, 44 msg/s on COM3), EKF ok, GPS 3D with 41-45
satellites. The drones were placed about 5 m apart. What went wrong, why, and what to do about it:

| # | What was seen | Most likely cause | Fix | Who |
| --- | --- | --- | --- | --- |
| F1 (**fixed in the GCS**) | Separation alarm on all three pairs: "4 m apart, **0.6 m in height**", "5 m apart, 0.4 m", "10 m apart, 0.2 m", while the cards showed 8.9 / 14.8 / 19.7 m | The alarm compares **heights above sea level**, and each drone's sea-level height comes from **its own GPS**, which can be several metres off. The real height gaps were about 5 m. | GCS: compare height above take-off for drones launched from the same field | code (plan below) |
| F2 | During the climb: "2.9 m / 3.0 m / 2.5 m in height" alarms | All three leave the ground together, 5 m apart: for a few seconds they really are at nearly the same height, closer than the 10 m / 3 m limits | Field: place drones 15 m apart. GCS: staged takeoff (one after the other) | field now, code later |
| F3 (**GCS part built**) | Batteries show 90-94 % but 20.5-22.0 V | The % is counted from current used (`BATT_CAPACITY`), not measured. 20.5 V on a 6S pack is 3.4 V per cell, which is low for a hover | Check `BATT_CAPACITY`, charge fully, set voltage fail-safes. GCS: show volts per cell and alarm on it | field + code |
| F4 | Drone 1: "EKF3 lane switch 1", "EKF primary changed:1" in flight | Its two IMUs or compass disagreed: vibration, magnetic interference or a sensor issue | Check its onboard log (VIBE, MAG, XKF4) before the next flight | field |
| F5 | Map was blank grey; the three markers sat on top of each other | No map tiles for this field (offline set does not cover it, or no internet). At 5 m spacing the markers overlap | Download tiles for the field before going out; zoom in. GCS: a later improvement | field |

### F1: why the height gap was wrong

Each drone reports two heights: above its **take-off point** (from its barometer, accurate to well under
a metre for a short flight) and above **sea level**. The sea-level height starts from the drone's GPS
reading at power-up. A small GPS's height can easily be 5-10 m off, and three drones get three different
errors. The Swarm window used the sea-level height to compare drones. Worked through from the
screenshot:

| Drone | Above take-off (card) | Sea-level gap to drone 1 (alarm) | So its sea-level start point was |
| --- | --- | --- | --- |
| 1 | 8.9 m | | (reference) |
| 2 | 14.8 m | 0.6 m | about 5 m lower than drone 1's |
| 3 | 19.7 m | 0.4 m | about 10 m lower than drone 1's |

The drones took off side by side on the same ground, so their take-off points are at the same height in
reality. The 5 m and 10 m differences are GPS error, and the real height gaps were about 6 m and 11 m:
safe, above the 3 m limit. The alarms were false.

To confirm, either of these:
- **From the ground:** did the drones look about 5 m apart in height?
- **From the onboard logs:** compare the three drones' home or origin altitudes (`ORGN` / `GPS.Alt` at
  arming). If they differ by about 5 m and 10 m, this is confirmed.

**Built (2026-11-25):** `height_gap()` in the engine, with the alarm saying which height it used. Test:
`tools/swarm_height_battery_check.py`. In SITL, three drones about 6 m apart with GPS sea-level heights 5 m
apart reached 10 / 15 / 20 m above take-off, all at the same sea-level height (530.1 m): no false alarm, and
a real conflict (limit raised to 6 m) still alarmed "(above take-off)".

**Plan (GCS change, as built):**
- **Same field:** for two drones whose take-off points are within 50 m of each other, compare their
  **heights above take-off**. On one field the ground is level to within a metre or so.
- **Different launch sites:** for drones launched further apart, keep the sea-level comparison.
- **Alarm text:** show which height was used, e.g. "6 m apart in height (above take-off)".
- **Test:** in SITL, start three drones with deliberately different GPS heights. There must be no false
  alarm, and a real conflict (same height, close together) must still alarm.

### F2: drones 5 m apart at take-off

When everyone takes off at once, all the drones pass through the same heights at the same time. For the
first few seconds they are 4-10 m apart horizontally and 0-3 m apart vertically. That is a real risk:
GPS drift plus wind can move each drone 1-3 m. The alarm was right to fire then.

**Field rule (from now):**
- Place the drones **at least 15 m apart**: more than the 10 m limit plus GPS error. The flight guide
  already says 15 m.
- Keep the 10 m / 3 m limits as they are.

**Done (2026-12-11): staged take-off.** When any two drones stand closer than 8 m, Takeoff sends them
one at a time, the highest-going drone first; each next one starts once the one before is 5 m up. See
the user guide, "Keeping the drones apart". Placing drones 15 m apart is still the better field rule.

### F3: battery percentage vs voltage

The card's % is ArduPilot's estimate from the current drawn since power-up. It assumes the pack started
full and that `BATT_CAPACITY` matches the pack, so it can say 90 % on a half-empty battery. Voltage is
measured:
- full 6S pack: 25.2 V (4.2 V per cell);
- the bench readings before the flight: 24.4-24.7 V;
- in flight: 20.5-22.0 V, which is 3.4-3.7 V per cell.

Drone 3 at 20.5 V while hovering at 16 % throttle is low.

**Before the next flight, on each drone:**
- check `BATT_CAPACITY` matches the pack (mAh);
- check `BATT_LOW_VOLT` (e.g. 21.0 V for 6S) and `BATT_CRT_VOLT` (e.g. 19.8 V);
- check `BATT_FS_LOW_ACT = 2` (RTL);
- charge every pack fully.

**Resolved (2026-11-26): battery fail-safe off on all three drones.** The readiness check showed
`BATT_FS_LOW_ACT = 0` on D1, D2 and D3. A drone with that setting keeps flying until the pack is flat, and
drone 3 was already at 3.4 V per cell. **Apply fail-safe** now also sets the battery fail-safe from each
drone's cell count: RTL at 3.5 V per cell (21.0 V for 6S), land at 3.3 V per cell (19.8 V). It keeps limits
the operator set that fit the pack. In SITL, drone 3 returned home by itself at the low limit and landed at
the critical one, while drones 1 and 2 flew on. **On the drones:** press Check, then Apply fail-safe; the
note should read "All drones ready for swarm flight". Also set `BATT_CAPACITY`.

**Built (2026-11-25):**
- **Cards:** the volts turn orange when low and red when critical (volts per cell in the tooltip).
- **No new settings:** the alarm is fixed at 3.5 V per cell (CRITICAL 3.3 V), and the cell count is worked out by
  itself. (Two Safety-limit rows were added on 2026-11-25 and removed on 2026-11-26, to keep the screen simple.)
- **Readiness:** notes a battery fail-safe that is off, has no limit, or has a `BATT_LOW_VOLT` too low for
  the pack. The fail-safe itself is still set on the drone.
- **Test:** the same check, `tools/swarm_height_battery_check.py`.

**Plan (GCS change, as built):**
- show **volts per cell** on each card (the cell count is worked out from the voltage);
- add a per-cell low-voltage alarm (e.g. 3.5 V warning, 3.3 V critical) next to the % alarm;
- add the battery fail-safe to the readiness table.

### F4: drone 1 EKF lane switch

ArduPilot runs one EKF per IMU and switches to the healthier one when they disagree. A switch in flight
is not a failure by itself, but it is a warning sign. Before the next flight:
- download drone 1's onboard log and check **VIBE**: X/Y/Z under 30 m/s², no clipping;
- check its compass (**MAG**) for jumps when the motors run;
- check the **XKF4** innovations;
- balance or replace props, check the FC's vibration mounting, and redo the compass calibration away
  from metal.

### F5: map

- **Tiles:** the Swarm map uses the same tiles as the main map. Before going to a new field, download
  tiles for it (`GCS_Project/download_tiles.py`, with the field's coordinates), or have internet on the
  laptop.
- **Overlapping markers:** at 15 m spacing the markers separate when you zoom in. A future GCS change
  could fan out overlapping labels.

### Order of work

1. **Field, before the next flight (no code):**
   - place the drones 15 m apart;
   - take off one drone at a time;
   - check the battery parameters and charge the packs;
   - check drone 1's vibration and compass;
   - download map tiles for the field.
2. **GCS, safety first:** F1 (height comparison) and F3 (per-cell voltage alarm). **Done 2026-11-25**,
   tested in SITL; the existing swarm tests were re-run.
3. **GCS, convenience:** staged takeoff (F2, done 2026-12-11), then the marker fan-out (F5).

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
| 2 | Drone 3 restarts by itself every ~33 s | All three drones stayed LIVE through the 2026-11-25 flight; **confirm what was changed** and record it here |
| 3 | Drone 1 flight controller stops talking (its ESP32 stays on) | As above: not seen in the 2026-11-25 flight |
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
