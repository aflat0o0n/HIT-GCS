# Project memory

[← Documentation home](Home.md)

A running record of decisions, lessons and open items: what you need to know
before changing this GCS that the code alone does not tell you. Read it
together with [`PROJECT_CONTEXT.md`](../PROJECT_CONTEXT.md), which describes the
architecture. **Add to this file whenever you learn something the hard way.**

Last updated: 2026-12-10, branch `dev+copter+1`.

---

## 0. Start here (next session)

**Where things stand.** Everything below is committed and pushed on `dev+copter`
(no pull request opened yet). The work is verified in ArduPilot SITL only; **no flight
on a real aircraft yet**. Advise props-off bench tests first.

**Real-hardware bench (read first): [`current-issues.md`](current-issues.md).** Three
drones on one ESP32-S3 ground station (COM3, 115200), an ESP32 DevKit per drone,
**each ESP32 powered from its flight controller**. As of 2026-11-24:
- **System IDs: fixed.** The user set `MAV_SYSID` 1/2/3 in Mission Planner. Three
  cards appear; Arm goes to each drone separately.
- **Drone 3 restarts by itself.** About every 33 s, whole drone dark for ~12 s,
  its ESP32 silent too, no WDG.
- **Drone 1's FC goes silent.** Its ESP32 is still heard.
- **Likely cause of both:** the ESP32 overloading the FC's TELEM 5 V. Advised a
  separate 5 V BEC (VIN pin, common GND, TX/RX only to the FC); confirm with a USB
  power bank first.
- **Drone 3 won't arm:** "RC not found" (no receiver).
- Waiting on the user's bench results; nothing to code for this unless asked.

**First real three-drone flight (2026-11-25): it flew.** Issues and plan are in
`current-issues.md` (F1-F5). Built the same day:
- **F1:** separation now uses height above take-off for drones launched within 50 m
  (`height_gap`). GPS sea-level heights were 5-10 m off per drone, so every pair falsely
  alarmed.
- **F3:** per-cell voltage alarm and card display (`cell_count` / `cell_volts`), plus
  battery fail-safe notes in readiness.

Still to do when asked: staged takeoff (F2) and fanning out overlapping map markers (F5).

**TEMPORARY FEATURE "TEST: take off, hover, RTL" (user request 2026-12-11). DO NOT REMOVE IT until
the user explicitly says to remove it ("I will tell you, then you remove it; otherwise not").** It
is flagged in the UI as "removed in the next build", but removal waits for the user's word. in the Swarm window (orange dashed section under WHOLE FLEET). Adjustable hover time (default
60 s); uses the normal Takeoff unchanged (same heights, staged take-off, confirmation), starts the
countdown once every drone that took off is at its take-off height (or 120 s after Takeoff), then
sends the normal RTL to the test drones still in the air. Cancel = no RTL. Log lines start with
[TEST]. Code: `GCS_Project/swarm_hover_test.py` + lines marked `HOVER_TEST` in `swarm_window.py`
(flag `HOVER_TEST = True`, import, 3 hooks); `group()` now also returns the drones it sent to
(return value only - keep or drop). Test: `tools/swarm_hover_test_check.py` 11/11. TO REMOVE (only
when the user asks): delete both files, every `HOVER_TEST` line, this paragraph and the user-guide
section.

**Done 2026-12-11: keeping the drones apart** (staged take-off, spread out, keep distance with a
right-of-way order, ArduPilot AVD fed with traffic). Details in section 1 ("Keeping the drones
apart") and the user guide. On real drones: Apply "On-board avoidance" while disarmed; keep mission
speeds about 5 m/s where paths meet; one radio per drone (or the DDL radios link) lets every drone
get every other's position.

**Paused, pick up here (2026-12-10).**
- *DDLmesh radio link, not yet working on the bench.* Mission Planner connects with UDPCI (UDP
  client) on port 1024; the GCS "DDL radios" link (port 1024 free, PC IP 192.168.1.6) received
  nothing. Most likely the radios only answer a client that contacts them first: put the IP typed
  into Mission Planner's UDPCI into Air radios, or use "UDP send to IP" with that IP and 1024.
  Waiting on the user for: that IP (ground or air unit?), and/or a Wireshark capture (filter `udp`)
  while Mission Planner connects. Also asked them to check each DDL unit's serial (TTL vs RS232
  default, baud) and Ethernet destination (192.168.1.6:1024) settings in its web page.
- *UniPod MT11 cameras, paused by the user ("look into UniPod later").* Plan given: renumber each
  pod in the UniGCS app (three-dot -> Scan), then REBOOT the pod. Drone N: main IP 192.168.1.2N,
  sub IP 192.168.1.3N, mask 255.255.255.0, gateway 192.168.1.6 or empty; first check the DDL units
  do not use those numbers. Verify with `ping` and VLC `rtsp://192.168.1.21:8554/video1`. Then the
  camera screen (Swarm -> Cams; Cam 1..5 default to 192.168.1.21..25) should show it by itself; a
  sub stream is an extra camera entry with the .3N address. Not done yet, offered: a pod IP setting
  for the MAIN screen's pod support (pod_thread / mt11_logger are fixed to 192.168.144.25 / .80),
  and later per-drone gimbal / zoom control on the camera screen. Camera screen "Not Responding"
  fix (StreamThread, rtsp_probe, _RETIRED) still to be confirmed on the user's Windows PC.
2026-11-26: Apply fail-safe also sets the battery fail-safe (`battery_failsafe_plan`: RTL 3.5 V,
land 3.3 V per cell; keeps fitting operator limits and mAh limits). All three real drones had
`BATT_FS_LOW_ACT = 0`. Test: `tools/swarm_height_battery_check.py` 33/33.
**User rule (2026-11-26): keep the operator's side simple.** Automatic defaults, no new settings or
steps, short dialogs and notes; details and problems go to the event log. So the cell-voltage and
cell-count Safety-limit rows were removed (fixed 3.5 V / auto); cards show plain `V` (per cell in
the tooltip); the Apply fail-safe dialog is three lines; readiness battery details are logged.
**Flight logs save themselves:** from the first arm, `swarm_<stamp>_events.log` (whole session
history) and `_telemetry.csv` (1 Hz per drone) go to `mavlink_bridge.LOG_DIR`
(`~/gcs_flight_logs` or `GCS_LOG_DIR`); closed `FLIGHT_LOG_IDLE_S` (60 s) after the last disarm.

**Done on this branch:** VTOL / Copter interface selector and command lock; full Copter
interface; two real-hardware fixes (battery shown with no battery; companion computer
heartbeat taken for the vehicle); the **Swarm window** (several drones, phases 1–2).

**Waiting on the user (ask before building):**

1. **Swarm placement.** Swarm opens today as a *separate window* (like Plan / Parameter
   / Log; closing it hides it, links keep running). I offered to embed it in the main
   window instead (for example the Swarm tab swaps the Data view, with a way back). The
   user has not chosen. If they choose embedding: move the `SwarmWindow` central widget
   into the main window's `main_stack`, keep `shutdown()` in the main `closeEvent`,
   re-run `tools/swarm_check.py`.
2. **Radio choice, partly answered:** the user plans **ESP32 + ESP-NOW** (one
   ground ESP on USB, one per drone). Discussed (no code): it works as a
   pass-through serial link into the Swarm window's Serial link; limits are
   250-byte packets, short range (PCB antenna ~100–200 m), no retries or
   encryption on broadcast, 2.4 GHz shared with an ELRS RC. Flown in SITL with an
   emulated link (`tools/swarm_mission_flight.py`, 21/21). Still to learn:
   which ESP32 boards and antennas, which bridge firmware (e.g. DroneBridge),
   whether the RadioMaster is 2.4 GHz.
3. **Fleet questions, still unanswered:** how many drones and which types; which radios
   (the user has a RadioMaster RC linked to Mission Planner and three drones; they asked
   how those mesh over radio or Wi-Fi; see `design/mesh-link.md`); companion computer
   type; how the RadioMaster reaches Mission Planner.

**Fixed (2026-11-21): lost replies shown as FAILED.** On a lossy link a lost
COMMAND_ACK used to read "FAILED (TIMEOUT_NO_ACK)" even when the drone obeyed.
Now `SwarmEngine.command_long(..., resends=1)` sends mode changes, arm and
disarm a second time (MAVLink confirmation field 1) when no reply comes.
With still no reply, `set_mode` / `arm` / `takeoff` check the drone's own
state (mode or armed state from its heartbeat; climbing for takeoff) and
return `CONFIRMED`. Takeoff is never resent, because a climbing copter refuses
a second takeoff. A refusal carries the drone's own STATUSTEXT as `reason`. The
event log now separates "accepted", "done - reply lost on the radio", "refused
by the drone (FAILED): <reason>" and "FAILED - no reply ... did not happen".
Test: `tools/swarm_ack_check.py` (8/8, drops chosen messages on purpose).

**Decision 2026-11-22 (user): the Swarm is for copters only.** VTOLs are never swarm drones:
engine maps only `copter` to an interface; a VTOL on a swarm link is shown (card "VTOL / plane -
not in the Swarm", map, separation alarm) but every swarm command / parameter / mission job is
refused; no Plan-screen chip; swarm missions may not hold VTOL_TAKEOFF / VTOL_LAND. Check:
`tools/swarm_copter_only_check.py` (copter + QuadPlane SITL, 14/14). Do not re-add VTOL tables.

**Built 2026-11-22: swarm missions on the Plan screen.** `GCS_Project/swarm_plan.py`
(SwarmPlanBar, geometry helpers) + small hooks in `MissionPlannerWindow`
(`_swarm_drone()`; Write/Read/Clear/clicks/append/on_mission_downloaded route to
the bar when a drone chip is selected). Engine: `SwarmEngine.mission_upload /
mission_download / mission_clear` (retrying, per-drone lock) and
`mission_start` (MAV_CMD_MISSION_START). Test: `tools/swarm_plan_check.py` 17/17.
Also: Auto right after Arm can find the drone 'disarmed' (heartbeat lost); `action('auto')`
waits up to 2 s for a grounded drone's armed state before choosing MISSION_START.
Lesson: an armed copter on the ground in AUTO waits for the pilot's throttle
before the mission takeoff and disarms after ~10 s; Swarm **Auto** on a grounded,
armed drone therefore sends MISSION_START (Mission Planner's Start Mission).

**Suggested next work (only when asked):** Swarm phase 3 remainder: survey-area split (one polygon shared between drones), battery /
radio-range checks before upload, saving a swarm plan file; then formation flight. Also open: a Copter
fail-safe settings page, and airframe checks on the Plan screen (§5).

**Session housekeeping.**

- The SITL binaries live outside the repo (`/tmp/claude-0/sitl/`: `arducopter`,
  `arduplane`, `copter.parm`, `quadplane_gcs.parm`) and **vanish with the container**.
  Re-download them from `firmware.ardupilot.org` (see
  [Testing with SITL](development/testing-with-sitl.md), Option D) before any flight
  test; downloading needs the user's approval.
- Run the GUI tests with `QT_QPA_PLATFORM=offscreen`; never run two at once (the tile
  server's port 8765 clashes).
- `GCS_Project/gcs_frontend_pyqt6.py` is **CRLF**: edit in binary mode or check
  `git diff --stat` before committing.
- Push only to `dev+copter`.

**Published pages (claude.ai artifacts; offline copies in [`reports/`](reports/README.md)):**

| Page | Link | Offline copy |
| --- | --- | --- |
| SITL flight test report (VTOL + Copter, v2) | https://claude.ai/artifact/QBxmwTzFQTHUndtffcDC6R | `reports/sitl-flight-test-report.html` |
| Tutorial (connect, waypoints, fly, terms, Mission Planner) | https://claude.ai/artifact/LncryTWCTdUECL8irePUce | `reports/hit-gcs-tutorial.html` |
| Copter function test (57 checks) | https://claude.ai/artifact/B23w8m9jWNWpSVKyVpE4bY | `reports/copter-function-test-report.html` |
| Swarm control flowcharts (design) | https://claude.ai/artifact/XFyTvyXtAXD1K7gkkG4awt | `design/swarm-flow.md` |
| Mesh link (design) | https://claude.ai/artifact/UbBQeN6smFhC1Pba7ci6g9 | `design/mesh-link.md` |
| Swarm report (how it works + every screen) | https://claude.ai/artifact/VWcoAdjMgKXj1rgaUo8PsA | `reports/swarm-report.html` |
| Swarm flight over ESP-NOW (2 drones, 21/21) | https://claude.ai/artifact/GESovKUgRE2Z1zsCrQ5Z6e | `reports/swarm-esp-now-flight-report.html` |
| Swarm flight guide, simulation, step by step with screenshots | https://claude.ai/artifact/Ubdz1ANECPHMubwAs8G9ij | `reports/swarm-flight-guide.html` |
| Swarm missions on the Plan screen (17/17) | https://claude.ai/artifact/Gf9LLccu2y2kyFdob94faC | `reports/swarm-mission-planning-report.html` |
| Swarm on ESP32 radios, 3-drone simulation (23/23) | https://claude.ai/artifact/665USUj4RryfGA13MbWWqP | `reports/swarm-esp32-simulation-report.html` |
| Swarm radio link notes (not in the repo; ranges, prices, staged plan) | https://claude.ai/artifact/LnKpiBFz14eJ2XvHgScDnJ | none, by request |
| Swarm over DDLmesh, 3-drone SITL mission on the multicast link (22/22) | https://claude.ai/artifact/Xo8kMGrvcf1fEx6NeAyKiU | none; re-run `tools/swarm_ddlmesh_flight.py` |

**Radio hardware: DDLmesh (Shenzhen Sinosun), from the user's spec sheets (2026-12-08).** A MANET
mesh: no centre, every node talks to every other directly or relayed (dynamic routing, multi-hop);
the drones' units relay for each other, not only for the ground. Airborne models start with **AB**
(`AB<max BW MHz>-2x<W per channel>-<band MHz>-<WiFi AP 0/1>-<video>-<4G/5G>-<SBUS 0/1>`, e.g.
`AB20-2x2-1400-1-HDMI-4G/5G-0`). Both families: SDR (AD9363/9361 + 7Z020), 2T2R MIMO,
1.25-20 MHz wideband (1-70 Mbit/s) or 250 k-1 MHz narrowband (50-1000 kbit/s), adaptive; **about
6 ms one-way per hop** (20 MHz); **fewer than 8 nodes per network** (so ground + at most 6 drones);
3+ hops lose up to 70 % of the bandwidth; boot < 28 s, join / re-route < 1 s; AES-128/256; web GUI
+ API + SNMP showing topology, RSSI/SNR, traffic and node-to-node distance. Ethernet and **serial
are transparent (MAVLink supported)**: 2 serial ports, **RS232 by default, TTL to order/configure**,
1.2-230.4 kbit/s; 5 V OUT pin is for an external GNSS only. LEDs: LINK red = not in network, red
blinking = booting, green = joined; RSSI green > blue > yellow > purple > red > off (link lost).

| Model | Range air-ground | Supply | Draw | Size / weight |
| --- | --- | --- | --- | --- |
| mini 0.5 W x2 | 10-30 km | 9-39 V | 0.3-0.5 A @12 V | 6x4.8x1.1 cm, 46-60 g |
| mini 1 W x2 | 20-50 km | 9-39 V | 1-2 A @12 V | 9.6x5.8x1.9 cm, 120 g |
| 10 W x2 | 50-300 km | 18-32 V | 3-6 A @18 V | 13.4x12.8x3.8 cm 598 g / 1.08 kg |
| 20 W x2 | 250-500 km | 18-32 V | 6-10 A @20 V | as 10 W |

Consequences for this GCS and the drones: FC TELEM is 3.3 V TTL - never wire an RS232-level port to
it (set the unit's serial to TTL or use a converter). The 10/20 W units need 18-32 V from the flight
pack (6S; not 4S) and take 50-200 W, which shortens flight time; the minis run from 4S/6S directly.
None of them can be powered from the FC. Allow ~30 s after power-on before drones appear. The
`swarm_ddlmesh_flight.py` emulation used 25 +- 15 ms - slower than one real hop.

**Camera hardware: UniPod MT11 (Reebot, SIYI-style SDK), from `GCS_Project/mt11_protocol.py`
(transcribed from MT11_Manual_SDK.pdf), `mt11_ctl.py`, `temp/mt11_*.py` and the bench logs
(2026-12-10 summary).** Quad-sensor pod: zoom (11x optical, 165x hybrid), wide (only reached by
zooming below ~3.3x, never selectable), thermal 640x512, laser rangefinder; gimbal pitch -90..+30.
**Two network addresses per pod:** main 192.168.144.25 (SDK control UDP/TCP 37260, main RTSP
stream `rtsp://IP:8554/video1`) and sub 192.168.144.80 (second RTSP stream on 8554). Stream pairs
(0x11): main zoom + sub thermal (default), main thermal + sub zoom, main zoom+thermal + sub thermal.
**IP addresses cannot be set through the SDK**: only in the UniGCS app (three-dot menu -> Scan ->
change / Reset / Reset All), and the pod must be REBOOTED afterwards or the secondary stream does
not work. Firmware reads v0.0.0 for up to 30 s after power-on. Photo/record (0x0C) has no ACK.
Plan given to the user for the DDLmesh network: pod of drone N main 192.168.1.2N, sub
192.168.1.3N (/24, PC 192.168.1.6), checked against the DDL units' own IPs. The main screen's pod
support (pod_thread / mt11_logger DEFAULT_IP, pod_stream_reachable) is still fixed to
192.168.144.25.

---

## 1. What the `dev+copter` branch added

| Work | Where | Commit |
| --- | --- | --- |
| VTOL / Copter interface selector in the header, a full Copter interface, and the command lock | `GCS_Project/gcs_frontend_pyqt6.py`, `GCS_Project/mavlink_thread.py`, `GCS/mavlink_bridge.py` | `67d1dcf` |
| Copter map icon: the team's animated quadcopter. Since 2026-12-01 `assets/copter.svg` IS the animated file (rotors 0.1 s a turn, always spinning; user asked for permanent, fast spin) - `copter_spin.svg` and the flying/landed switching were removed. Drawn at about the VTOL's area: main maps scale(0.78) inside the 44 px box, swarm map 34 px, Plan overlay 32 px; heading arrow ahead of the nose (gold on the main maps, drone colour on the swarm maps). Swarm body colour: `drone_art.art_uri(color)`. Check: `tools/copter_spin_check.py` (12/12, frame-difference test) | `GCS_Project/assets/copter.svg`, `GCS_Project/drone_art.py` | `67d1dcf` ... this change |
| SITL sortie driver for both airframes | `tools/sitl_interface_flight.py` | `b904438`, `59fcbf7` |
| Copter functional test (57 checks) | `tools/copter_function_test.py` | `90c9a9d` … `68cafb4` |
| Fix: battery cell showed `-- %` with no battery monitor | frontend | `2432366` |
| Fix: confirmation dialogs unreadable (dark on dark) on light-mode desktops | frontend, `dark_window_css()` | `c72e4d7` |
| Fix: Set Home dialog said "m above home" for an AMSL altitude | frontend | `e5987a2` |
| Fix: battery %, current shown with no flight battery connected (FC on USB) | `mavlink_thread.battery_present()`, frontend, `tools/battery_display_check.py` | next commit after `d78f5c2` |
| Fix: a companion computer's heartbeat (MAV_TYPE 18) was taken for the vehicle | `mavlink_bridge.is_autopilot_heartbeat()`, `connect()`, `_rx_loop`; `tools/companion_heartbeat_check.py` | after `2e0c387` |
| Test reports | `docs/development/sitl-flight-report.md`, `docs/development/copter-function-test.md` | `2432366`, `ec0f19e`, `6290a83` |
| User guide for the selector | `docs/user-guide/vehicle-selector.md` | `67d1dcf` |
| Tutorial and both test reports as offline HTML pages | `docs/reports/` (index in `README.md`) | after `d7a3d55` |
| Swarm design: flowcharts and mesh link | `docs/design/swarm-flow.md`, `docs/design/mesh-link.md` | `b7f8e46` and after |
| **Swarm window** (fleet cards with heartbeat, group commands, readiness, safety alarms) | `GCS/swarm_engine.py`, `GCS_Project/swarm_window.py`, Swarm tab in the frontend | `1c3f9f1` … `c327798` |
| Swarm acceptance test (3 SITL copters) | `tools/swarm_check.py` | `1c3f9f1` … `b2bcc1d` |
| Swarm three-drone simulation of the ESP32 demo kit (distance-based loss, geofence, range probe) | `tools/swarm_esp32_sim.py`, `docs/development/swarm-esp32-simulation.md`, `docs/reports/swarm-esp32-simulation-report.html` | after `41ad9cb` |
| Full three-drone swarm mission run + HTML report (16/16); found RTL ALL giving up after 2 tries on a lossy link -> RTL/Land now urgent (8 tries) | `tools/swarm_mission_report.py`, `tools/build_mission_report.py`, `docs/reports/swarm-mission-report.html`, `GCS/swarm_engine.py` | `3b3c97f` and after |
| Swarm two-drone mission flight over an emulated ESP-NOW link | `tools/swarm_mission_flight.py`, `docs/development/swarm-esp-now-flight.md`, `docs/reports/swarm-esp-now-flight-report.html` | after `cd4aae0` |
| Swarm user guide and report | `docs/user-guide/swarm.md`, `docs/reports/swarm-report.html` | `b8c844d`, `bb8e4a8` |
| Swarm: two drones on one system ID on one link detected (ID CONFLICT, commands blocked) | `GCS/swarm_engine.py` `_check_seq`, `tools/swarm_dup_id_check.py` | `7a5abba` |
| Swarm: **Set ID** button, flight-controller RESTARTED warning / alarm, WDG flagged, telemetry re-requested after a restart | `GCS/swarm_engine.py`, `GCS_Project/swarm_window.py`, `tools/swarm_setid_check.py` | `8f13b4d` |
| Swarm: parameter writes retried until confirmed | `GCS/swarm_engine.py` `param_set` | `3931b8d` |
| Real-hardware bench status (IDs, restarts, ESP32 power) | `docs/current-issues.md` | this commit |

Test results at the time of writing:

- `tools/vehicle_selector_check.py`: 43/43.
- `tools/sitl_interface_flight.py`: VTOL 27/27 and Copter 32/32, each flown twice.
- `tools/copter_function_test.py`: 57/57.
- `tools/battery_display_check.py`: 12/12.
- `tools/companion_heartbeat_check.py`: 8/8.
- `tools/swarm_check.py`: 27/27 (three ArduCopter SITL drones).
- `tools/run_swarm_sitl.py` (+ `SWARM_SITL.bat`): operator's launcher for N simulated drones on one
  UDP port (Windows uses Mission Planner's cygwin ArduCopter build from
  firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable/, saved as ArduCopter.exe).
  Tested on Linux: Swarm window connects, arms, takes off, lands; Ctrl+C stops all. Not yet run on Windows.
- `tools/swarm_ack_check.py`: 8/8 (lost commands / lost replies / refusals, one SITL drone, no GUI).
- `tools/swarm_dup_id_check.py`: 7/7 (two SITL drones both on ID 1 on one link: flagged in 0.6 s, Arm refused, neither arms; one drone at 10 % loss never flagged).
- `tools/swarm_ddlmesh_flight.py`: 22/22 (3 ArduCopter SITL drones, full mission over an EMULATED DDLmesh network: AB air unit per drone multicasting to 224.0.0.1:1024 from its own IP, serial stream cut into datagrams wherever it falls (~107 split messages per drone), 25 +- 15 ms mesh latency, 1 % loss each way, ground node echoing 5 % + status packets; GCS on the Swarm window's multicast link. One link, air unit per drone named, ground node ignored, readiness OK, upload 2.6 s + read-back identical, Arm/Auto/all waypoints/RTL ALL, landed 0.0 m from home; no ID conflict, separation alarm or LINK LOST; 0 addressed messages at another drone's unit; .tlog saved. Radio figures are assumptions, not DDLmesh specs).
- `tools/swarm_mcast_link_check.py`: 20/20 (no SITL, no GUI: DDL radios link, multicast AND radios sending straight to the PC; messages split over 2 packets from 2 radios interleaved all arrive (a shared parser keeps 1 of 80); stale half message dropped; unlisted ground radio ignored; command only to its drone's radio; end to end on loopback multicast: 2 air radios + echoing ground radio, both drones on one link, no conflict, Arm drone 2 ACCEPTED, only radio 2 got it).
- `tools/swarm_formation_flight.py`: 21/21 (3 ArduCopter SITL drones, shared UDP link, 2 % loss: refused on the ground and for a too-tight shape; V formed in ~8 s, FOLL_* read back; 120 m square at 5 m/s: turning V settled median 0.5 m / 90 % 1.4 m, each 90 deg turn re-formed in ~18 s (worst ~47 m mid-turn); compass-fixed V median 0.5 m, 90 % 1.3 m, worst 2.9 m all the way round; Stop -> BRAKE; leader radio silent -> auto stop in ~3.6 s, followers BRAKE; RTL ALL home; no separation alarm). Regression after it: swarm_check 27/27, swarm_ddlmesh_flight 22/22, swarm_cams_check 29/29, swarm_udp_link_check 14/14, wheel + spin width PASS.
- `tools/swarm_spacing_check.py`: 43/43 (no SITL, no GUI: give-way for every mode pair, away points, stations / no crossing paths, transit heights, staged order, look-ahead incl. take-off cap; ADS-B routing never sends a drone its own position: own link, shared link, DDL radio, two drones behind one radio; no traffic low or landing at home; keep distance through the engine with fake commands: move / wait / head-on move / last-resort brake / resume / never RTL-LAND-LOITER-AVOID-formation-ground).
- `tools/swarm_spacing_flight.py`: 37/37 (3 ArduCopter SITL drones standing 3 m apart; D1 alone on link A, D2+D3 sharing link B, 2 % loss; AVD params read back; staged take-off D3 -> D2 -> D1 (D1 auto-disarmed while waiting and was re-armed); each drone's own ADS-B list: D1 holds 2+3, D2/D3 hold only 1; spread out line 15 m (15.0 / 15.2 m); D2 sent onto D1 -> D2 steps back, D1 untouched; a mission through a hovering drone -> it moves 17 m aside, mission never stops; two missions head-on -> D2 moves aside at once and resumes, closest 12.9 m; keep distance off -> AVOID_ADSB separates them (>= 4.8 m) and both missions finish; RTL ALL at homes 3 m apart with no AVOID_ADSB; no internal errors).
- `tools/swarm_cams_check.py`: 29/29 (camera screen, incl. five silent pods: window responsive, all give up in 2 s; Cams button, only pictures in the window, 5 cameras, live ones shown / others under Waiting, pin = big + others in the bottom-right corner, hover controls and auto-hiding settings bar, feeds coming and going re-arrange it, 6 layouts + 3 spacings, set-up saved, photo/record, switch off, close stops streams, a real file through CameraThread).
- `tools/swarm_udp_link_check.py`: 14/14 (now also the multicast page) (Swarm link bar: UDP listen with Listen IP, UDP send to IP; defaults shown + "default" button; bad addresses refused; a simulated mesh node relaying 2 drones via send-to-IP and 1 via listen-on-127.0.0.1; 1280 px window stays 1280 with two links).
- `tools/swarm_lora_link_check.py`: 28/28 (no SITL; LoRa-like link, 3 drones on own IDs never flagged, also with restarts every ~15 s, damaged / re-framed repeats, swapped frames, link stalls; corrupt heartbeats ignored; real duplicates still caught: clean link 1-23 s, LoRa 46-73 s; <= 12 stream requests a minute on LoRa).
- `tools/swarm_setid_check.py`: 15/15 (two SITL drones on ID 1 with saved params, reconnecting bridge: Set ID refused during conflict; renumber 1 -> 2 alone; both on again = two cards, Arm drone 1 arms only B; power-cycle drone 2 twice = RESTARTED warning then alarm; WDG text = fault).
- `tools/swarm_height_battery_check.py`: 39/39 (flight log files saved and closed; simple cards; battery fail-safe plan + Apply fail-safe sets it, RTL then LAND in SITL; pure helpers + 3 SITL drones ~6 m apart with home heights 520/515/510: no false separation alarm at 10/15/20 m, real one still fires "(above take-off)"; SIM_BATT_VOLTAGE drop gives low then CRITICAL per-cell alarm; readiness battery fail-safe notes).
- `tools/swarm_stream_check.py`: 5 runs, 3 SITL drones on one link at 3 % loss: every drone gets EKF, fix, home, position and battery within 90 s. Before `SwarmEngine._check_streams` (per-message watch + re-request) 4 of 6 runs left a drone without GPS or EKF status for good (its one SET_MESSAGE_INTERVAL lost), so Arm was refused.
- `tools/swarm_radio_diag_check.py`: 8/8 (FC silent vs radio lost, GCS-ID 254 warning, Apply fail-safe keeps the link, stuck serial port).
- `tools/swarm_copter_only_check.py`: 14/14 (copter + QuadPlane on swarm links: VTOL shown, never commanded).
- `tools/swarm_plan_check.py`: 17/17 (Plan screen, 3 drones: copy route, spacing check + fix, Upload all over 3 % loss, read-back, flight on 20/25/30 m).
- `tools/swarm_esp32_sim.py`: 23/23 (three drones, ESP32 demo kit model; STALE 182 m, LOST 230 m).
- `tools/swarm_mission_flight.py`: 21/21 (two drones, missions, one emulated ESP-NOW serial link, 2 % loss).
- `tools/button_audit.py` phase A: 75 buttons, 0 errors.

---

## 2. Design decisions (and why)

### Swarm window

- **A separate top-level window**, opened by the fifth header tab, not a view inside
  the main window (see §0 for the open question). Closing it hides it; links and
  alarms keep running. `shutdown()` runs only when the GCS closes.
- **Its own links, separate from the header connection.** The single-drone path
  (`MavlinkThread` + `Bridge`) was left untouched so the swarm cannot break it.
- **Drones are told apart by SYSID**, not by link. A link may carry several drones (a
  shared radio or Wi-Fi). Every drone needs a unique `MAV_SYSID`; a duplicate is shown
  as ID CONFLICT and commands to it are refused.
- **Every command names one target and waits for that drone's ACK.** Group commands are
  a loop over the ticked drones, never a broadcast (target 0).
- **Altitudes are staggered** (base + step per drone, over the whole selection) for
  takeoff and RTL, so drones never climb or return at the same height.
- **One confirmation per group command**, after every drone has been checked; Disarm
  is refused for an airborne drone.

### VTOL / Copter interface selection

- **Three separate state fields** on `GroundControlStation`:
  - `detected_vehicle_type` (`"vtol"`, `"copter"`, `"unsupported"` or `None`) comes from the HEARTBEAT and is **authoritative for commands**;
  - `selected_interface` is what is displayed;
  - `selection_mode` is `"auto"` or `"manual"`.
- **A manual choice is tied to a vehicle.** `_manual_vehicle_id = (sysid, mav_type)` is recorded at the click. A re-dial of the same aircraft keeps the manual choice; a different aircraft returns to automatic. A manual choice made with nothing connected counts as "no vehicle", so the first connection always goes automatic.
- **Plane and QuadPlane both map to the VTOL interface.** A QuadPlane usually reports `MAV_TYPE_FIXED_WING`, and plain ArduPlane uses the same mode table. Every multirotor MAV_TYPE (2, 3, 4, 13, 14, 15, 29, 35, 43) maps to Copter. Anything else is `"unsupported"`, and no interface may fly it.
- **Mode numbers always come from the interface's own table** (`VEHICLE_PROFILES[iface]["modes"]`), never a global table. Plane and Copter numbers overlap with different meanings: 20 is QLAND on Plane and GUIDED_NOGPS on Copter.
- **The command lock is enforced twice:**
  1. `GroundControlStation.flight_command_allowed()` in the GUI (buttons disabled, a log line);
  2. `MavlinkThread._interface_refusal()` at send time, against `bridge.state["vehicle"]`.

  Every flight command passes `interface=` to the queue.
- **Disarm is never locked.** It is safe for every airframe and must always be one click away.
- **Selecting an interface never writes to the flight controller.** It changes the display only.
- **The map icon shows the detected airframe when one is known**, even while the other interface is previewed. It is live telemetry of a real aircraft.

### Look and feel

- The header has exactly one red control (Arm). Gold means "this is the one that is up". The interface-mismatch warning uses amber (`INTERFACE_WARN`), so it never competes with Arm.
- Top-level windows use `dark_window_css()`, never a bare `background-color` stylesheet. A bare declaration cascades into `QMessageBox`es, whose text keeps the platform colour (black on light-mode Windows).

---

## 3. Pitfalls found the hard way

### Files and code

- **`GCS_Project/gcs_frontend_pyqt6.py` uses CRLF line endings.** Editing it with Python `open(..., 'r')` and writing it back converts the whole file to LF, and the diff becomes all 11 000 lines. Edit in binary mode, or check `git diff --stat` before committing. The other source files are LF.
- **A column flexbox stretches small images** in the artifact/report pages; use `align-self: flex-start`. (This matters only for generated HTML reports.)
- **`value or default` treats `0.0` as missing.** A perfect 0.0 error was once scored as a failure. Test with `is None`.

### ArduPilot / SITL

- **ArduCopter 4.7 renamed `WPNAV_SPEED` to `WP_SPD`** (now in m/s). Expect other `WPNAV_*` names to move as well. The GCS reports a write to a missing name as failed, which is correct.
- **AltHold, Loiter, PosHold, Stabilize (Copter) and QLoiter, QHover (VTOL) take the RC throttle stick as the climb rate.** SITL with no transmitter holds the throttle at minimum, so these modes descend to the ground. The SITL test tools feed SITL's RC input (UDP 5501) with SITL's own channel values and only move the throttle. Never change the other channels: channel 5 (Copter) or 8 (Plane) is the flight-mode switch.
- **A copter on the ground refuses AUTO** without a TAKEOFF mission item ("Auto: Missing Takeoff Cmd"). The tested flow is the Takeoff button, then Auto.
- **Smart RTL retraces the path backwards.** Its first leg can lead away from home.
- **At the end of a mission ArduPlane switches itself to RTL.** In the dataflash `MODE` messages, `Rsn 8` is mission end and `Rsn 2` is GCS command; use the reason to attribute a mode change.
- **A flight controller on USB with no flight battery still reports
  battery numbers.** Its monitor reads ~0 V, but the current sensor's offset
  shows as a few amps, and "remaining" (capacity minus integrated mAh) stays
  at 90-100 %. This was seen on real hardware: "Battery 91 %, Current 1980 mA"
  with only the FC on the PC. `mavlink_thread.battery_present()` now treats
  < 2 V (a flat 1S cell still reads ~3 V) or 65.535 V (UINT16_MAX, not
  measured) as no battery. Battery %, volts and current then show `--`, and
  the pre-arm check says "No flight battery detected". The check is
  `tools/battery_display_check.py`.
- **Not every heartbeat on the link is the vehicle.** A companion computer
  (MAV_TYPE 18 ONBOARD_CONTROLLER), gimbal, camera, ADS-B or smart battery
  sends HEARTBEATs with the vehicle's system ID. The Bridge used to believe
  all of them. This was seen on real hardware: a copter showed
  "MAV_TYPE 18: not supported" and mode "Mode(0)", with every control
  locked. `mavlink_bridge.is_autopilot_heartbeat()` now filters them, and
  `connect()` waits for the flight controller's own heartbeat, then locks
  `target_component` and `_autopilot_comp` to it. Other devices are listed
  once in the log ("Also on the vehicle link: ..."). If only such devices
  answer, Connect fails and names them. The check is
  `tools/companion_heartbeat_check.py`, which reproduces the bug on the old
  code.
- **ArduPilot 4.7 renamed the swarm-critical parameters.** `SYSID_THISMAV` is
  now `MAV_SYSID`. Copter's `RTL_ALT` (cm) is now `RTL_ALT_M` (m), while the
  QuadPlane uses `Q_RTL_ALT`. The GCS-loss fail-safe is `FS_GCS_ENABLE` on
  Copter but `FS_GCS_ENABL` on Plane. `MAV_GCS_SYSID` defaults to 255, so a
  fresh drone's GCS-loss fail-safe does not count this GCS (254) until
  Swarm → Apply fail-safe sets 254–255. `swarm_engine.READINESS_PARAMS`
  tries the new name first.
- **Swarm pitfalls found in testing:**
  - links opened in parallel once shared an ID, which credited a drone to
    the wrong link; IDs are now taken under a lock;
  - armed state reaches the GCS in the 1 Hz heartbeat, so act on the GCS's
    own ARMED, not an external observer's;
  - separation limits set exactly at the altitude stagger flicker on
    centimetre noise, so alarms clear only after 3 s clear.
  - on the user's Windows PC (1920 px wide, display scaling on top of the
    GCS's own `QT_SCALE_FACTOR` 1.2) the window is only ~1280 logical px
    wide: two fixed 330 px side panels and a fixed 130 px log left the map
    small. The panels are now QSplitters sized as a share of the width, and
    the map's buttons (zoom, Fit all drones, download, street/satellite) are
    one column at the top right. The event log sits under the map only (side panels
    full height), at the operator's request. Test layouts at 1280×680.
  - the mouse wheel used to change Swarm number boxes while the operator
    scrolled the panel (seen on Windows: separation 10 -> 82 m, RTL 30 -> 139 m).
    `SafeSpin` / `SafeCombo` take the wheel only after a click. The window's
    `* { background }` rule also broke the native spin arrows; `_spin_css()`
    draws them. Check: `tools/swarm_wheel_check.py`.
  - do not add right padding to a QSS-styled spin box for its buttons: the
    style sheet already keeps the text clear of them, so the space is
    reserved twice and Windows fonts clip the value ("10 r"). Box widths come
    from the widest value (`_fit_width`). Check: `tools/swarm_spin_width_check.py`.
  - a copter TAKEOFF with no position (lat/lon 0, 0: the swarm upload adds one, missions
    read back carry one) was drawn at 0, 0 on the Plan and Data maps, with the dashed
    path line running off the map from it. Draw only `waypoint_drawn()` items
    (on the path AND placed). Check: `tools/takeoff_marker_check.py`.
  - real hardware (2026-11-23): two drones on one ESP32 ground station, BOTH on system ID 1:
    one card, and 'Arm drone 1' armed both. Same ID + comp + type on one link defeated the old
    heartbeat-based conflict check. `SwarmEngine._check_seq` now flags it from any of: heartbeats
    > 1.5/s, same packet number with different payload, packet counter jumping backwards (exact
    repeats ignored). Drones booted together count in lockstep, so the counter alone is not
    enough. Removing a link clears its conflicts. Check: `tools/swarm_dup_id_check.py` (7/7).
    Compare only within a burst: after > `SEQ_GAP_S` (0.7 s) of silence the comparison restarts,
    or a drone back from out of range is flagged (seen in swarm_esp32_sim).
  - real hardware (2026-12-02): three drones on their OWN IDs on a LoRa ground module (COM6,
    ~3 msg/s for all three). Drones 1 and 3 flagged ID CONFLICT ("13% backward jumps"), drone 2 by
    ONE heartbeat claiming MAV_TYPE 74; all blocked. LoRa modules keep short runs of packets with
    seconds dropped between them and send runs back to back, so two packets arriving together can
    be 129-255 apart in the counter = "backwards" mod 256. Now (`_check_seq` / `_check_clock`): the
    counter (back-steps, same-number clashes) is compared only between packets the drone's own
    `time_boot_ms` puts < 0.5 s apart; new sign = two uptime clocks under one ID (time_boot_ms drops
    > 1 s below the highest and comes back, 6x in 60 s); heartbeat-rate window 30 s; exact-repeat
    memory no longer cleared by gaps (`SEQ_GAP_S` gone). A heartbeat with an undefined MAV_TYPE /
    autopilot is ignored (logged once), and a different comp/type must repeat 3x in 60 s.
    `_check_uptime` skips 'RESTARTED' while two clocks are seen. Check: `tools/swarm_lora_link_check.py`
    (18/18, no SITL: simulated FCs + LoRa model on a fake clock; the old code fails 7). The SITL
    tests (`swarm_dup_id_check`, `swarm_setid_check`, ...) were NOT re-run (no SITL in that container).
  - same LoRa bench, next day (2026-12-03): drones 1 and 3 flagged by "the same packet numbers arrive
    with different contents (3 times)", and all three drones LINK LOST together every 12-14 s. The
    clash counter only reset after 40 clock-checked steps, so on a slow link 3 clashes piled up over
    minutes; and since the repeat memory is no longer cleared on gaps, a drone that RESTARTS sends
    the same numbers at the same uptimes again (= clash). Now a clash needs both copies received
    < 2 s apart, and >= 5 clashes making >= 25 % of the time-stamped packets in 30 s (twins clash on
    most packets; a damaged repeat with a rebuilt checksum now and then does not). Repeats are compared
    by field values (re-framed MAVLink 1/2 copies are repeats). A copy (same number + message + uptime)
    is kept out of the counter and clock checks. The counter sign now counts ANY non-forward step
    (repeat or back 1..127) between packets < 0.5 s apart by the clock and < 2 s apart on arrival
    (twins switched on together have near-equal counters). Stream re-requests on a link slower than
    20 msg/s go one at a time, at most one per 5 s per link (was ~30/min into a half-duplex radio).
    Every swarm link is recorded to `LOG_DIR/swarm_<stamp>_link<n>_<conn>.tlog` from opening (written
    by `SwarmLink._rx_loop`; pymavlink's own logfile is skipped on UDP). Check:
    `tools/swarm_lora_link_check.py` 28/28 (old code fails 7 of the new cases).
  - same bench, later: one FC rebooting every ~33 s, unnoticed (same ID, card carried on).
    Now `_check_uptime` watches time_boot_ms (restart = stays > 3 s lower for 3 msgs / 1.5 s,
    so two clocks on one ID don't count), logs RESTARTED, alarms on 2 in 5 min, flags WDG /
    Internal errors texts. A restarted FC forgets SET_MESSAGE_INTERVAL: heartbeats with no
    time-stamped telemetry for 4 s -> streams re-requested (else its card froze).
  - Set ID (`SwarmEngine.set_system_id`, button in SWARM READINESS): refused on conflict /
    armed / ID in use. ArduPilot 4.7 SITL applies MAV_SYSID at once and answers PARAM_VALUE
    under the NEW ID (waits on both keys); older firmware answers under the old ID -> reboot
    (MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, untested: no pre-4.7 SITL here). SITL 'reboot' just
    exits, so tests power-cycle the process instead (no -w / --sysid so params persist).
  - real hardware (2026-11-23, ESP32 bridge on COM3): drone LOST while the link still carried
    ~3 msg/s = the two ESP32s' heartbeats (system 254 / comp 68 ground, system 1 / comp 68
    air). So the FC stopped reaching its air ESP32 (wiring / baud / power), not the radio
    link and not Apply fail-safe (its log lines were absent; it only writes 3 params).
    Now: the engine tracks non-autopilot heartbeats per system ID (`radio_age`), the card and
    alarm say 'FC silent, its radio is still heard'; a device on the GCS's ID 254 is warned
    about; serial writes time out (1 s) and pymavlink's swallowed write error is raised.
    Check: `tools/swarm_radio_diag_check.py` (8/8).
  - Swarm link bar (2026-12-07, user request): UDP listen takes a Listen IP (default 0.0.0.0) as well
    as the port, and a new "UDP send to IP (mesh / bridge)" sends to one node (udpout, default
    192.168.2.1:14550 = DroneBridge ESP32 AP). Each UDP page shows "default IP : port" (a flat
    button that restores it). `swarm_window.udp_connection()` validates and builds the link string.
    The link chips now sit in a sideways-scrolling area with short names ("to IP:port",
    "listen :port"): with the longer fields, two chips made the window 1392 px wide, more than the
    operator's 1280. Combo indexes changed: 0 UDP listen, 1 UDP send, 2 TCP, 3 Serial.
  - Swarm multicast link (2026-12-07, user request, from the team's `mavlink_mcast_relay_multi.py`):
    air DDL radios multicast MAVLink to 224.0.0.1:1024 on the laptop Ethernet (192.168.1.6); the
    uplink is unicast to each air radio's IP (192.168.1.12 / .13) on the same port. `GCS/mcast_link.py`
    `MulticastLink` is a pymavlink-like connection (`mav`, `recv_match`, `close`, `port`,
    `portdead`) used by `SwarmLink.open` for `mcast:G:P?iface=I&radios=a,b`. One MAVLink parser PER
    RADIO IP (radios split messages over two UDP packets; one shared parser garbles interleaved
    drones - in the test 1 of 80 survive), reset after 1 s quiet. sysid -> radio learned from
    traffic; a message with target_system goes only to that radio (mav.send is wrapped to note the
    target), anything else to every radio. With a radio list, other sources (ground radio echo) are
    ignored and noted once. Combo indexes now: 0 UDP listen, 1 UDP send, 2 multicast, 3 TCP, 4 Serial.
    Not yet tried on the real DDLs (Windows: join on the PC IP; `SIO_UDP_CONNRESET` via _harden_udp).
    First bench try (2026-12-08): multicast link opened, joined, 0 msg/s, no drone - while Mission
    Planner connected with UDPCI (UDP client) to the radio on port 1024. So the radios answer a
    unicast client (= our "UDP send to IP"), and/or the Windows firewall blocks python.exe for
    inbound multicast. Every swarm link now logs ONE warning after `SwarmLink.SILENT_WARN_S` (10 s)
    with nothing received, with what to check for its link type (`_silence_hint`). MulticastLink
    ignores packets from its own PC IP (loopback echo).
    CORRECTION from the user (2026-12-08): the relay script's description is wrong for the bench -
    the air units' destination is the PC's static Ethernet IP 192.168.1.6 (port 1024), i.e. they
    send UNICAST to the PC; .12/.13 were not their addresses. MulticastLink's socket is bound to
    port 1024 on all adapters, so it receives that too. Changed: link renamed "DDL radios (multicast
    or to this PC)"; Air radios default EMPTY (every sender counts, each named in the log); group
    join failure is a note, not an error; on Windows the port is bound with SO_EXCLUSIVEADDRUSE so a
    Mission Planner UDPCI / relay holding 1024 makes the link refuse to open with that reason (shared
    ports silently split unicast between programs). `swarm_mcast_link_check.py` 20/20 adds the
    unicast-to-PC case and the port-in-use case.
    Second bench try (same day): the renamed link opened fine (so port 1024 was free) and still
    received nothing. With Air radios EMPTY the link sends nothing (no radio known), and radios that
    only answer a client (Mission Planner UDPCI) never start. Fix on the bench: Air radios = the IP
    typed into Mission Planner's UDPCI. The 10 s silence hint now says exactly that when the list is
    empty and nothing was heard. Still to learn from the user: that IP (ground or air unit?).
  - Formation flight (2026-12-10, user request): followers in ArduCopter FOLLOW mode (mode 23).
    `GCS/swarm_formation.py` (no Qt): shapes v / line / abreast / echelon_right / echelon_left /
    grid as (forward, right, up) offsets, follower k k x height step above the leader;
    `slot_conflicts` (same rule as the separation alarm); `follow_params` (FOLL_ENABLE first, then
    FOLL_SYSID, FOLL_OFS_TYPE 1 = turns with leader / 0 = compass-fixed, FOLL_OFS_X/Y, FOLL_OFS_Z =
    -up (positive is BELOW), FOLL_ALT_TYPE 1, FOLL_YAW_BEHAVE 2, FOLL_DIST_MAX 150); `slot_error`.
    Engine: `formation_start` (refused unless armed + airborne >= 3 m copters and a safe shape;
    param_set each FOLL_* with confirmation; leader GLOBAL_POSITION_INT at 10 Hz; followers FOLLOW
    urgent), `formation_stop` (BRAKE), `_relay_leader` (the leader's own GPI frame, sysid intact,
    via SwarmLink.send_raw to each follower's link/radio), status in snapshot["formation"].
    Window: FORMATION section after RETURN ALTITUDES; `_formation_tick` auto-stops on leader LOST or
    a separation alarm with a formation drone. SITL findings: ArduCopter 4.7 SITL: WP_SPD 10 m/s,
    WP_ACC 2.5, FOLL_POS_P 0.1. On straight legs a follower holds its slot within ~0.3 m at 3 and
    5 m/s; the error comes from TURNS when the shape turns with the leader (slots swing 20-30 m round
    the leader; 70 m legs never re-formed: median ~20 m). WP_ACC 5 or FOLL_POS_P 0.5 did not help.
    Hence the "Shape turns with the leader" option (off = FOLL_OFS_TYPE 0). Test:
    `tools/swarm_formation_flight.py`.
  - Keeping the drones apart (2026-12-11, user request: "maintain distance ... even if they are
    placed close on the ground"; "implement every possible logic to be on the safe side"). Rules in
    `GCS/swarm_spacing.py` (no Qt): `classify` (emergency RTL/SMART_RTL/LAND/AVOID_ADSB/THROW; pilot
    modes; formation = FOLLOW or member; mission AUTO/CIRCLE; idle GUIDED/BRAKE; anything else
    unknown = never moved), `give_way` (rank: idle gives way to mission; tie -> higher ID; only
    mission ('wait') and idle ('move') can act; None = alarm only), `away_point` (other holding:
    radially away to spacing+2; other moving > 1 m/s: sideways out of its track on the mover's side;
    on the track / same spot: by ID), `predicted_gaps` (closest gaps within LOOKAHEAD_S 6 s, minima
    taken separately = conservative), `stopping_helps` (30 s horizon: if the other's path runs
    through the mover's spot, wait -> move), `stations` / `assign` (min total distance = no crossings;
    exhaustive <= 7) / `spread_plan` / `transit_heights` (>= min_v+1 apart, climb only),
    `staged_order` (highest first), `AVOIDANCE_PARAMS`, `traffic_alt_amsl`, TRAFFIC_MIN_ALT_M 8,
    TRAFFIC_HOME_M 15. Engine: `goto` (GUIDED + SET_POSITION_TARGET_GLOBAL_INT rel-alt, sent twice),
    `takeoff_staged` (re-arms a drone that auto-disarmed while waiting; RTL/LAND/Disarm -> `staged_stop`),
    `spread_out` (idle airborne drones only), `spacing_tick` (2.5 Hz from SwarmThread; GUARD_COOL_S 2,
    clear 3 s with x1.3 hysteresis, hands-off after the mode is changed by someone else; last resort:
    already inside the limits -> the moving right-of-way drone brakes too), `apply_avoidance`
    (disarmed only), `traffic_tick` (ADSB_VEHICLE from 254, ICAO 0xA00000+sysid, emitter 14, flags
    0x1F). TRAFFIC SAFETY RULE: a drone must never receive its own position (SITL: it avoids itself
    for ever, even with ADSB_ICAO_ID and a reboot), so `SwarmLink.heard` = every FC ever heard on a link,
    `MulticastLink.radio_sids` = per radio; traffic about X never goes on a route X was ever heard on;
    a route where any armed drone is < 8 m or landing near home gets nothing. Window: SPACING section
    (Keep distance, Spacing + Line/Grid, Spread out, On-board avoidance, Send drone positions, status);
    group('takeoff') goes staged when `closest_ground_pair` < 8 m. SITL findings: 3 s look-ahead
    with BRAKE-first let two head-on missions get to 0.6 m (the right-of-way drone kept coming); fixed
    by stopping_helps + 6 s + cooldown 2 s -> 12.9 m. AVD head-on (keep distance off) toggled
    AVOID_ADSB/AUTO ~9 times while passing, min ~7 m 3-D; AVD recovery into GUIDED HOLDS (target lost).
    Landing at homes 3 m apart with traffic on: AVOID_ADSB/RTL ping-pong -> the near-home exclusion.
    ArduPilot does NOT forward ADS-B to other links; read a drone's own list with SET_MESSAGE_INTERVAL
    246. AVD values: F 10 m / 4 m / 8 s, W 20 m / 6 m / 10 s (F_DIST_Z must stay under the 5 m
    take-off step, or stacked hovering drones "avoid" each other). Head-on AVD alone: min 3.5 m 3-D
    with F 8/4/5, 4.8 m with 10/4/8. Vertical look-ahead stops a taking-off drone at its take-off
    height (`climb_cap` from `_climb_to`): without it keep distance moved D3 aside during a staged
    take-off. Staged take-off resends a take-off lost on the radio (TIMEOUT_NO_ACK, still armed on
    the ground; STAGED_TAKEOFF_TRIES 3): one lost take-off had stopped the sequence.
    Tests: `tools/swarm_spacing_check.py` 43/43 (no SITL), `tools/swarm_spacing_flight.py` 37/37.
    Regression after it (2026-12-11): swarm_check 27/27, swarm_formation_flight 21/21 (keep
    distance on), swarm_ddlmesh_flight 22/22, swarm_cams_check 29/29, swarm_udp_link_check 14/14,
    swarm_lora_link_check 28/28, swarm_mcast_link_check 20/20, swarm_ack_check 10/10,
    swarm_dup_id_check 7/7, swarm_setid_check 15/15, swarm_stream_check 5/5, swarm_radio_diag_check
    8/8, swarm_copter_only_check 14/14, swarm_height_battery_check 39/39 (its drones stand 6 m
    apart, so their take-off is now staged: the test accepts "take-off"), swarm_plan_check 17/17,
    swarm_mission_flight 21/21 (no keep-distance action in either), wheel + spin width PASS.
    Container needs: arduplane + quadplane_gcs.parm (copter_only), `pip install pyserial` (radio_diag).
  - Swarm camera screen (2026-12-10, user request): `GCS_Project/swarm_cams.py`, opened by "Cams"
    at the top right of the Swarm window (`SwarmWindow.open_cameras`, closed by its shutdown).
    Camera SLOTS (not drones/radios): 5 by default (up to 12), each name + address (IPv4 = MT11
    `rtsp://IP:8554/video1`, URL, file or USB number) + optional drone (colour, height, battery on
    the tile). One frontend `CameraThread` per camera (factory injectable for tests); `CamSlot`
    retries every `RETRY_S` (5 s) after a failure, a live picture with no frame for `STALE_S`
    (3 s) leaves the grid. Live cameras in the grid (`layout_rects`: auto = biggest 16:9 picture,
    focus = 1 large + others, cols1/2/3, row; gaps tight/normal/wide 2/6/14 px), the rest in the
    side list with their last message, Retry and Switch off. Photo/Rec per tile + all, to
    camera_captures/swarm/. Closing the window stops all streams; stopped threads still inside
    FFmpeg are kept referenced (`_RETIRED`). Settings in GCS_Project/swarm_cameras.json
    (gitignored; SWARM_CAMS_CONFIG overrides). Check: `tools/swarm_cams_check.py` 21/21 (simulated
    feeds + a real file through CameraThread). Not yet tried with real MT11s.
    Reworked the same day at the user's request ("like Microsoft Teams"): no side column and no
    fixed toolbar - the window is only the pictures (CamGrid is the central widget). Cameras without
    video are not shown; they are under "Waiting (n)" (a QMenu: retry / switch on-off). Pin (button
    or double-click) = focus layout: pinned picture fills the window, the others 160-320 px wide,
    stacked up from the bottom-right corner OVER it (raised). Hover: each tile's Pin/Photo/Rec/Off
    (enter/leave); the settings bar (count, layout, spacing, Photo all, Record all, Waiting, Set up)
    floats at the top, shown on any mouse move in the window (app-wide event filter while shown),
    hidden after BAR_HIDE_S (2.5 s) unless under the mouse or a popup is open. Name tag bottom-left.
    `swarm_cams_check.py` 26/26.
    Bench (same day, Windows): camera window "Not Responding" with 5 cameras configured, none
    streaming. Found: (1) CamSlot._on_finished dropped the last reference to a QThread that can still
    be exiting (finished is emitted just before the thread ends) -> Qt aborts the process; now every
    thread goes to _RETIRED and is purged once not running. (2) OpenCV's FFmpeg open is SERIALISED
    process-wide (one at a time): 5 silent pods = ~25 s before the last gave up, and a working camera
    queued behind them. Now `StreamThread` (own capture thread, replaces frontend CameraThread here):
    `rtsp_probe` first (own socket, OPTIONS -> "RTSP/" within 2 s; parallel, no lock), then empty
    VideoCapture + open(url, CAP_FFMPEG, open/read timeout 5 s) (no MSMF probing on Windows), frames
    shrunk to 1280 wide and <= 20 fps in the thread. Could not reproduce a GUI freeze from the open
    itself here (cv2 5.1 releases the GIL; old cv2 4.8 needs NumPy 1, not installable on Py 3.13).
    Check 29/29 incl. 5 silent pods: GUI pause 62 ms, all give up in 2.0 s with the reason.
  - take-off spots must be further apart than the 10 m horizontal
    separation limit: at 10 m, drones climbing and landing side by side
    trip the separation alarm (seen in the ESP32 simulation's first run).
- **SITL for several drones:** `arducopter -I<n> --sysid <id>`. Ports shift
  by 10 per instance (SERIAL2 = 5762 + 10·n).
- **The QuadPlane SITL parameters fit no battery monitor**, so battery reads `--`. That is correct.
- **The Copter's first Arm is often refused** with "Need Position Estimate" while the EKF settles; it arms about 10 s later.
- A **QuadPlane GCS takeoff in GUIDED** and a **VTOL return** need `Q_GUIDED_MODE 1` and `Q_RTL_MODE 1`.

### Running the GUI headless

- Linux needs `libegl1`, `libgl1`, `libxkbcommon0`, `libnss3` and related packages for PyQt6-WebEngine. Use `QT_QPA_PLATFORM=offscreen` and `QTWEBENGINE_CHROMIUM_FLAGS=--no-sandbox`.
- `win.grab()` captures the main window only. The Plan window and dialogs are separate top-level windows; grab them individually.
- Patch `QMessageBox.question` / `warning` to answer automatically in tests. The GCS uses the static helpers everywhere.

---

## 4. How to test

```bash
QT_QPA_PLATFORM=offscreen python tools/vehicle_selector_check.py      # no SITL needed
```

```bash
./arducopter -w --model quad --home 33.675,72.95,520,0 --defaults copter.parm \
    --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2 &
QT_QPA_PLATFORM=offscreen python tools/copter_function_test.py
```

```bash
./arduplane -w --model quadplane --home 33.675,72.95,520,0 --defaults quadplane.parm \
    --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2 &
QT_QPA_PLATFORM=offscreen VEHICLE=vtol python tools/sitl_interface_flight.py
```

```bash
QT_QPA_PLATFORM=offscreen SITL=/tmp/claude-0/sitl/arducopter PARM=/tmp/claude-0/sitl/copter.parm \
    python tools/swarm_check.py     # starts its own three drones (SYSID 1-3)
```

```bash
QT_QPA_PLATFORM=offscreen python tools/battery_display_check.py      # no SITL needed
```

```bash
QT_QPA_PLATFORM=offscreen python tools/companion_heartbeat_check.py  # no SITL needed
```

The prebuilt SITL binaries come from `firmware.ardupilot.org` (see
[Testing with SITL](development/testing-with-sitl.md), Option D). The GCS
connects on TCP 5762 (SERIAL2) and the test observer on 5761 (SERIAL1).
`quadplane.parm` is ArduPilot's default with `Q_GUIDED_MODE 1` and
`Q_RTL_MODE 1` appended.

---

## 5. Open items

- **No Copter fail-safe page.** Settings → Fail Safe is ArduPlane-only. Its Write is refused unless a VTOL is connected, because Copter's `BATT_FS_LOW_ACT` list differs.
- **The Plan screen is shared** and does not check mission commands against the airframe (`VTOL_TAKEOFF` / `VTOL_LAND` are QuadPlane-only).
- **Not yet tested on SITL:** real fail-safe triggers (RC, GCS or battery loss), serial and UDP links, the camera and gimbal, wind and GPS errors, and a manual VTOL transition command.
- **Swarm phases 1–2 are built** (Swarm tab: fleet, group commands, readiness,
  safety supervisor; `GCS/swarm_engine.py`, `GCS_Project/swarm_window.py`,
  `tools/swarm_check.py`). Still to do: per-drone mission upload from the
  Swarm window, survey area split, and formation flight. The Swarm window has
  only been tested with ArduCopter SITL; a VTOL in the swarm is coded
  (`ACTIONS["vtol"]`) but not flown.
- **Nothing on this branch has flown on a real aircraft yet.**
- **Swarm / multi-drone control** design: The flowcharts and
  the four open decisions (fleet size and types, radio topology, main goal,
  onboard vs GCS logic) are in [`design/swarm-flow.md`](design/swarm-flow.md).
- **No pull request** has been opened from `dev+copter` yet.
