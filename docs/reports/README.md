# Reports and tutorial (HTML)

[← Documentation home](../Home.md)

Self-contained HTML pages: every screenshot and chart is embedded, so each
file opens directly in a browser with no internet and no server. Download or
clone the repository and double-click a file. On GitHub, open the file and use
**Download raw file**, because GitHub shows HTML as source.

| File | What it is |
| --- | --- |
| [`swarm-flight-guide.html`](swarm-flight-guide.html) | **Swarm flight guide (simulation).** Step by step with real screenshots: start three simulated copters (SWARM_SITL.bat), connect them in the Swarm window, make them ready, plan each drone's mission on the Plan screen, Upload all, fly, RTL ALL. Troubleshooting and what changes on real drones. |
| [`hit-gcs-tutorial.html`](hit-gcs-tutorial.html) | **HIT GCS Tutorial.** Basic terms, the screen at a glance, setting up with Mission Planner (simulation and real aircraft), connecting a VTOL or Copter, adding waypoints, and flying the mission step by step. There is a VTOL / Copter switch for the flight steps, plus troubleshooting. |
| [`sitl-flight-test-report.html`](sitl-flight-test-report.html) | **SITL flight test: VTOL and Copter interfaces.** A full sortie per airframe on ArduPilot 4.7.2 SITL, flown twice each (VTOL 27/27, Copter 32/32), with tracks, altitude fidelity and a flight 1 vs flight 2 comparison. |
| [`swarm-report.html`](swarm-report.html) | **Swarm: how it works, and every screen.** How the Swarm window flies several drones (four diagrams), how to operate it, an annotated tour of all 14 sections and a drone card, the window in each state, every screen and section built on dev+copter, and the 27/27 three-drone SITL test results. |
| [`swarm-esp-now-flight-report.html`](swarm-esp-now-flight-report.html) | **Swarm flight over ESP-NOW.** Two ArduCopter SITL drones fly their own box missions at once from the Swarm window over one emulated ESP-NOW link (250-byte packets, 2 % loss): 21/21 checks, ground tracks, altitude and mode timelines, link statistics, findings and screenshots. |
| [`swarm-esp32-simulation-report.html`](swarm-esp32-simulation-report.html) | **Swarm on ESP32 radios, three drones.** The demo kit simulated end to end (ESP32-S3 ground, ESP32 DevKit per drone, PCB antennas, ESP-NOW with distance-based loss): geofenced missions, a range probe to the edge of the link (STALE 182 m, LOST 230 m, fail-safe RTL), 23/23 checks, maps, charts and screenshots. |
| [`swarm-mission-report.html`](swarm-mission-report.html) | **Three-drone swarm mission, planned and flown.** Survey missions planned on the Plan screen, uploaded in one go and flown at once through the GCS over a lossy shared link, with GPS heights 5 m apart: Check, Apply fail-safe, RTL heights, Copy route, Upload all, Arm, Auto, RTL ALL (16/16). Map of routes and tracks, height and separation charts, screenshots, every check. Made with `tools/swarm_mission_report.py` and `tools/build_mission_report.py`. |
| [`swarm-mission-planning-report.html`](swarm-mission-planning-report.html) | **Swarm missions on the Plan screen.** One mission per drone, Copy route, Height layers, Check spacing and Upload all; tested on three SITL drones over a lossy shared link and flown (17/17), with every earlier test re-run. |
| [`copter-function-test-report.html`](copter-function-test-report.html) | **Quad copter functional test.** Every Copter control and safeguard exercised on ArduCopter 4.7.2 SITL (57/57): a coverage table, a flight timeline, results by area, telemetry fidelity, and findings. |

Plain-text summaries of the two test reports live in
[`../development/sitl-flight-report.md`](../development/sitl-flight-report.md) and
[`../development/copter-function-test.md`](../development/copter-function-test.md); the ESP-NOW swarm flight's in
[`../development/swarm-esp-now-flight.md`](../development/swarm-esp-now-flight.md), and the three-drone ESP32
simulation's in [`../development/swarm-esp32-simulation.md`](../development/swarm-esp32-simulation.md).

These pages were also published as private claude.ai artifacts on 2026-11-17/18.
The files here are copies of those versions, so they don't need a claude.ai
account. The pages load their fonts from Google Fonts when online and fall back
to system fonts offline.

They are snapshots of the GCS at commit `6290a83` and before. When the GCS
changes, regenerate them, or note here which version they describe.
