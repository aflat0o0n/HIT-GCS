# HIT Integrated GCS — Documentation

Welcome to the complete wiki for the **HIT Integrated Ground Control Station** — a
PyQt6 desktop GCS for ArduPilot / MAVLink vehicles, with a focus on VTOL / QuadPlane
aircraft.

If you just want to get flying, jump to **[Getting started](getting-started.md)**.
For how the pieces fit together, read the **[Architecture overview](architecture.md)**.

---

## Contents

### Overview
- [Reports and tutorial (HTML)](reports/README.md) — the operator tutorial and
  the SITL test reports, as self-contained pages that open offline.
- [Swarm (user guide)](user-guide/swarm.md) — the Swarm window (copters only): links,
  fleet list, group commands, readiness, safety limits.
- [Swarm flight, step by step](user-guide/swarm-flight-guide.md) — a whole three-drone
  flight in simulation with screenshots: connect, readiness, plan each drone's mission,
  upload all, fly, land.
- [Swarm control design](design/swarm-flow.md) — proposed multi-drone flowcharts
  (not built yet): sortie, architecture, fleet join, group commands, formation, safety.
- [Mesh link design](design/mesh-link.md) — how one shared radio network carries
  several drones: addressing by SYSID, link loss, bandwidth, radio choice.
- [Project memory](memory.md) — decisions, pitfalls found the hard way, how to
  test, and open items. Read this before changing the code, and add to it.
- [Current issues](current-issues.md) — where the real three-drone ESP32 bench
  stands: system IDs (fixed), drones restarting (ESP32 powered from the flight
  controller), receiver, and the path to the first swarm flight.
- [Getting started](getting-started.md) — install, run, and make your first connection.
- [Architecture overview](architecture.md) — the single-process design, and how the
  frontend and backend fit together.

### Frontend
- [Frontend guide](frontend.md) — the PyQt6 GUI: tabs, panels, widgets, map, and
  camera, with links to the source.

### Backend
- [Backend guide](backend.md) — the MAVLink engine (`Bridge`) and the optional
  FastAPI REST/WebSocket service.

### User guide
- [Connections](user-guide/connections.md) — Serial, TCP, and UDP links; SITL and
  real radios.
- [Vehicle selector](user-guide/vehicle-selector.md) — the VTOL / Copter interface
  switch, automatic vs manual selection, and the preview lock.
- [Flight control](user-guide/flight-control.md) — arm, modes, takeoff, go-to, RTL,
  land, VTOL transition, and safety checks.
- [Mission planning](user-guide/mission-planning.md) — waypoints, upload / download,
  mission files, and swarm missions (one per drone, automatic spacing).
- [Swarm flight, step by step](user-guide/swarm-flight-guide.md) — simulation walkthrough
  with screenshots.
- [Parameters](user-guide/parameters.md) — read, filter, edit, and write vehicle
  parameters.
- [Settings & Fail Safe](user-guide/settings-failsafe.md) — the Settings popup and
  the battery / radio / GCS fail-safe page.
- [Maps & offline tiles](user-guide/maps-and-offline-tiles.md) — online / offline
  maps, the tile server, and the tile downloader.
- [Camera & video](user-guide/camera-and-video.md) — USB, RTSP/HTTP, GStreamer,
  snapshots, and recording.
- [Telemetry & HUD](user-guide/telemetry-and-hud.md) — the synthetic horizon, tapes,
  and status readouts.
- [Logging](user-guide/logging.md) — the message log and filters.

### Reference
- [REST API](reference/rest-api.md) — every endpoint of the FastAPI backend variant.
- [Configuration](reference/configuration.md) — `gcs_config.json` and environment
  variables.
- [MAVLink Bridge API](reference/mavlink-bridge-api.md) — the `Bridge` class methods
  and the telemetry snapshot.

### Development
- [Build & packaging](development/build-and-packaging.md) — PyInstaller builds for
  Windows and Linux.
- [Testing with SITL](development/testing-with-sitl.md) — running against a simulated
  vehicle.

### Help
- [Troubleshooting](troubleshooting.md) — common problems and fixes.

---

## External references

This GCS is a MAVLink client for ArduPilot; the upstream projects are the source of
truth for vehicle behaviour:

- [ArduPilot documentation](https://ardupilot.org/ardupilot/) — the flight stack.
- [ArduPlane / QuadPlane](https://ardupilot.org/plane/) — VTOL modes and tuning.
- [Mission Planner](https://ardupilot.org/planner/) — the reference GCS and SITL.
- [MAVLink](https://mavlink.io/) — the messaging protocol.
- [pymavlink](https://github.com/ArduPilot/pymavlink) — the Python MAVLink library
  this project builds on.
