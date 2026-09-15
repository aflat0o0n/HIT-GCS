# HIT GCS for Android — Implementation Plan

**Status:** proposed, for discussion · **Branch:** `dev-and` · **Date:** 2026-09-15
**Companion file:** [`MEMORY.md`](MEMORY.md) — the running memory / hand-off document.

---

## 1. What we are building

A **fully standalone Android ground control station** for ArduPilot / MAVLink VTOL
aircraft, running on the **SIYI UniRC 10 Pro** handheld. No laptop, no companion PC, no
backend server. The handheld's built-in datalink is the only link to the aircraft.

This is a **rewrite of the UI and a reimplementation of the engine**, not a port. It has
to be, because on Android:

- PyQt6 has no wheels, and **Qt WebEngine does not exist at all** — both existing maps die.
- `cv2.VideoCapture` with DSHOW/GStreamer and the `gst-launch-1.0` subprocess reader have
  no equivalent.
- `pyserial` cannot open a USB radio (that needs the Android USB Host API).

### What the existing codebase gives us

| Asset | How we use it |
| --- | --- |
| `GCS/mavlink_bridge.py` (1111 lines) | **The specification.** Every command's ack handling, every state field, every hard-won workaround is the behaviour our Kotlin engine must reproduce. It is not a runtime dependency any more. |
| `PROJECT_CONTEXT.md` §7, §9 | The colour system and the safety invariants — both carry over verbatim. |
| `tools/*.py` acceptance scripts | Behavioural specs. `plan_screen_acceptance.py`, `vtol_full_flight.py`, `mission_flight_check.py` etc. assert on real SITL state, so they define what "correct" means. |
| `GCS_Project/mt11_protocol.py` | The MT11 pod SDK, verified against the manual. Plain sockets — transcribes to Kotlin directly. |
| `GCS_Project/map_tiles/` | The offline tile pyramid for Taxila / Rawalpindi. Repackaged as MBTiles. |

> **The FastAPI service (`GCS/GCS_backend_service.py`) is now out of scope.** Standalone
> means no HTTP layer. It stays in the repo for the desktop app; the Android app does not
> talk to it.

---

## 2. The link — SIYI UniRC 10 Pro

The UniRC 10 Pro is an Android handheld with an **integrated datalink**, which changes the
transport story completely and in our favour:

- **No USB-OTG work.** No `usb-serial-for-android`, no USB Host API permissions dance.
- MAVLink arrives on a **local network socket** on the handheld. In the SIYI ecosystem the
  air unit, ground unit and payload sit on `192.168.144.x` — corroborated by this repo,
  where the MT11 pod is hard-coded to `192.168.144.25` (SDK `37260`, RTSP `8554`).
- The pod and any aircraft camera are on that same LAN, so **video and gimbal control need
  no extra hardware either**.

> ⚠️ **To confirm before M1.** The exact telemetry endpoint (loopback vs. `192.168.144.12`,
> UDP vs. TCP, and the port) must come from the UniRC 10 Pro manual or a `netstat` on the
> device — not from an assumption. Nothing in this repo documents the SIYI datalink, only
> the pod. This is a safety-relevant detail; we verify it, we do not guess it.
>
> **Mitigation regardless:** the connection screen ships with editable presets, so an
> operator can correct the endpoint in the field without a rebuild. The transport layer
> supports UDP-in, UDP-out, TCP client and TCP server from day one, and a USB-serial
> transport can be added later behind the same interface if a bare radio is ever needed.

---

## 3. Stack

| Concern | Choice | Why |
| --- | --- | --- |
| Language / UI | **Kotlin + Jetpack Compose** | Native perf for a 10 Hz HUD drawn on `Canvas`; best access to sockets, foreground services and hardware. |
| Concurrency | **Coroutines + `StateFlow` / `SharedFlow`** | Maps cleanly onto the existing design: Qt signals → flows; a `Bridge` method that **blocks a thread for the ack** becomes a **`suspend fun` that suspends a coroutine** — identical semantics, and the UI cannot freeze. |
| MAVLink | **`io.dronefleet.mavlink`** (Java, MIT, ardupilotmega dialect) | Avoids hand-rolling a codec. **Fallback:** generate Java bindings from the ArduPilot XML with `mavgen` — full control, no third-party risk. Decided at M1 after a spike. |
| Map | **osmdroid** | Reads our existing `z/x/y` raster pyramid and MBTiles archives natively, offline-first, mature. MapLibre is the upgrade path if vector tiles are ever wanted. |
| Video (later) | **ExoPlayer/Media3**, libVLC fallback | RTSP from the pod. ExoPlayer's RTSP support is adequate for H.264; libVLC is the escape hatch for awkward streams. |
| Persistence | **Room** (missions, params cache, logs) + DataStore (settings) | Standard, testable. |
| DI | **Hilt** | Keeps the engine injectable and the modules testable. |
| Min SDK | **26** (target the handheld's Android version) | Confirm against the device. |

---

## 4. Module layout

Proposed home: **`android/`** at the repository root — it is new *product* code, so it
belongs beside `GCS/` and `GCS_Project/`, not in `files/`. (`files/` keeps planning notes,
memory, and one-off tools, per the standing convention.) **Confirm this before M0.**

```
android/
├── app/                  # Compose UI shell, navigation, DI wiring, foreground service
├── core/
│   ├── mavlink/          # MavlinkEngine (the Bridge reimplementation) + transports
│   ├── model/            # VehicleState, Waypoint, Param, CommandResult, VehicleEvent
│   └── data/             # VehicleRepository, MissionRepository, ParamRepository
├── feature/
│   ├── link/             # connection screen, SIYI presets, link health
│   ├── hud/              # artificial horizon, tapes, compass, status chips
│   ├── map/              # osmdroid map, markers, track, tap-to-go-to
│   ├── plan/             # mission planning
│   ├── params/           # parameter list, filter, edit, write-with-readback
│   └── log/              # message log / events
└── tools/                # tiles_to_mbtiles.py and friends
```

### The engine's shape

```kotlin
interface MavlinkEngine {
    val state: StateFlow<VehicleState>        // replaces Bridge.snapshot(), 10 Hz
    val events: SharedFlow<VehicleEvent>      // replaces events_since(seq)
    val link: StateFlow<LinkState>            // connected / alive / stale

    suspend fun connect(endpoint: Endpoint)   // suspends until heartbeat, like wait_heartbeat
    suspend fun arm(arm: Boolean): CommandResult      // suspends until COMMAND_ACK
    suspend fun takeoff(altM: Double): CommandResult
    suspend fun uploadMission(items: List<Waypoint>): MissionResult  // until MISSION_ACK
    suspend fun setParam(name: String, value: Float): ParamResult    // until read-back
    // …one per Bridge method
}
```

Every `suspend fun` returns the **real** result of the vehicle's acknowledgment. There is
no fire-and-forget path, exactly as in `Bridge`.

---

## 5. Safety invariants (inherited, non-negotiable)

From `PROJECT_CONTEXT.md` §9. These are safety properties, not house style:

1. **Never fake telemetry.** Unknown values render `--`. No placeholders, no interpolation,
   no smoothing that invents data. A stale link shows as stale.
2. **Commands are ack-verified.** Suspend for the real `COMMAND_ACK` / `MISSION_ACK` /
   `PARAM_VALUE` read-back and surface the actual result.
3. **Destructive actions confirm first**, with the real consequence spelled out: Arm,
   Disarm, Takeoff, Go-to, Write mission, Clear on Vehicle, Set Home.
4. **Pre-arm checks compare only real numbers.** Telemetry can legitimately be `--`; a
   comparison against it must not throw mid-flight.
5. **A crash in a UI callback must not kill the app.** The desktop app has
   `_install_crash_guard()` for exactly one reason: the operator must still be able to hit
   **RTL**. Android equivalent: a global uncaught-exception handler plus a Compose error
   boundary that keeps the flight-control bar reachable.
6. **The map must not lie.** Draw only waypoints the vehicle actually holds; clear them only
   on an accepted ack.
7. **Home altitude is AMSL** — it is round-tripped into `DO_SET_HOME` param7.
8. **`source_system` is 254**, never 255.
9. **The link survives backgrounding.** A **foreground service** with a persistent
   notification owns the socket. A GCS that drops the link when the screen sleeps is a
   hazard, not an inconvenience.

---

## 6. Milestones

Each milestone ends with something demonstrable against SITL, then against the real
aircraft. Estimates are engineering effort, not calendar time.

| # | Milestone | Deliverable | Rough size |
| --- | --- | --- | --- |
| **M0** | **Foundations** | Gradle project, module skeleton, Hilt, HIT theme ported from §7 (day/night), app shell with navigation. Installs on the UniRC and shows an empty HUD. | S |
| **M1** | **Link + telemetry** | MAVLink dialect spike + decision, UDP/TCP transports, `MavlinkEngine` RX loop, `VehicleState` flow, stream-rate requests, heartbeat/stale detection, foreground service, connection screen with SIYI presets, raw telemetry readout. **Confirms the UniRC endpoint.** | L |
| **M2** | **HUD + flight control** | Artificial horizon on Compose `Canvas`, speed/alt tapes, compass strip, wind, battery, GPS/sats/HDOP, EKF, VTOL state. Arm/Disarm with pre-arm warnings, mode switch, Takeoff, RTL, Land, Pause/Resume, change speed/alt, VTOL transition — all ack-verified with confirm dialogs. **Fly SITL from the handheld.** | L |
| **M3** | **Map + go-to** | osmdroid, MBTiles offline tiles + `tiles_to_mbtiles.py` converter, street/satellite toggle, vehicle + home markers, flight track, long-press **go-to**, Set Home. | M |
| **M4** | **Mission planning** | Waypoint list and map editing, upload / download / clear (verified), mission start, current-WP highlight, load/save mission files. | L |
| **M5** | **Parameters** | Fetch all, filter, edit, write with read-back confirmation, param metadata. | M |
| **M6** | **Log + polish** | Message log with severity filter and save, CSV flight logging, settings, sunlight-readable pass, landscape layout for the handheld. | M |
| **Later** | **Pod + video** | MT11 SDK in Kotlin (protocol already verified in `mt11_protocol.py`), gimbal pad, RTSP video via ExoPlayer, snapshot/record. Plus fence/rally, and a USB-serial transport if a bare radio is ever needed. | L |

v1 = **M0–M6**. The four features you selected are all in it; M4 and M5 are the long tail.

---

## 7. How we test

1. **ArduPilot SITL** is the primary target throughout. The Android emulator reaches the
   host at `10.0.2.2`, so the engine can be exercised against a real flight stack from the
   first commit — no aircraft, no handheld.
2. **Engine conformance.** `mavlink_bridge.py` is the spec: a per-method checklist
   (ack handling, timeouts, retries, the UDP peer-pinning and mission-sequence fixes it
   already carries) reviewed method by method, with instrumented tests mirroring the
   assertions in `tools/*.py` — which assert on real vehicle state, never on what the code
   was expected to do.
3. **Real hardware** at the end of each milestone: the UniRC 10 Pro against the aircraft,
   bench-first with props off.

---

## 8. Risks

| Risk | Impact | Mitigation |
| --- | --- | --- |
| **UniRC 10 Pro telemetry endpoint unknown** | Blocks M1 | Confirm from the manual / `netstat` on the device. Editable presets and four transport types so the field is never blocked on a rebuild. |
| **Reimplementing 1111 lines of hard-won engine logic** | Correctness, safety | `Bridge` as spec + per-method conformance checklist + SITL suite. Port the *workarounds*, not just the happy path — they exist because something bit us. |
| **MAVLink library fitness on Android** | Rework at M1 | Spike both options at M1; `mavgen`-generated bindings as the no-dependency fallback. |
| **399 MB of tiles on a handheld** | Storage, install | MBTiles (one SQLite file per layer), shipped separately from the APK, on external storage. Note the **XYZ→TMS y-flip** in the MBTiles spec — an easy and invisible bug. |
| **Sunlight readability / glove use** | Field usability | High-contrast day theme from §7, large touch targets, a dedicated landscape layout for the handheld. Test outdoors, not at a desk. |
| **Scope**: four features is a large v1 | Schedule | Milestones ship independently; M0–M2 alone is already a usable flight display. |

---

## 9. Immediate next steps (on your go-ahead)

1. Confirm the app lives in **`android/`** (§4).
2. Get the **UniRC 10 Pro datalink endpoint** — manual, or `netstat -anp` on the handheld.
3. Confirm **Android version / min SDK** and screen resolution of the device.
4. Then: **M0** — scaffold the Gradle project, modules, theme and shell.
