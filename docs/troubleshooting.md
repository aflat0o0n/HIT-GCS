# Troubleshooting

[← Documentation home](Home.md)

Common problems and how to resolve them. Also check the [Log tab](user-guide/logging.md)
— most failures are reported there with the vehicle's reason.

---

## Startup

### `ModuleNotFoundError: No module named 'PyQt6'` (or similar)

Install the dependencies:

```bash
python -m pip install PyQt6 PyQt6-WebEngine pymavlink pyserial
```

On Windows, `HIT_GCS.bat` prints this exact hint when a module is missing.

### "Cannot find the GCS backend"

The frontend expects a sibling `GCS/` folder containing `mavlink_bridge.py`
([`backend_link.py`](../GCS_Project/backend_link.py) looks for it). If you moved or
renamed it, set the override:

```bash
export HIT_GCS_BACKEND_DIR=/path/to/GCS   # Windows: set HIT_GCS_BACKEND_DIR=...
```

### The map is blank

Grey squares mean there are no tiles for that area and none can be fetched right now.
With internet, tiles cache themselves as you pan — just wait a moment. Without it, use
the map's **SAVE** control while you still have a connection to download the area you
will be flying, or pre-load a region with
[`download_tiles.py`](../GCS_Project/download_tiles.py). See
[Maps & offline tiles](user-guide/maps-and-offline-tiles.md). Corrupt tiles can be
cleaned with [`clean_bad_tiles.py`](../GCS_Project/clean_bad_tiles.py).

---

## Connection

### "No heartbeat on '…'"

The engine waited 15 s and saw no heartbeat. Check:

- the **address / port** (SITL beside Mission Planner is usually TCP `127.0.0.1:5762`);
- the **baud rate** for serial links (radios are commonly `57600`);
- that the **vehicle / SITL is powered and booted** — if SITL is still starting, wait
  ~20 s and reconnect;
- that another client hasn't taken the only available seat (see below).

### "Connection lost (no heartbeat)"

The link went quiet for more than 5 s. Check radio range / power, or the simulator
window.

### It won't connect while Mission Planner is open

SITL and telemetry radios usually accept **one** MAVLink client. Connect the GCS on a
**spare port / seat** (e.g. SITL's `5762`/`5763`, or a UDP forward like `14550`), not
the port Mission Planner itself uses. See [Connections](user-guide/connections.md).

---

## Commands

### Arm is rejected

Either a local pre-arm check failed (satellites < 6, HDOP > 2.0, or battery < 20 % —
see [Flight control](user-guide/flight-control.md)) or the vehicle's own pre-arm checks
rejected it. The rejection reason appears in the log / status line. RTK or more
satellites usually clears GPS-related failures.

### A command "rejected (N)"

`N` is the MAVLink `MAV_RESULT` code the vehicle returned (e.g. the mode doesn't accept
the command, or the vehicle isn't armed). Put the vehicle in an appropriate mode
(often GUIDED for takeoff / goto) and retry.

### Mission upload fails / sequence errors

Mission transfer shares the single telemetry link and is queued — don't open a second
connection. On a noisy link, retry; the upload is verified per waypoint. See
[Mission planning](user-guide/mission-planning.md).

### Parameter read is incomplete

A dropped packet can leave the fetch short (`… 950/970 (incomplete - retry)`). Just
**Refresh** again. See [Parameters](user-guide/parameters.md).

---

## Camera

### No video / "camera not found"

- Install OpenCV: `pip install opencv-python`.
- Try **Auto-detect**, or set the exact source (USB index, RTSP/HTTP URL, or GStreamer
  UDP port + codec) in the Camera Source dialog.
- For GStreamer feeds without OpenCV GStreamer support, the app falls back to a
  `gst-launch` process — ensure GStreamer is installed and on `PATH`.

See [Camera & video](user-guide/camera-and-video.md).

---

## Packaging

### Frozen build fails to start / missing module

uvicorn and pymavlink load modules dynamically. The [`gcs.spec`](../GCS/gcs.spec)
already collects their submodules; if you customise the spec, keep the hidden imports.
See [Build & packaging](development/build-and-packaging.md).

---

Still stuck? Capture the [Log tab](user-guide/logging.md) output (**Save**) and the
console output from `python run.py`, which together show the exact failure.
