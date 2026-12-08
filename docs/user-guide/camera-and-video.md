# Camera & video

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The Data tab can show a live **camera / video feed** alongside (or swapped with) the
synthetic horizon. It supports local USB cameras, network streams, and GStreamer UDP
feeds — the kind of feed a video transmitter on the aircraft sends to the ground.

Two feeds can run at once: the **main camera**, in the video panel, and a
**background camera**, which plays behind the artificial horizon (see
[The background camera](#the-background-camera-behind-the-horizon)).

> Camera capture uses OpenCV. Install it with `pip install opencv-python` if you want
> video. Without it, the rest of the GCS still works.

---

## Choosing a source

Open the **Camera Source** dialog (`_build_camera_settings_dialog`, gear button on the
video panel) and pick one of the source types below. The background camera uses the
same picker (`CameraSourceForm`) in its own dialog, so both feeds are configured the
same way:

| Source | When to use |
| --- | --- |
| **Auto-detect (default)** | Tries the aircraft's GStreamer feed, then any network URL, then local USB cameras, and uses the first one delivering frames. |
| **USB Camera** | A webcam / capture card by device index. |
| **Network (RTSP/HTTP)** | An IP camera or stream URL. |
| **GStreamer pipeline (UDP)** | A UDP video feed, with a configurable **UDP port** and **codec** (H264 / H265). |
| **Analog camera via CVBS encoder (RTSP)** | An analog camera (e.g. a **TVF 1500**) whose CVBS output goes into a CVBS-to-IP video encoder. See [below](#analog-camera-through-a-cvbs-encoder). |

The default GStreamer pipeline is built by `default_gst_pipeline(port=5600, codec=…)`.

### Analog camera through a CVBS encoder

An analog camera such as the TVF 1500 only has a CVBS (composite) output. A
CVBS-to-IP encoder digitises it and serves it as an RTSP stream, usually H.264.
Pick **Analog camera via CVBS encoder (RTSP)** and fill in:

| Field | What to enter |
| --- | --- |
| **Encoder IP** / **Port** | The encoder's address and its RTSP port (default **554**). You can also paste the full `rtsp://` URL into the IP field, and it is used exactly as typed. |
| **Path** | The stream path from the encoder's manual or web page (e.g. `/stream1`, `/0`, `/live`). Encoders do not agree on this. |
| **User** / **Password** | The encoder's login, if it asks for one. Special characters are escaped for you. |
| **Picture** | **4:3** for a normal analog camera, **16:9** for a wide one, or **As sent by encoder**. |
| **Deinterlace** | On by default. |

The line under the fields shows the exact URL that will be opened, with the
password hidden. The stream opens over TCP like any other RTSP source
(`_force_rtsp_tcp`).

Analog video leaves two artefacts that the GCS removes (`AnalogFrameFixer`, applied in
`CameraThread` before display, photos and recordings):

- **Interlacing.** Each frame holds two fields captured 20 ms apart (PAL), so
  anything that moves shows comb teeth. The deinterlacer blends the fields. It
  costs a little vertical sharpness, so turn it off if your encoder already
  deinterlaces.
- **Non-square pixels.** PAL arrives as 720×576 and NTSC as 720×480, both for a
  4:3 picture. Shown pixel for pixel, the image would be stretched sideways. The
  width is corrected: 720×576 → 768×576, 720×480 → 640×480, and an encoder that
  stretches 4:3 video to 1920×1080 → 1440×1080.

Once its IP is filled in, the encoder is also tried during auto-detect, after any
network URL.

### Auto-detect

Auto-detect (`start_camera_autodetect`) runs a `CameraProbeThread` that tries each
candidate source in turn (`camera_candidates`) with a short per-source timeout and
selects the first that actually produces frames (`_on_camera_found`). If none respond,
it reports so (`_on_camera_none_found`).

---

## The video feed

- `toggle_camera` starts / stops the feed.
- `CameraThread` captures frames from the chosen source and emits `QImage`s, shown by
  `on_camera_frame`; status text comes through `on_camera_status`.
- When OpenCV lacks GStreamer support, `GstProcessReader` launches a `gst-launch`
  process and reads frames from it instead (`cv2_has_gstreamer` / `gst_launch_path`
  detect what's available).

The feed lives in a `CameraView` inside a floating panel, and can be swapped with the
attitude indicator (`swap_views`).

---

## The background camera (behind the horizon)

A second, independent feed can be drawn **behind the artificial horizon**, turning the
instrument into a HUD painted over the view from the aircraft. The attitude ball, pitch
ladder, roll scale, tapes and status strips all stay on top; sky and ground become a
light tint so attitude is still readable without hiding the picture.

The controls sit on the horizon panel's own strip (`HorizonView`):

| Control | What it does |
| --- | --- |
| **⚙** | Opens **Horizon Background Camera** (`_build_hud_camera_settings_dialog`) — the same source picker as the main camera, defaulting to USB index **1**. |
| **BG Cam** / **BG Off** | Connects / disconnects the background feed (`toggle_hud_camera`). |

Notes:

- The video is drawn **upright, not rotated with the ball**: the camera is bolted to the
  airframe, so the picture already banks with the aircraft.
- The two feeds are fully independent — the background camera dropping out never
  disturbs the main video panel, and vice versa.
- Shortly after startup the GCS looks for a second source by itself
  (`start_hud_camera_autodetect`), skipping whatever the main camera already holds open
  (`hud_camera_candidates`) — one device cannot feed two captures. If nothing is found,
  the strip says *No 2nd camera* and the horizon stays blank.
- If the feed is lost or disconnected, the horizon falls back to its blank sky/ground
  rather than freezing on the last frame (`clear_live_background`).

---

## Snapshots & recording

From the camera controls:

- **Photo** — `take_photo` saves a still to `GCS_Project/camera_captures/photos/`
  (filenames are timestamped, e.g. `photo_YYYYMMDD_HHMMSS.jpg`).
- **Record** — `toggle_recording` starts / stops video recording
  (`request_recording_start` / `request_recording_stop` on the camera thread).

---

Related: [Telemetry & HUD](telemetry-and-hud.md) · [Frontend guide](../frontend.md)
