# Camera & video

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The Data tab can show a live **camera / video feed** alongside (or swapped with) the
synthetic horizon. It supports local USB cameras, network streams, and GStreamer UDP
feeds — the kind of feed a video transmitter on the aircraft sends to the ground.

> Camera capture uses OpenCV. Install it with `pip install opencv-python` if you want
> video. Without it, the rest of the GCS still works.

---

## Choosing a source

Open the **Camera Source** dialog (`_build_camera_settings_dialog`) and pick one of:

| Source | When to use |
| --- | --- |
| **Auto-detect (default)** | Tries the aircraft's GStreamer feed, then any network URL, then local USB cameras, and uses the first one delivering frames. |
| **USB Camera** | A webcam / capture card by device index. |
| **Network (RTSP/HTTP)** | An IP camera or stream URL. |
| **GStreamer pipeline (UDP)** | A UDP video feed, with a configurable **UDP port** and **codec** (H264 / H265). |

The default GStreamer pipeline is built by `default_gst_pipeline(port=5600, codec=…)`.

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

## Snapshots & recording

From the camera controls:

- **Photo** — `take_photo` saves a still to `GCS_Project/camera_captures/photos/`
  (filenames are timestamped, e.g. `photo_YYYYMMDD_HHMMSS.jpg`).
- **Record** — `toggle_recording` starts / stops video recording
  (`request_recording_start` / `request_recording_stop` on the camera thread).

---

Related: [Telemetry & HUD](telemetry-and-hud.md) · [Frontend guide](../frontend.md)
