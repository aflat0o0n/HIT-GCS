"""
swarm_cams.py - the Swarm camera screen: several cameras at once.

Opened by the "Cams" button at the top of the Swarm window; a window of its
own, like the Swarm window itself.

  * Cameras are slots, not drones or radios: at least five by default
    (Set up cameras... adds more). Each has a name, an address and, if the
    camera rides on one, the drone it belongs to (for its colour and live
    height / battery on the tile).
    Address: an IP (the UniPod MT11's stream rtsp://IP:8554/video1 is
    assumed), a full URL (rtsp://, http://, a file), or a USB camera number.
  * Like a video call (user request, 2026-12-10): only the pictures fill
    the window. Every switched-on camera is tried all the time; a camera
    sending video gets a picture, the others are not shown (they are under
    "Waiting" in the settings bar, with what they last said, Retry, Switch
    on / off). When a feed starts or stops the pictures re-arrange.
  * Pin a picture (its Pin button, or double-click): it fills the window and
    the others shrink into the bottom-right corner, over it. Unpin: back to
    the gallery.
  * Settings appear on hover: each picture's Pin / Photo / Rec / Off when the
    mouse is on it; the screen's bar (layout, spacing, Photo all, Record
    all, Waiting, Set up cameras) at the top while the mouse moves.
  * Layout: Auto grid (the biggest pictures the window allows), 1 large with
    the others in the corner, 1 / 2 / 3 columns, one row; spacing Tight /
    Normal / Wide. Files go to camera_captures/swarm/ next to this file.
  * Closing the window stops every stream (the radio bandwidth is given
    back, recordings are saved); opening it starts them again.
  * Settings (cameras, layout, spacing) are kept in swarm_cameras.json next
    to this file (or the path in SWARM_CAMS_CONFIG).

Video: one StreamThread per camera (below): OpenCV / FFmpeg with a 5 s open
and read timeout, frames shrunk off the GUI thread. RTSP, HTTP, files and USB
cameras work; GStreamer pipelines are the main camera view's (CameraThread).
"""

import ipaddress
import json
import math
import os
import sys
import time

from PyQt6.QtCore import QEvent, QObject, QRect, Qt, QThread, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QImage, QPainter
from PyQt6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QFrame, QHBoxLayout, QHeaderView,
    QLabel, QLineEdit, QMainWindow, QMenu, QPushButton, QTableWidget, QVBoxLayout,
    QWidget)

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.environ.get("SWARM_CAMS_CONFIG", os.path.join(HERE, "swarm_cameras.json"))
CAPTURE_DIR = os.path.join(HERE, "camera_captures", "swarm")

MIN_CAMERAS = 5
MAX_CAMERAS = 12
MT11_RTSP = "rtsp://{ip}:8554/video1"
# Suggested numbering for MT11 pods on the DDLmesh network: pod of drone N
# at 192.168.1.2N. Change in Set up cameras... to whatever the pods use.
DEFAULT_IPS = [f"192.168.1.{20 + i}" for i in range(1, MIN_CAMERAS + 1)]

LAYOUTS = [("auto", "Auto grid"), ("focus", "1 large, others in corner"), ("cols1", "1 column"),
           ("cols2", "2 columns"), ("cols3", "3 columns"), ("row", "One row")]
GAPS = [("tight", "Tight", 2), ("normal", "Normal", 6), ("wide", "Wide", 14)]
HEADER_H = 0               # the pictures have no title bar (name and controls lie over them)
VIDEO_ASPECT = 16 / 9

RETRY_S = 5.0              # a camera that failed or dropped is tried again after this
STALE_S = 3.0              # no frame for this long: the picture leaves the grid


# ------------------------------------------------------------ pure helpers
def resolve_address(addr):
    """What CameraThread opens: {'kind': 'usb'|'network', 'value': ...}.
    A bare IPv4 is taken as an MT11 pod."""
    a = (addr or "").strip()
    if not a:
        return None
    if a.isdigit():
        return {"kind": "usb", "value": int(a)}
    try:
        ipaddress.IPv4Address(a)
        return {"kind": "network", "value": MT11_RTSP.format(ip=a)}
    except ValueError:
        return {"kind": "network", "value": a}


def default_config():
    return {"layout": "auto", "gap": "normal",
            "cameras": [{"name": f"Cam {i + 1}", "address": ip, "enabled": True, "drone": 0}
                        for i, ip in enumerate(DEFAULT_IPS)]}


def load_config(path=None):
    path = path or CONFIG_PATH
    cfg = default_config()
    try:
        with open(path, encoding="utf-8") as f:
            saved = json.load(f)
        cams = [c for c in saved.get("cameras", []) if isinstance(c, dict)]
        if cams:
            cfg["cameras"] = [{"name": str(c.get("name") or f"Cam {i + 1}"),
                               "address": str(c.get("address") or ""),
                               "enabled": bool(c.get("enabled", True)),
                               "drone": int(c.get("drone") or 0)}
                              for i, c in enumerate(cams[:MAX_CAMERAS])]
        if saved.get("layout") in dict(LAYOUTS):
            cfg["layout"] = saved["layout"]
        if saved.get("gap") in [k for k, _, _ in GAPS]:
            cfg["gap"] = saved["gap"]
    except (OSError, ValueError, TypeError):
        pass
    return cfg


def save_config(cfg, path=None):
    path = path or CONFIG_PATH
    try:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=1)
        return True
    except OSError:
        return False


def layout_rects(n, W, H, mode="auto", gap=6):
    """Where n pictures go in a W x H area: a list of (x, y, w, h), in order.
    In 'focus' the first one is the large one; the others lie over it, in
    the bottom-right corner."""
    if n <= 0 or W <= 0 or H <= 0:
        return []
    if n == 1:
        return [(0, 0, W, H)]

    def grid(cols, x0=0, y0=0, w=W, h=H, k=n):
        rows = math.ceil(k / cols)
        cw = (w - (cols - 1) * gap) / cols
        ch = (h - (rows - 1) * gap) / rows
        out = []
        for i in range(k):
            r, c = divmod(i, cols)
            in_row = min(cols, k - r * cols)
            shift = (cols - in_row) * (cw + gap) / 2          # centre a short last row
            out.append((round(x0 + shift + c * (cw + gap)), round(y0 + r * (ch + gap)),
                        round(cw), round(ch)))
        return out

    def score(cols):
        rows = math.ceil(n / cols)
        cw = (W - (cols - 1) * gap) / cols
        vh = (H - (rows - 1) * gap) / rows - HEADER_H
        if cw <= 0 or vh <= 0:
            return 0
        vw = min(cw, vh * VIDEO_ASPECT)
        return vw * vw / VIDEO_ASPECT - 1e-3 * (rows * cols - n)

    if mode == "row":
        return grid(n)
    if mode in ("cols1", "cols2", "cols3"):
        return grid(min(n, int(mode[-1])))
    if mode == "focus":
        # As in a video call: the pinned picture fills the area and the
        # others are small pictures stacked up from the bottom-right corner,
        # over it (a second column to their left if they do not fit).
        tw = max(160, min(320, round(W * 0.2)))
        th = round(tw / VIDEO_ASPECT)
        m = max(gap, 10)
        per_col = max(1, int((H - m) // (th + gap)))
        out = [(0, 0, W, H)]
        for i in range(n - 1):
            c, r = divmod(i, per_col)
            out.append((W - m - tw - c * (tw + gap), H - m - th - r * (th + gap), tw, th))
        return out
    best = max(range(1, n + 1), key=score)                  # auto
    return grid(best)


# ---------------------------------------------------------------- a camera
class CamSlot(QObject):
    """One camera: its thread, its state, and retrying by itself."""
    changed = pyqtSignal()

    def __init__(self, cfg, thread_factory, parent=None):
        super().__init__(parent)
        self.cfg = cfg
        self.factory = thread_factory
        self.thread = None
        self.image = None
        self.state = "off"                 # off | connecting | live | no feed
        self.message = ""
        self.last_frame = 0.0
        self.frames = 0
        self.fps = 0.0
        self._fps_mark = (time.time(), 0)
        self._retry_at = None
        self._recording = False

    # -------------------------------------------------------------- control
    def start(self):
        self.stop()
        spec = resolve_address(self.cfg.get("address"))
        if not self.cfg.get("enabled") or spec is None:
            self._set("off", "switched off" if spec else "no address")
            return
        th = self.factory(spec)
        th.frame_ready.connect(self._on_frame)
        th.status.connect(self._on_status)
        th.finished.connect(self._on_finished)
        self.thread = th
        self._retry_at = None
        self._set("connecting", "trying to connect…")
        th.start()

    def stop(self):
        th, self.thread = self.thread, None
        self._recording = False
        self._retry_at = None
        if th is not None:
            for sig, slot in ((th.frame_ready, self._on_frame), (th.status, self._on_status),
                              (th.finished, self._on_finished)):
                try:
                    sig.disconnect(slot)
                except (TypeError, RuntimeError):
                    pass
            th.stop()
            _retire(th)
        self.image = None
        if self.state != "off":
            self._set("off", "stopped")

    def retry_now(self):
        self.start()

    def tick(self, now):
        """Once a second: staleness, retries, frame rate."""
        if self.state == "live" and now - self.last_frame > STALE_S:
            self.image = None
            self._set("no feed", "no video for a few seconds - trying again")
        if self._retry_at is not None and now >= self._retry_at and self.cfg.get("enabled"):
            self.start()
        t0, n0 = self._fps_mark
        if now - t0 >= 2.0:
            self.fps = (self.frames - n0) / (now - t0)
            self._fps_mark = (now, self.frames)

    # -------------------------------------------------------------- capture
    def photo(self):
        if self.thread is None or self.state != "live":
            return False
        os.makedirs(CAPTURE_DIR, exist_ok=True)
        self.thread.request_snapshot(os.path.join(CAPTURE_DIR, f"{self._file_stem()}.jpg"))
        return True

    def set_recording(self, on):
        if self.thread is None or self.state != "live":
            return False
        if on and not self._recording:
            os.makedirs(CAPTURE_DIR, exist_ok=True)
            self.thread.request_recording_start(os.path.join(CAPTURE_DIR, f"{self._file_stem()}.mp4"))
            self._recording = True
        elif not on and self._recording:
            self.thread.request_recording_stop()
            self._recording = False
        self.changed.emit()
        return True

    @property
    def recording(self):
        return self._recording

    def _file_stem(self):
        safe = "".join(ch if ch.isalnum() else "_" for ch in self.cfg.get("name", "cam"))
        return f"{safe}_{time.strftime('%Y%m%d_%H%M%S')}"

    # -------------------------------------------------------------- signals
    def _on_frame(self, img):
        self.image = img
        self.last_frame = time.time()
        self.frames += 1
        if self.state != "live":
            self._set("live", "")
        else:
            self.changed.emit()

    def _on_status(self, text):
        if self.state == "live" and text.startswith(("Photo saved", "Recording")):
            self.message = text
            self.changed.emit()
        elif self.state != "live":
            self.message = text
            self.changed.emit()
        else:
            self.message = text

    def _on_finished(self):
        if self.sender() is not self.thread:
            return
        _retire(self.thread)                     # still exiting: keep it until it has
        self.thread = None
        self._recording = False
        self.image = None
        why = self.message if self.message and self.message != "Connected" else "the stream ended"
        self._set("no feed", why)
        if self.cfg.get("enabled"):
            self._retry_at = time.time() + RETRY_S

    def _set(self, state, message):
        self.state, self.message = state, message
        self.changed.emit()


# A stopped camera thread may still be inside FFmpeg's connect for a while;
# keep it referenced until it really ends, or Qt aborts on its destruction.
# A stopped or finished camera thread may still be running for a moment
# (finished is emitted from the thread just BEFORE it exits; a stopped one
# may still be inside FFmpeg's open). Dropping the last reference then
# destroys a running QThread, which aborts the whole program - on Windows the
# camera window showed "Not Responding" while that crash happened. So every
# thread is kept here and released only once it has really ended.
_RETIRED = []


def _retire(th):
    if th is not None and th not in _RETIRED:
        _RETIRED.append(th)


def _purge_retired():
    _RETIRED[:] = [t for t in _RETIRED if t.isRunning()]


# --------------------------------------------------------- capture thread
def rtsp_probe(url, timeout=2.0):
    """(True, '') if an RTSP server answers at url, else (False, why).

    OpenCV opens FFmpeg streams ONE AT A TIME across the whole program, so a
    pod that accepts the connection but never answers held every other
    camera for its full open timeout (five such pods: ~25 s before the last
    gave up, and a working camera waited behind them). This check needs no
    lock: each camera asks its own server 'OPTIONS' and expects 'RTSP/1.0'
    back within a couple of seconds; only then is FFmpeg asked to open it."""
    import socket
    import urllib.parse
    u = urllib.parse.urlsplit(url)
    host, port = u.hostname, u.port or 554
    if not host:
        return False, "no host in the address"
    try:
        with socket.create_connection((host, port), timeout=timeout) as so:
            so.settimeout(timeout)
            so.sendall((f"OPTIONS {url} RTSP/1.0\r\nCSeq: 1\r\nUser-Agent: HIT-GCS\r\n\r\n").encode())
            reply = so.recv(64)
    except socket.timeout:
        return False, f"{host}:{port} accepts the connection but does not answer (is the video started?)"
    except OSError as e:
        return False, f"no answer from {host}:{port} ({e.strerror or e})"
    if not reply.startswith(b"RTSP/"):
        return False, f"{host}:{port} answered, but not as an RTSP camera"
    return True, ""


class StreamThread(QThread):
    """Reads one camera for the camera screen. Like the main screen's
    CameraThread (same signals, photo, recording), but built for many
    cameras at once on a radio network (bench, 2026-12-10: the window went
    "Not Responding" with five pods configured and none streaming):
      * an rtsp:// camera is first asked OPTIONS by its own thread
        (rtsp_probe): a pod that is off, or connected but silent, is given up
        in ~2 s without queueing behind the others for OpenCV's one-at-a-time
        FFmpeg open;
      * the stream is opened with an empty VideoCapture and open(), with
        a 5 s open and read timeout;
      * FFmpeg is asked for directly, so Windows does not also probe Media
        Foundation for an rtsp:// address;
      * frames are shrunk here (at most MAX_W wide) and passed on at most
        MAX_FPS a second, so several 1080p feeds do not load the GUI thread.
    """
    frame_ready = pyqtSignal(QImage)
    status = pyqtSignal(str)

    TIMEOUT_MS = 5000          # FFmpeg open / read, once the camera has answered
    MAX_W = 1280
    MAX_FPS = 20.0

    def __init__(self, spec):
        super().__init__()
        self.spec = spec
        self.running = True
        self.recording = False
        self._snap = None
        self._rec_start = None
        self._rec_stop = False

    def stop(self):
        self.running = False

    def request_snapshot(self, path):
        self._snap = path

    def request_recording_start(self, path):
        self._rec_start = path

    def request_recording_stop(self):
        self._rec_stop = True

    def _open(self, cv2):
        kind, val = self.spec.get("kind"), self.spec.get("value")
        cap = cv2.VideoCapture()
        if kind == "usb":
            api = cv2.CAP_DSHOW if (sys.platform == "win32" and hasattr(cv2, "CAP_DSHOW")) else cv2.CAP_ANY
            return cap if cap.open(int(val), api) else None
        url = str(val)
        if url.lower().startswith("rtsp://"):
            ok, why = rtsp_probe(url)
            if not ok:
                self.why = why
                return None
            if not self.running:
                return None
            # RTSP over TCP: a lost UDP packet smears H.265 until the next key frame.
            os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp"
        try:
            ok = cap.open(url, cv2.CAP_FFMPEG, [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, self.TIMEOUT_MS,
                                                cv2.CAP_PROP_READ_TIMEOUT_MSEC, self.TIMEOUT_MS])
        except (cv2.error, TypeError, AttributeError, SystemError):
            ok = cap.open(url, cv2.CAP_FFMPEG)       # an OpenCV without open() parameters
        return cap if ok else None

    def run(self):
        try:
            import cv2
        except ImportError:
            self.status.emit("OpenCV is not installed: pip install opencv-python")
            return
        self.why = ""
        cap = self._open(cv2)
        if cap is None:
            self.status.emit(self.why or f"no video within {self.TIMEOUT_MS // 1000} s "
                                         "(is the camera on, and its address right?)")
            return
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        writer, fails, last_emit = None, 0, 0.0
        min_dt = 1.0 / self.MAX_FPS
        while self.running:
            ok, frame = cap.read()
            if not ok or frame is None:
                fails += 1
                if fails >= 3:                       # each read waits up to TIMEOUT_MS
                    self.status.emit("video stopped")
                    break
                continue
            fails = 0
            h, w = frame.shape[:2]
            if self._snap:
                cv2.imwrite(self._snap, frame)
                self.status.emit(f"Photo saved: {os.path.basename(self._snap)}")
                self._snap = None
            if self._rec_start and writer is None:
                writer = cv2.VideoWriter(self._rec_start, cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (w, h))
                self._rec_start, self.recording = None, True
                self.status.emit("Recording...")
            if self._rec_stop:
                self._rec_stop = False
                if writer is not None:
                    writer.release()
                    writer, self.recording = None, False
                    self.status.emit("Recording saved")
            if writer is not None:
                writer.write(frame)
            now = time.time()
            if now - last_emit < min_dt:
                continue
            last_emit = now
            if w > self.MAX_W:
                frame = cv2.resize(frame, (self.MAX_W, int(h * self.MAX_W / w)), interpolation=cv2.INTER_AREA)
                h, w = frame.shape[:2]
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            self.frame_ready.emit(QImage(rgb.data, w, h, rgb.strides[0], QImage.Format.Format_RGB888).copy())
        if writer is not None:
            writer.release()
        cap.release()


# ------------------------------------------------------------------- tiles
OVERLAY_BG = "rgba(16,14,13,190)"


class VideoView(QWidget):
    """Paints the newest frame, letterboxed, on black."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.image = None
        self.setMouseTracking(True)

    def set_image(self, img):
        self.image = img
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#000000"))
        if self.image is not None and not self.image.isNull():
            iw, ih = self.image.width(), self.image.height()
            k = min(self.width() / iw, self.height() / ih)
            w, h = int(iw * k), int(ih * k)
            p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
            p.drawImage(QRect((self.width() - w) // 2, (self.height() - h) // 2, w, h), self.image)
        p.end()


class CamTile(QFrame):
    """One live camera: the picture fills the tile. Its name sits at the
    bottom left (as in a video call); its controls appear on hover."""

    def __init__(self, slot, win):
        super().__init__(win.grid)
        g = win.g
        self.slot, self.win = slot, win
        self.setObjectName("camtile")
        self.setMouseTracking(True)
        self.view = VideoView(self)
        self.tag = QLabel(self)                      # name, drone, REC - always shown
        self.tag.setStyleSheet(f"background:{OVERLAY_BG}; color:{g.TEXT}; font-size:12px;"
                               f" border-radius:4px; padding:2px 7px;")
        self.controls = QFrame(self)                 # shown on hover
        self.controls.setStyleSheet(f"QFrame {{ background:{OVERLAY_BG}; border-radius:5px; }}")
        h = QHBoxLayout(self.controls)
        h.setContentsMargins(4, 3, 4, 3)
        h.setSpacing(4)
        self.pin_btn = win.small_button("Pin", lambda: win.toggle_pin(slot),
                                        "Make this the big picture (the others go to the corner)")
        self.photo_btn = win.small_button("Photo", lambda: win.photo(slot), "Save a photo from this camera")
        self.rec_btn = win.small_button("Rec", lambda: win.toggle_record(slot), "Record this camera")
        self.off_btn = win.small_button("Off", lambda: win.set_enabled(slot, False),
                                        "Switch this camera off (switch it on again from Waiting)")
        for b in (self.pin_btn, self.photo_btn, self.rec_btn, self.off_btn):
            h.addWidget(b)
        self.controls.hide()
        self.refresh()

    def enterEvent(self, event):
        self.controls.show()
        self.controls.raise_()
        super().enterEvent(event)

    def leaveEvent(self, event):
        self.controls.hide()
        super().leaveEvent(event)

    def mouseDoubleClickEvent(self, _event):
        self.win.toggle_pin(self.slot)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.view.setGeometry(2, 2, self.width() - 4, self.height() - 4)   # the border shows
        self.tag.adjustSize()
        self.tag.move(8, self.height() - self.tag.height() - 8)
        self.controls.adjustSize()
        self.controls.move(self.width() - self.controls.width() - 6, 6)
        small = self.width() < 280
        for b in (self.photo_btn, self.rec_btn, self.off_btn):
            b.setVisible(not small)

    def refresh(self):
        g, s = self.win.g, self.slot
        color = self.win.drone_color(s.cfg.get("drone")) or g.HIT_GOLD
        focus = self.win.current_mode() == "focus"
        pinned = focus and self.win.pinned is s
        corner = focus and not pinned and self.win.is_corner(s)
        edge = (g.HIT_RED if s.recording else color if pinned
                else "rgba(255,255,255,150)" if corner else "#000")
        self.setStyleSheet(f"QFrame#camtile {{ background:#000; border:2px solid {edge}; border-radius:6px; }}")
        parts = [f"<span style='color:{color}'>●</span> <b>{s.cfg.get('name', '')}</b>"]
        drone = self.win.drone_text(s.cfg.get("drone"))
        if drone:
            parts.append(drone)
        if s.recording:
            parts.append(f"<span style='color:{g.HIT_RED}'>● REC</span>")
        self.tag.setText("  ·  ".join(parts))
        self.tag.adjustSize()
        self.tag.move(8, self.height() - self.tag.height() - 8)
        self.pin_btn.setText("Unpin" if pinned else "Pin")
        self.rec_btn.setText("Stop" if s.recording else "Rec")
        self.view.set_image(s.image)


class CamGrid(QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.setMouseTracking(True)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.win.arrange()


# ------------------------------------------------------------ set-up dialog
class CamSetupDialog(QDialog):
    def __init__(self, win, cameras):
        super().__init__(win)
        g = win.g
        self.win = win
        self.setWindowTitle("Set up cameras")
        self.setStyleSheet(g.dark_window_css())
        self.resize(760, 420)
        v = QVBoxLayout(self)
        note = QLabel("Address: the camera's IP (a UniPod MT11 is played from rtsp://IP:8554/video1), "
                      "a full URL (rtsp:// or http://), or a USB camera number. Drone: the drone it "
                      "rides on, for its colour and height on the picture.")
        note.setWordWrap(True)
        note.setStyleSheet(f"color:{g.TEXT_MUTED};")
        v.addWidget(note)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["On", "Name", "Address", "Drone"])
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        hh.setSectionResizeMode(1, QHeaderView.ResizeMode.Interactive)
        hh.setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        hh.setSectionResizeMode(3, QHeaderView.ResizeMode.ResizeToContents)
        self.table.setColumnWidth(1, 140)
        self.table.verticalHeader().setVisible(False)
        v.addWidget(self.table, stretch=1)
        for c in cameras:
            self._add_row(c)
        row = QHBoxLayout()
        self.add_btn = win.small_button("Add camera", lambda: self._add_row(None), "Add another camera")
        self.del_btn = win.small_button("Remove selected", self._remove, "Remove the selected camera")
        row.addWidget(self.add_btn)
        row.addWidget(self.del_btn)
        row.addStretch()
        self.err = QLabel("")
        self.err.setStyleSheet("color:#E2463F;")
        row.addWidget(self.err)
        ok = win.small_button("Save", self._save, "Save and restart the cameras")
        cancel = win.small_button("Cancel", self.reject, "")
        row.addWidget(ok)
        row.addWidget(cancel)
        v.addLayout(row)
        self.result_cameras = None

    def _add_row(self, cam):
        if self.table.rowCount() >= MAX_CAMERAS:
            self.err.setText(f"At most {MAX_CAMERAS} cameras")
            return
        r = self.table.rowCount()
        cam = cam or {"name": f"Cam {r + 1}", "address": "", "enabled": True, "drone": 0}
        self.table.insertRow(r)
        on = QCheckBox()
        on.setChecked(bool(cam.get("enabled", True)))
        holder = QWidget()
        hl = QHBoxLayout(holder)
        hl.setContentsMargins(8, 0, 8, 0)
        hl.addWidget(on)
        self.table.setCellWidget(r, 0, holder)
        self.table.setCellWidget(r, 1, QLineEdit(cam.get("name", "")))
        addr = QLineEdit(cam.get("address", ""))
        addr.setPlaceholderText("192.168.1.21  or  rtsp://...  or  0")
        self.table.setCellWidget(r, 2, addr)
        drone = QComboBox()
        drone.addItem("none", 0)
        for s in range(1, 21):
            drone.addItem(f"Drone {s}", s)
        drone.setCurrentIndex(max(0, drone.findData(int(cam.get("drone") or 0))))
        self.table.setCellWidget(r, 3, drone)

    def _remove(self):
        r = self.table.currentRow()
        if r < 0:
            self.err.setText("Select a camera first")
            return
        if self.table.rowCount() <= 1:
            self.err.setText("Keep at least one camera")
            return
        self.table.removeRow(r)

    def cameras(self):
        out = []
        for r in range(self.table.rowCount()):
            on = self.table.cellWidget(r, 0).findChild(QCheckBox).isChecked()
            name = self.table.cellWidget(r, 1).text().strip() or f"Cam {r + 1}"
            addr = self.table.cellWidget(r, 2).text().strip()
            drone = self.table.cellWidget(r, 3).currentData() or 0
            out.append({"name": name, "address": addr, "enabled": on, "drone": int(drone)})
        return out

    def _save(self):
        cams = self.cameras()
        names = [c["name"] for c in cams]
        if len(set(names)) != len(names):
            self.err.setText("Two cameras have the same name")
            return
        self.result_cameras = cams
        self.accept()


# ------------------------------------------------------------------ window
class SwarmCamWindow(QMainWindow):
    """Only the pictures fill the window. The screen's own settings sit in a
    bar that appears at the top while the mouse moves, and hides again."""

    BAR_HIDE_S = 2.5

    def __init__(self, swarm_window, thread_factory=None, config_path=None):
        super().__init__()
        self.sw = swarm_window
        self.g = g = swarm_window.g
        self.config_path = config_path or CONFIG_PATH
        self.factory = thread_factory or StreamThread
        self.setWindowTitle("HIT - Swarm Cameras")
        self.setWindowIcon(g.app_icon())
        self.setWindowFlags(g.SUBWINDOW_FLAGS)
        self.setAttribute(Qt.WidgetAttribute.WA_QuitOnClose, False)
        g.fit_to_screen(self, 1500, 900, ref=swarm_window)
        self.setStyleSheet(g.dark_window_css())
        self.setMouseTracking(True)
        self._force_close = False
        self.cfg = load_config(self.config_path)
        if self.cfg["layout"] == "focus":
            self.cfg["layout"] = "auto"          # pinning is per session
        self.slots = []
        self.tiles = {}
        self.pinned = None
        self._last_move = 0.0
        self._build()
        self._make_slots()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(250)

    # ---------------------------------------------------------------- build
    def small_button(self, text, handler, tip=""):
        b = QPushButton(text)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        b.setFixedHeight(24)
        b.setStyleSheet(self.sw.main_app._neutral_button_style()
                        + " QPushButton { padding: 0 8px; font-size: 11px; }")
        if tip:
            b.setToolTip(tip)
        b.clicked.connect(handler)
        return b

    def _build(self):
        g = self.g
        self.grid = CamGrid(self)
        self.grid.setStyleSheet("background:#000;")
        self.setCentralWidget(self.grid)
        self.empty = QLabel("", self.grid)
        self.empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.empty.setWordWrap(True)
        self.empty.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:14px; background:transparent;")
        # the settings bar, over the pictures
        self.bar = QFrame(self.grid)
        self.bar.setObjectName("cambarbar")
        self.bar.setStyleSheet(f"QFrame#cambarbar {{ background:{OVERLAY_BG}; border:1px solid {g.PANEL_EDGE};"
                               f" border-radius:8px; }} QLabel {{ background:transparent; border:none; }}")
        h = QHBoxLayout(self.bar)
        h.setContentsMargins(10, 5, 10, 5)
        h.setSpacing(8)
        self.count = QLabel("")
        self.count.setStyleSheet(f"color:{g.TEXT}; font-size:12px; font-weight:bold;")
        h.addWidget(self.count)
        self.layout_combo = QComboBox()
        for key, name in LAYOUTS:
            self.layout_combo.addItem(name, key)
        self.layout_combo.setStyleSheet(self.sw.main_app._combo_style())
        self.layout_combo.setFixedWidth(170)
        self.layout_combo.setToolTip("How the pictures are arranged")
        self.layout_combo.setCurrentIndex(max(0, self.layout_combo.findData(self.cfg["layout"])))
        self.layout_combo.currentIndexChanged.connect(self._on_layout)
        h.addWidget(self.layout_combo)
        self.gap_combo = QComboBox()
        for key, name, _px in GAPS:
            self.gap_combo.addItem(f"Spacing: {name}", key)
        self.gap_combo.setStyleSheet(self.sw.main_app._combo_style())
        self.gap_combo.setFixedWidth(140)
        self.gap_combo.setCurrentIndex(max(0, self.gap_combo.findData(self.cfg["gap"])))
        self.gap_combo.currentIndexChanged.connect(self._on_layout)
        h.addWidget(self.gap_combo)
        self.photo_all_btn = self.small_button("Photo all", self.photo_all, "A photo from every live camera")
        self.rec_all_btn = self.small_button("Record all", self.toggle_record_all,
                                             "Start / stop recording every live camera")
        self.waiting_btn = self.small_button("Waiting", self._show_waiting,
                                             "Cameras without video: retry, switch on or off")
        self.setup_btn = self.small_button("Set up cameras…", self.open_setup,
                                           "Names, addresses and drones of the cameras")
        for b in (self.photo_all_btn, self.rec_all_btn, self.waiting_btn, self.setup_btn):
            h.addWidget(b)
        self.waiting_menu = QMenu(self)
        self.bar.hide()

    # ---------------------------------------------------------------- slots
    def _make_slots(self):
        for s in self.slots:
            s.stop()
            s.deleteLater()
        for w in self.tiles.values():
            w.setParent(None)
            w.deleteLater()
        self.tiles = {}
        self.slots = []
        for cam in self.cfg["cameras"]:
            s = CamSlot(cam, self.factory, self)
            s.changed.connect(lambda s=s: self._on_slot(s))
            self.slots.append(s)
        if self.pinned not in self.slots:
            self.pinned = None
        self._sync()

    def start_all(self):
        for s in self.slots:
            if s.thread is None:
                s.start()

    def stop_all(self):
        for s in self.slots:
            s.stop()

    def _on_slot(self, slot):
        if (slot.state == "live") != (slot in self.tiles):
            self._sync()
        elif slot in self.tiles:
            self.tiles[slot].refresh()
        else:
            self._update_bar()

    def live_slots(self):
        return [s for s in self.slots if s.state == "live"]

    def waiting_slots(self):
        return [s for s in self.slots if s.state != "live"]

    def _sync(self):
        """A picture for every camera sending video, nothing for the rest."""
        for s in self.slots:
            if s.state == "live" and s not in self.tiles:
                tile = CamTile(s, self)
                tile.show()
                self.tiles[s] = tile
            elif s.state != "live" and s in self.tiles:
                w = self.tiles.pop(s)
                w.setParent(None)
                w.deleteLater()
        if self.pinned is not None and self.pinned not in self.tiles and self.current_mode() == "focus":
            # the pinned camera lost its video: back to the gallery
            self.pinned = None
            self._set_mode(self.cfg.get("layout", "auto") if self.cfg.get("layout") != "focus" else "auto")
        self._update_bar()
        self.arrange()

    def _update_bar(self):
        n_live = len(self.tiles)
        waiting = self.waiting_slots()
        off = sum(1 for s in self.slots if not s.cfg.get("enabled"))
        self.count.setText(f"{n_live} of {len(self.slots)} cameras live")
        self.waiting_btn.setText(f"Waiting ({len(waiting)}) ▾" if waiting else "Waiting (0)")
        self.waiting_btn.setToolTip("\n".join(f"{s.cfg['name']}: {s.state}"
                                              + (f" - {s.message}" if s.message else "")
                                              for s in waiting) or "Every camera is live")
        self.rec_all_btn.setText("Stop all rec" if any(s.recording for s in self.slots) else "Record all")
        tried = len(self.slots) - off
        self.empty.setText("No camera is sending video yet.\n\n"
                           f"{tried} camera{'' if tried == 1 else 's'} being tried"
                           + (f", {off} switched off" if off else "")
                           + ". Each appears here as soon as its video arrives.\n"
                           "Move the mouse to see the settings.")

    def _show_waiting(self):
        m = self.waiting_menu
        m.clear()
        waiting = self.waiting_slots()
        if not waiting:
            m.addAction("Every camera is live").setEnabled(False)
        for s in waiting:
            sub = m.addMenu(f"{s.cfg['name']}  ·  {s.state.upper()}")
            spec = resolve_address(s.cfg.get("address"))
            sub.addAction(spec["value"] if spec else "no address").setEnabled(False)
            if s.message:
                sub.addAction(s.message[:90]).setEnabled(False)
            sub.addSeparator()
            if s.cfg.get("enabled"):
                sub.addAction("Retry now", s.retry_now)
                sub.addAction("Switch off", lambda s=s: self.set_enabled(s, False))
            else:
                sub.addAction("Switch on", lambda s=s: self.set_enabled(s, True))
        m.popup(self.waiting_btn.mapToGlobal(self.waiting_btn.rect().bottomLeft()))

    # --------------------------------------------------------------- layout
    def current_mode(self):
        return self.layout_combo.currentData()

    def current_layout(self):
        return self.current_mode(), dict((k, px) for k, _, px in GAPS)[self.gap_combo.currentData()]

    def _set_mode(self, mode):
        self.layout_combo.blockSignals(True)
        self.layout_combo.setCurrentIndex(self.layout_combo.findData(mode))
        self.layout_combo.blockSignals(False)

    def is_corner(self, slot):
        order = self._order()
        return self.current_mode() == "focus" and slot in order[1:]

    def _order(self):
        live = [s for s in self.slots if s in self.tiles]
        if self.current_mode() == "focus" and live:
            big = self.pinned if self.pinned in live else live[0]
            live.remove(big)
            live.insert(0, big)
        return live

    def arrange(self):
        order = self._order()
        mode, gap = self.current_layout()
        pad = gap if mode != "focus" else 0
        W, H = self.grid.width() - 2 * pad, self.grid.height() - 2 * pad
        rects = layout_rects(len(order), W, H, mode, gap)
        for s, (x, y, w, h) in zip(order, rects):
            tile = self.tiles[s]
            tile.setGeometry(x + pad, y + pad, w, h)
            tile.refresh()
        if mode == "focus":                          # the corner pictures over the big one
            for s in order[1:]:
                self.tiles[s].raise_()
        self.empty.setGeometry(0, 0, self.grid.width(), self.grid.height())
        self.empty.setVisible(not order)
        self._place_bar()

    def _place_bar(self):
        self.bar.adjustSize()
        self.bar.move(max(0, (self.grid.width() - self.bar.width()) // 2), 8)
        self.bar.raise_()

    def _on_layout(self):
        mode = self.current_mode()
        if mode != "focus":
            self.cfg["layout"] = mode
            self.pinned = None
        self.cfg["gap"] = self.gap_combo.currentData()
        save_config(self.cfg, self.config_path)
        self.arrange()

    def toggle_pin(self, slot):
        """Pin: this picture big, the others small in the bottom-right
        corner. Unpin (or pin the pinned one again): back to the gallery."""
        if self.pinned is slot and self.current_mode() == "focus":
            self.pinned = None
            self._set_mode(self.cfg.get("layout", "auto"))
        else:
            self.pinned = slot
            self._set_mode("focus")
        self.arrange()

    def make_large(self, slot):
        if not (self.pinned is slot and self.current_mode() == "focus"):
            self.toggle_pin(slot)

    # ------------------------------------------------------------- the bar
    def poke(self):
        """The mouse moved: show the settings bar for a while."""
        self._last_move = time.time()
        if not self.bar.isVisible():
            self.bar.show()
            self._place_bar()

    def _bar_tick(self, now):
        if not self.bar.isVisible():
            return
        busy = (self.bar.underMouse() or QApplication.activePopupWidget() is not None
                or self.waiting_menu.isVisible())
        if busy:
            self._last_move = now
        elif now - self._last_move > self.BAR_HIDE_S:
            self.bar.hide()

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Type.MouseMove and isinstance(obj, QWidget) and obj.window() is self:
            self.poke()
        return False

    # --------------------------------------------------------------- capture
    def photo(self, slot):
        slot.photo()

    def toggle_record(self, slot):
        slot.set_recording(not slot.recording)
        self._update_bar()

    def photo_all(self):
        for s in self.live_slots():
            s.photo()

    def toggle_record_all(self):
        on = not any(s.recording for s in self.slots)
        for s in self.live_slots():
            s.set_recording(on)
        self._update_bar()

    def set_enabled(self, slot, on):
        slot.cfg["enabled"] = bool(on)
        save_config(self.cfg, self.config_path)
        slot.start() if on else slot.stop()
        self._sync()

    # --------------------------------------------------------------- set-up
    def open_setup(self):
        dlg = CamSetupDialog(self, self.cfg["cameras"])
        if dlg.exec() and dlg.result_cameras is not None:
            self.apply_cameras(dlg.result_cameras)

    def apply_cameras(self, cameras):
        self.cfg["cameras"] = cameras[:MAX_CAMERAS]
        save_config(self.cfg, self.config_path)
        self._make_slots()
        if self.isVisible():
            self.start_all()

    # ------------------------------------------------------------ drone info
    def drone_color(self, sysid):
        if not sysid:
            return None
        return getattr(self.sw, "colors", {}).get(int(sysid))

    def drone_text(self, sysid):
        if not sysid:
            return ""
        try:
            v = self.sw._vehicle(int(sysid))
        except Exception:
            v = None
        if not v:
            return f"Drone {sysid}"
        bits = [f"Drone {sysid}"]
        if v.get("alt_rel") is not None:
            bits.append(f"{v['alt_rel']:.0f} m")
        if v.get("batt_pct") is not None:
            bits.append(f"{v['batt_pct']:.0f} %")
        return " ".join(bits)

    # ----------------------------------------------------------------- time
    def _tick(self):
        now = time.time()
        self._bar_tick(now)
        if now - getattr(self, "_slow_t", 0) < 1.0:
            return
        self._slow_t = now
        _purge_retired()
        for s in self.slots:
            s.tick(now)
        for tile in self.tiles.values():
            tile.refresh()
        self._update_bar()

    # ------------------------------------------------------------ show/hide
    def showEvent(self, event):
        super().showEvent(event)
        QApplication.instance().installEventFilter(self)
        self.start_all()
        self.poke()
        QTimer.singleShot(0, self.arrange)

    def closeEvent(self, event):
        # Closing stops every stream: the radio bandwidth is given back and
        # recordings are saved. Opening the window starts them again.
        self.stop_all()
        QApplication.instance().removeEventFilter(self)
        if self._force_close:
            self.timer.stop()
            event.accept()
            return
        event.ignore()
        self.hide()

    def shutdown(self):
        self._force_close = True
        self.close()
