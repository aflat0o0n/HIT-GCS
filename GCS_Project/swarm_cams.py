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
  * Every switched-on camera is tried all the time. A camera sending video
    is shown in the grid; one that is not (connecting, no feed, switched
    off) is listed at the side, with what it last said. When a feed starts
    or stops, the grid re-arranges by itself.
  * Layout: Auto grid (the biggest pictures the window allows), 1 large +
    others, 1 / 2 / 3 columns, one row; spacing Tight / Normal / Wide.
    Double-click a picture (or press its expand button) to make it the large one.
  * Each picture: Photo, Record; and Photo all / Record all for every
    camera at once. Files go to camera_captures/swarm/ next to this file.
  * Closing the window stops every stream (the radio bandwidth is given
    back, recordings are saved); opening it starts them again.
  * Settings (cameras, layout, spacing) are kept in swarm_cameras.json next
    to this file (or the path in SWARM_CAMS_CONFIG).

Video is decoded by the GCS's own CameraThread (gcs_frontend_pyqt6), one per
camera, so every source the main camera view supports works here too.
"""

import ipaddress
import json
import math
import os
import time

from PyQt6.QtCore import QObject, QRect, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QPainter
from PyQt6.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QFrame, QHBoxLayout, QHeaderView, QLabel,
    QLineEdit, QMainWindow, QPushButton, QScrollArea, QTableWidget, QVBoxLayout,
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

LAYOUTS = [("auto", "Auto grid"), ("focus", "1 large + others"), ("cols1", "1 column"),
           ("cols2", "2 columns"), ("cols3", "3 columns"), ("row", "One row")]
GAPS = [("tight", "Tight", 2), ("normal", "Normal", 6), ("wide", "Wide", 14)]
HEADER_H = 28              # a tile's title bar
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
    In 'focus' the first one is the large one."""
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
        k = n - 1
        if W >= 1.2 * H:                                    # others in a column at the right
            side_cols = 1 if k <= 4 else 2
            side_w = round(W * (0.26 if side_cols == 1 else 0.36))
            big = (0, 0, W - side_w - gap, H)
            return [big] + grid(side_cols, W - side_w, 0, side_w, H, k)
        strip_rows = 1 if k <= 4 else 2                     # narrow window: a strip below
        strip_h = round(H * (0.26 if strip_rows == 1 else 0.36))
        big = (0, 0, W, H - strip_h - gap)
        return [big] + grid(math.ceil(k / strip_rows), 0, H - strip_h, W, strip_h, k)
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
_RETIRED = []


def _retire(th):
    if not th.isRunning():
        return
    _RETIRED.append(th)
    th.finished.connect(lambda t=th: _RETIRED.remove(t) if t in _RETIRED else None)


# ------------------------------------------------------------------- tiles
class VideoView(QWidget):
    double_clicked = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.image = None
        self.setMinimumSize(60, 34)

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

    def mouseDoubleClickEvent(self, _event):
        self.double_clicked.emit()


class CamTile(QFrame):
    """A live camera in the grid: title bar + picture."""

    def __init__(self, slot, win):
        super().__init__(win.grid)
        g = win.g
        self.slot, self.win = slot, win
        self.setObjectName("camtile")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(1, 1, 1, 1)
        lay.setSpacing(0)
        bar = QFrame()
        bar.setFixedHeight(HEADER_H)
        bar.setObjectName("cambar")
        h = QHBoxLayout(bar)
        h.setContentsMargins(8, 0, 4, 0)
        h.setSpacing(6)
        self.dot = QLabel()
        self.dot.setFixedSize(10, 10)
        self.title = QLabel()
        self.title.setStyleSheet(f"color:{g.TEXT}; font-weight:bold; font-size:12px;")
        self.info = QLabel()
        self.info.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        h.addWidget(self.dot)
        h.addWidget(self.title)
        h.addWidget(self.info, stretch=1)
        self.photo_btn = win.small_button("Photo", lambda: win.photo(slot), "Save a photo from this camera")
        self.rec_btn = win.small_button("Rec", lambda: win.toggle_record(slot), "Record this camera")
        self.big_btn = win.small_button("⤢", lambda: win.make_large(slot), "Make this the large picture")
        for b in (self.photo_btn, self.rec_btn, self.big_btn):
            h.addWidget(b)
        self.view = VideoView()
        self.view.double_clicked.connect(lambda: win.make_large(slot))
        lay.addWidget(bar)
        lay.addWidget(self.view, stretch=1)
        self.refresh()

    def refresh(self):
        g, s = self.win.g, self.slot
        color = self.win.drone_color(s.cfg.get("drone")) or g.HIT_GOLD
        self.dot.setStyleSheet(f"background:{color}; border-radius:5px;")
        edge = g.HIT_RED if s.recording else (color if self.win.is_large(s) else g.PANEL_EDGE)
        self.setStyleSheet(f"QFrame#camtile {{ background:#000; border:1px solid {edge}; border-radius:4px; }}"
                           f"QFrame#cambar {{ background:{g.PANEL}; border:none; }}"
                           f"QFrame#cambar QLabel {{ background:transparent; border:none; }}")
        self.title.setText(s.cfg.get("name", ""))
        parts = []
        drone = self.win.drone_text(s.cfg.get("drone"))
        if drone:
            parts.append(drone)
        if s.fps:
            parts.append(f"{s.fps:.0f} fps")
        if s.recording:
            parts.append("● REC")
        self.info.setText("  ·  ".join(parts))
        self.rec_btn.setText("Stop" if s.recording else "Rec")
        self.view.set_image(s.image)


class SideItem(QFrame):
    """A camera with no picture: listed at the side."""

    def __init__(self, slot, win):
        super().__init__()
        g = win.g
        self.slot, self.win = slot, win
        self.setStyleSheet(f"QFrame {{ background:{g.PANEL}; border:1px solid {g.PANEL_EDGE};"
                           f" border-radius:5px; }} QLabel {{ border:none; background:transparent; }}")
        v = QVBoxLayout(self)
        v.setContentsMargins(8, 6, 8, 6)
        v.setSpacing(2)
        top = QHBoxLayout()
        self.dot = QLabel()
        self.dot.setFixedSize(10, 10)
        self.title = QLabel()
        self.title.setStyleSheet(f"color:{g.TEXT}; font-weight:bold; font-size:12px;")
        self.state = QLabel()
        top.addWidget(self.dot)
        top.addWidget(self.title, stretch=1)
        top.addWidget(self.state)
        v.addLayout(top)
        self.addr = QLabel()
        self.addr.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        self.addr.setWordWrap(True)
        self.msg = QLabel()
        self.msg.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        self.msg.setWordWrap(True)
        v.addWidget(self.addr)
        v.addWidget(self.msg)
        row = QHBoxLayout()
        self.retry_btn = win.small_button("Retry now", slot.retry_now, "Try this camera again now")
        self.onoff = win.small_button("Switch off", lambda: win.set_enabled(slot, not slot.cfg.get("enabled")),
                                      "Stop trying this camera / try it again")
        row.addWidget(self.retry_btn)
        row.addWidget(self.onoff)
        row.addStretch()
        v.addLayout(row)
        self.refresh()

    def refresh(self):
        g, s = self.win.g, self.slot
        color = self.win.drone_color(s.cfg.get("drone")) or g.HIT_GOLD
        self.dot.setStyleSheet(f"background:{color}; border-radius:5px;")
        self.title.setText(s.cfg.get("name", ""))
        col = {"connecting": g.HIT_GOLD, "no feed": "#E2463F"}.get(s.state, g.TEXT_MUTED)
        self.state.setText(s.state.upper())
        self.state.setStyleSheet(f"color:{col}; font-size:10px; font-weight:bold;")
        spec = resolve_address(s.cfg.get("address"))
        drone = self.win.drone_text(s.cfg.get("drone"))
        self.addr.setText((spec["value"] if spec else "no address") + (f"  ·  {drone}" if drone else ""))
        self.msg.setText(s.message[:160])
        self.msg.setVisible(bool(s.message))
        on = bool(s.cfg.get("enabled"))
        self.retry_btn.setVisible(on)
        self.onoff.setText("Switch off" if on else "Switch on")


class CamGrid(QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win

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
    def __init__(self, swarm_window, thread_factory=None, config_path=None):
        super().__init__()
        self.sw = swarm_window
        self.g = g = swarm_window.g
        self.config_path = config_path or CONFIG_PATH
        self.factory = thread_factory or (lambda spec: g.CameraThread(spec["value"], spec))
        self.setWindowTitle("HIT - Swarm Cameras")
        self.setWindowIcon(g.app_icon())
        self.setWindowFlags(g.SUBWINDOW_FLAGS)
        self.setAttribute(Qt.WidgetAttribute.WA_QuitOnClose, False)
        g.fit_to_screen(self, 1500, 900, ref=swarm_window)
        self.setStyleSheet(g.dark_window_css())
        self._force_close = False
        self.cfg = load_config(self.config_path)
        self.slots = []
        self.tiles = {}
        self.side_items = {}
        self.large = None              # the slot shown large in '1 large + others'
        self._build()
        self._make_slots()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(1000)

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
        root = QWidget()
        v = QVBoxLayout(root)
        v.setContentsMargins(10, 8, 10, 10)
        v.setSpacing(8)
        bar = QFrame()
        bar.setStyleSheet(f"QFrame {{ background:{g.PANEL}; border:1px solid {g.PANEL_EDGE}; border-radius:6px; }}"
                          f" QLabel {{ border:none; }}")
        h = QHBoxLayout(bar)
        h.setContentsMargins(10, 6, 10, 6)
        h.setSpacing(8)
        t = QLabel("CAMERAS")
        t.setStyleSheet(f"color:{g.HIT_RED}; font-size:10px; font-weight:bold; letter-spacing:1px;")
        h.addWidget(t)
        lab = QLabel("Layout")
        lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        h.addWidget(lab)
        self.layout_combo = QComboBox()
        for key, name in LAYOUTS:
            self.layout_combo.addItem(name, key)
        self.layout_combo.setStyleSheet(self.sw.main_app._combo_style())
        self.layout_combo.setFixedWidth(160)
        self.layout_combo.setCurrentIndex(max(0, self.layout_combo.findData(self.cfg["layout"])))
        self.layout_combo.currentIndexChanged.connect(self._on_layout)
        h.addWidget(self.layout_combo)
        lab = QLabel("Spacing")
        lab.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        h.addWidget(lab)
        self.gap_combo = QComboBox()
        for key, name, _px in GAPS:
            self.gap_combo.addItem(name, key)
        self.gap_combo.setStyleSheet(self.sw.main_app._combo_style())
        self.gap_combo.setFixedWidth(100)
        self.gap_combo.setCurrentIndex(max(0, self.gap_combo.findData(self.cfg["gap"])))
        self.gap_combo.currentIndexChanged.connect(self._on_layout)
        h.addWidget(self.gap_combo)
        h.addSpacing(10)
        self.photo_all_btn = self.small_button("Photo all", self.photo_all, "A photo from every live camera")
        self.rec_all_btn = self.small_button("Record all", self.toggle_record_all,
                                             "Start / stop recording every live camera")
        self.setup_btn = self.small_button("Set up cameras…", self.open_setup,
                                           "Names, addresses and drones of the cameras")
        for b in (self.photo_all_btn, self.rec_all_btn, self.setup_btn):
            h.addWidget(b)
        h.addStretch()
        self.count = QLabel("")
        self.count.setStyleSheet(f"color:{g.TEXT}; font-size:12px; font-weight:bold;")
        h.addWidget(self.count)
        v.addWidget(bar)

        body = QHBoxLayout()
        body.setSpacing(8)
        self.grid = CamGrid(self)
        self.empty = QLabel("No camera is sending video yet.\n\nCameras that are being tried are listed "
                            "on the right; each appears here as soon as its video arrives.\n"
                            "Set up cameras… sets their addresses.", self.grid)
        self.empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.empty.setWordWrap(True)
        self.empty.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:13px;")
        body.addWidget(self.grid, stretch=1)
        side = QFrame()
        side.setFixedWidth(270)
        sv = QVBoxLayout(side)
        sv.setContentsMargins(0, 0, 0, 0)
        sv.setSpacing(6)
        self.side_title = QLabel("WAITING FOR VIDEO")
        self.side_title.setStyleSheet(f"color:{g.HIT_RED}; font-size:10px; font-weight:bold; letter-spacing:1px;")
        sv.addWidget(self.side_title)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setStyleSheet(f"QScrollArea {{ background:{g.BG}; border:none; }}")
        holder = QWidget()
        self.side_lay = QVBoxLayout(holder)
        self.side_lay.setContentsMargins(0, 0, 4, 0)
        self.side_lay.setSpacing(6)
        self.side_lay.addStretch()
        scroll.setWidget(holder)
        sv.addWidget(scroll, stretch=1)
        self.side = side
        body.addWidget(side)
        v.addLayout(body, stretch=1)
        self.setCentralWidget(root)

    # ---------------------------------------------------------------- slots
    def _make_slots(self):
        for s in self.slots:
            s.stop()
            s.deleteLater()
        for w in list(self.tiles.values()) + list(self.side_items.values()):
            w.setParent(None)
            w.deleteLater()
        self.tiles, self.side_items = {}, {}
        self.slots = []
        for cam in self.cfg["cameras"]:
            s = CamSlot(cam, self.factory, self)
            s.changed.connect(lambda s=s: self._on_slot(s))
            self.slots.append(s)
        if self.large not in self.slots:
            self.large = None
        self._sync()

    def start_all(self):
        for s in self.slots:
            if s.thread is None:
                s.start()

    def stop_all(self):
        for s in self.slots:
            s.stop()

    def _on_slot(self, slot):
        live = slot.state == "live"
        if live != (slot in self.tiles) or (not live) != (slot in self.side_items):
            self._sync()
        elif live:
            self.tiles[slot].refresh()
        else:
            self.side_items[slot].refresh()

    def live_slots(self):
        return [s for s in self.slots if s.state == "live"]

    def _sync(self):
        """Put each camera where it belongs: grid (live) or side list."""
        for s in self.slots:
            if s.state == "live":
                if s in self.side_items:
                    w = self.side_items.pop(s)
                    w.setParent(None)
                    w.deleteLater()
                if s not in self.tiles:
                    tile = CamTile(s, self)
                    tile.show()
                    self.tiles[s] = tile
            else:
                if s in self.tiles:
                    w = self.tiles.pop(s)
                    w.setParent(None)
                    w.deleteLater()
                if s not in self.side_items:
                    item = SideItem(s, self)
                    self.side_lay.insertWidget(self.side_lay.count() - 1, item)
                    self.side_items[s] = item
        # side list in camera order
        for i, s in enumerate(x for x in self.slots if x in self.side_items):
            self.side_lay.removeWidget(self.side_items[s])
            self.side_lay.insertWidget(i, self.side_items[s])
        n_live, n_on = len(self.tiles), sum(1 for s in self.slots if s.cfg.get("enabled"))
        self.count.setText(f"{n_live} of {len(self.slots)} cameras live" +
                           ("" if n_on == len(self.slots) else f"  ·  {len(self.slots) - n_on} off"))
        self.side_title.setText(f"WAITING FOR VIDEO ({len(self.side_items)})" if self.side_items
                                else "WAITING FOR VIDEO (none)")
        self.side.setVisible(bool(self.side_items))
        self.rec_all_btn.setText("Stop all rec" if any(s.recording for s in self.slots) else "Record all")
        self.arrange()

    # --------------------------------------------------------------- layout
    def current_layout(self):
        return self.layout_combo.currentData(), dict((k, px) for k, _, px in GAPS)[self.gap_combo.currentData()]

    def is_large(self, slot):
        mode, _ = self.current_layout()
        order = self._order()
        return mode == "focus" and len(order) > 1 and order[0] is slot

    def _order(self):
        live = [s for s in self.slots if s in self.tiles]
        mode, _ = self.current_layout()
        if mode == "focus" and self.large in live:
            live.remove(self.large)
            live.insert(0, self.large)
        return live

    def arrange(self):
        order = self._order()
        mode, gap = self.current_layout()
        W, H = self.grid.width(), self.grid.height()
        rects = layout_rects(len(order), W, H, mode, gap)
        for s, (x, y, w, h) in zip(order, rects):
            tile = self.tiles[s]
            tile.setGeometry(x, y, w, h)
            tile.refresh()
        self.empty.setGeometry(0, 0, W, H)
        self.empty.setVisible(not order)

    def _on_layout(self):
        self.cfg["layout"] = self.layout_combo.currentData()
        self.cfg["gap"] = self.gap_combo.currentData()
        save_config(self.cfg, self.config_path)
        self.arrange()

    def make_large(self, slot):
        self.large = slot
        if self.layout_combo.currentData() != "focus":
            self.layout_combo.setCurrentIndex(self.layout_combo.findData("focus"))
        self.arrange()

    # --------------------------------------------------------------- capture
    def photo(self, slot):
        slot.photo()

    def toggle_record(self, slot):
        slot.set_recording(not slot.recording)
        self._sync()

    def photo_all(self):
        for s in self.live_slots():
            s.photo()

    def toggle_record_all(self):
        on = not any(s.recording for s in self.slots)
        for s in self.live_slots():
            s.set_recording(on)
        self._sync()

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
        v = None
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
        for s in self.slots:
            s.tick(now)
        for tile in self.tiles.values():
            tile.refresh()

    # ------------------------------------------------------------ show/hide
    def showEvent(self, event):
        super().showEvent(event)
        self.start_all()
        QTimer.singleShot(0, self.arrange)

    def closeEvent(self, event):
        # Closing stops every stream: the radio bandwidth is given back and
        # recordings are saved. Opening the window starts them again.
        self.stop_all()
        if self._force_close:
            self.timer.stop()
            event.accept()
            return
        event.ignore()
        self.hide()

    def shutdown(self):
        self._force_close = True
        self.close()

