#!/usr/bin/env python
"""The Swarm camera screen (GCS_Project/swarm_cams.py), driven through the GUI.

Simulated cameras (a stand-in for CameraThread that sends frames when the
test says so), plus one real video file decoded by the GCS's own
CameraThread.

  1. 'Cams' at the top of the Swarm window opens the camera screen;
  2. only the pictures fill the window (no side column, no fixed toolbar);
     five cameras by default, all tried; none live: no picture, all under
     'Waiting';
  3. cameras 2 and 4 start sending: two pictures; camera 1 joins: three,
     re-arranged;
  4. camera 2 stops: its picture goes after a few seconds, it is under
     'Waiting', retried by itself, and comes back;
  5. every gallery layout and spacing: pictures inside the window, never
     overlapping; Pin: that picture fills the window, the others small in
     the bottom-right corner over it; Unpin: gallery again; hover shows a
     picture's controls; the settings bar appears when the mouse moves and
     hides again; 'Waiting' lists the cameras without video;
  6. Set up cameras: a sixth camera added and a drone given; kept in the
     settings file and read back;
  7. Photo, Record, Photo all, Record all reach the camera threads;
  8. 'Off' on a picture: the camera is no longer tried;
  9. closing the window stops every stream; opening it starts them again;
 10. a real video file through CameraThread appears in the grid;
 11. screenshots at 1280 x 720.

    QT_QPA_PLATFORM=offscreen python tools/swarm_cams_check.py
"""
import json
import os
import sys
import time

os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.abspath(os.environ.get("OUT_DIR", "swarm_cams_check"))
os.makedirs(OUT, exist_ok=True)
os.environ["SWARM_CAMS_CONFIG"] = os.path.join(OUT, "swarm_cameras.json")
if os.path.exists(os.environ["SWARM_CAMS_CONFIG"]):
    os.remove(os.environ["SWARM_CAMS_CONFIG"])
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

from PyQt6.QtCore import QEventLoop, QObject, QTimer, pyqtSignal   # noqa: E402
from PyQt6.QtGui import QColor, QImage                             # noqa: E402
from PyQt6.QtWidgets import QApplication                           # noqa: E402

import gcs_frontend_pyqt6 as g                                     # noqa: E402
import swarm_cams                                                  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}", flush=True)


def pump(s):
    loop = QEventLoop()
    QTimer.singleShot(int(s * 1000), loop.quit)
    loop.exec()


def wait_for(cond, t):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        pump(0.1)
    return bool(cond())


LIVE = set()          # addresses whose simulated camera is sending
THREADS = []          # every simulated thread made


class FakeCam(QObject):
    """Stands in for CameraThread: frames while its address is in LIVE."""
    frame_ready = pyqtSignal(QImage)
    status = pyqtSignal(str)
    finished = pyqtSignal()

    def __init__(self, spec):
        super().__init__()
        self.spec = spec
        self.running = False
        self.calls = []
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.idle = 0
        THREADS.append(self)

    def start(self):
        self.running = True
        self.timer.start(100)

    def _tick(self):
        if not self.running:
            return
        if self.spec["value"] in LIVE:
            self.idle = 0
            img = QImage(320, 180, QImage.Format.Format_RGB888)
            hue = (hash(self.spec["value"]) % 300)
            img.fill(QColor.fromHsv(hue, 160, 200))
            self.frame_ready.emit(img)
        else:
            self.idle += 1
            if self.idle == 15:                  # like CameraThread giving up
                self.status.emit("Source opened but no frames arrived (is the transmitter sending?)")
                self.running = False
                self.timer.stop()
                self.finished.emit()

    def stop(self):
        self.running = False
        self.timer.stop()

    def isRunning(self):
        return self.running

    def request_snapshot(self, path):
        self.calls.append(("photo", path))

    def request_recording_start(self, path):
        self.calls.append(("rec", path))

    def request_recording_stop(self):
        self.calls.append(("stop", None))


def rects_ok(win):
    W, H = win.grid.width(), win.grid.height()
    rs = [(t.x(), t.y(), t.width(), t.height()) for t in win.tiles.values()]
    inside = all(x >= -1 and y >= -1 and x + w <= W + 1 and y + h <= H + 1 for x, y, w, h in rs)
    overlap = any(not (a[0] + a[2] <= b[0] + 1 or b[0] + b[2] <= a[0] + 1 or
                       a[1] + a[3] <= b[1] + 1 or b[1] + b[3] <= a[1] + 1)
                  for i, a in enumerate(rs) for b in rs[i + 1:])
    return inside and not overlap, rs


def main():
    swarm_cams.STALE_S = 1.5
    swarm_cams.RETRY_S = 1.0
    app = QApplication(sys.argv)                                   # noqa: F841
    w = g.GroundControlStation()
    w.show()
    w._switch_tab(4)
    sw = w._swarm_window
    pump(1.5)
    # 1 -----------------------------------------------------------------
    check("1. the Swarm window has a 'Cams' button at the top", sw.cams_btn.text() == "Cams"
          and sw.cams_btn.isVisible())
    orig = swarm_cams.SwarmCamWindow.__init__

    def init(self, swin, thread_factory=None, config_path=None):
        orig(self, swin, thread_factory=lambda spec: FakeCam(spec), config_path=config_path)
    swarm_cams.SwarmCamWindow.__init__ = init
    sw.cams_btn.click()
    pump(1.0)
    cw = getattr(sw, "_cams_window", None)
    check("1. 'Cams' opens the camera screen", cw is not None and cw.isVisible()
          and cw.windowTitle() == "HIT - Swarm Cameras", cw.windowTitle() if cw else None)
    cw.resize(1280, 720)
    pump(0.5)
    # 2 -----------------------------------------------------------------
    addrs = [s.cfg["address"] for s in cw.slots]
    urls = [swarm_cams.resolve_address(a)["value"] for a in addrs]
    check("2. five cameras by default, all being tried", len(cw.slots) == 5
          and all(s.state in ("connecting", "no feed") and s.cfg["enabled"] for s in cw.slots),
          [s.state for s in cw.slots])
    check("2. only the pictures fill the window: no side column, no fixed toolbar",
          cw.centralWidget() is cw.grid and not hasattr(cw, "side_items")
          and cw.bar.parent() is cw.grid, type(cw.centralWidget()).__name__)
    check("2. none live: no picture, the screen says so, all five under 'Waiting'",
          len(cw.waiting_slots()) == 5 and not cw.tiles and cw.empty.isVisible()
          and "Waiting (5)" in cw.waiting_btn.text(), cw.waiting_btn.text())
    cw.grab().save(os.path.join(OUT, "01_waiting.png"))
    # 3 -----------------------------------------------------------------
    LIVE.update({urls[1], urls[3]})
    ok = wait_for(lambda: len(cw.tiles) == 2, 5)
    good, rs = rects_ok(cw)
    check("3. cameras 2 and 4 send: two pictures fill the window, three still waiting",
          ok and len(cw.waiting_slots()) == 3 and good, (cw.count.text(), rs))
    def video_area(r):
        w, h = r[2], r[3] - swarm_cams.HEADER_H
        vw = min(w, h * swarm_cams.VIDEO_ASPECT)
        return vw * vw / swarm_cams.VIDEO_ASPECT
    W, H = cw.grid.width() - 12, cw.grid.height() - 12          # the screen keeps a 6 px border
    alts = {m: video_area(swarm_cams.layout_rects(2, W, H, m, 6)[0]) for m in ("cols1", "row")}
    check("3. Auto picks the arrangement with the biggest pictures",
          len(rs) == 2 and video_area(rs[0]) >= max(alts.values()) - 1,
          f"auto {video_area(rs[0]):.0f} px2 vs {({k: round(v) for k, v in alts.items()})}")
    cw.grab().save(os.path.join(OUT, "02_two_live.png"))
    LIVE.add(urls[0])
    ok = wait_for(lambda: len(cw.tiles) == 3, 8)
    good, rs3 = rects_ok(cw)
    check("3. camera 1 joins: three pictures, re-arranged, none overlapping", ok and good
          and sorted(rs3) != sorted(rs), rs3)
    # 4 -----------------------------------------------------------------
    LIVE.discard(urls[1])
    ok = wait_for(lambda: cw.slots[1] not in cw.tiles, 5)
    check("4. camera 2 stops: its picture goes, the others re-arrange, it is under 'Waiting'",
          ok and cw.slots[1] in cw.waiting_slots() and len(cw.tiles) == 2, cw.slots[1].state)
    n_before = sum(1 for t in THREADS if t.spec["value"] == urls[1])
    LIVE.add(urls[1])
    ok = wait_for(lambda: cw.slots[1] in cw.tiles, 8)
    n_after = sum(1 for t in THREADS if t.spec["value"] == urls[1])
    check("4. tried again by itself, and back in the grid when its video returns", ok and n_after > n_before,
          f"threads for camera 2: {n_before} -> {n_after}")
    # 5 -----------------------------------------------------------------
    LIVE.add(urls[4])
    wait_for(lambda: len(cw.tiles) == 4, 8)
    res = {}
    for i in range(cw.layout_combo.count()):
        if cw.layout_combo.itemData(i) == "focus":
            continue
        cw.layout_combo.setCurrentIndex(i)
        pump(0.2)
        res[cw.layout_combo.currentData()] = rects_ok(cw)
    check("5. every gallery layout: 4 pictures inside the window, none overlapping",
          all(r[0] and len(r[1]) == 4 for r in res.values()), {k: v[0] for k, v in res.items()})
    rows = {k: len({y for _, y, _, _ in v[1]}) for k, v in res.items()}
    cols = {k: len({x for x, _, _, _ in v[1]}) for k, v in res.items()}
    check("5. layouts differ as named: 1 column = 4 rows, 2 columns = 2x2, one row = 1 row",
          rows["cols1"] == 4 and cols["cols2"] == 2 and rows["cols2"] == 2 and rows["row"] == 1,
          (rows, cols))
    cw.layout_combo.setCurrentIndex(cw.layout_combo.findData("auto"))
    pump(0.2)
    cw.tiles[cw.slots[3]].pin_btn.click()
    pump(0.3)
    W, H = cw.grid.width(), cw.grid.height()
    big = cw.tiles[cw.slots[3]]
    others = [t for sl, t in cw.tiles.items() if sl is not cw.slots[3]]
    in_corner = all(t.x() > W / 2 and t.y() > H / 3 and t.x() + t.width() <= W
                    and t.y() + t.height() <= H for t in others)
    on_top = all(cw.grid.children().index(t) > cw.grid.children().index(big) for t in others)
    check("5. Pin Cam 4: it fills the window, the others are small in the bottom-right corner, over it",
          cw.current_mode() == "focus" and (big.width(), big.height()) == (W, H) and in_corner and on_top
          and all(t.width() < W / 3 for t in others),
          [(t.slot.cfg["name"], t.x(), t.y(), t.width(), t.height()) for t in [big] + others])
    cw.grab().save(os.path.join(OUT, "03_pinned.png"))
    cw.tiles[cw.slots[3]].pin_btn.click()
    pump(0.3)
    check("5. Unpin: back to the gallery", cw.current_mode() == "auto"
          and rects_ok(cw)[0], cw.current_mode())
    cw.layout_combo.setCurrentIndex(cw.layout_combo.findData("cols2"))
    gaps = {}
    for key in ("tight", "wide"):
        cw.gap_combo.setCurrentIndex(cw.gap_combo.findData(key))
        pump(0.2)
        xs = sorted((t.x(), t.width()) for t in cw.tiles.values())
        gaps[key] = xs[-1][0] - (xs[0][0] + xs[0][1])
    check("5. spacing: Wide leaves a wider gap than Tight", gaps["wide"] > gaps["tight"], gaps)
    cw.layout_combo.setCurrentIndex(cw.layout_combo.findData("auto"))
    cw.gap_combo.setCurrentIndex(cw.gap_combo.findData("normal"))
    pump(0.3)
    cw.grab().save(os.path.join(OUT, "04_auto_four.png"))
    # hover: a picture's controls, the screen's settings bar
    from PyQt6.QtCore import QEvent, QPointF, Qt
    from PyQt6.QtGui import QEnterEvent, QMouseEvent
    t0 = cw.tiles[cw.slots[0]]
    hidden_before = not t0.controls.isVisible()
    QApplication.sendEvent(t0, QEnterEvent(QPointF(5, 5), QPointF(5, 5), QPointF(5, 5)))
    pump(0.1)
    shown = t0.controls.isVisible()
    cw.grab().save(os.path.join(OUT, "04b_hover.png"))
    QApplication.sendEvent(t0, QEvent(QEvent.Type.Leave))
    pump(0.1)
    check("5. hover on a picture shows its controls (Pin, Photo, Rec, Off); leaving hides them",
          hidden_before and shown and not t0.controls.isVisible())
    cw.BAR_HIDE_S = 0.6
    wait_for(lambda: not cw.bar.isVisible(), 3)
    hidden = not cw.bar.isVisible()
    QApplication.sendEvent(t0.view, QMouseEvent(QEvent.Type.MouseMove, QPointF(20, 20), QPointF(20, 20),
                                                Qt.MouseButton.NoButton, Qt.MouseButton.NoButton,
                                                Qt.KeyboardModifier.NoModifier))
    pump(0.1)
    shown = cw.bar.isVisible() and cw.bar.y() < 20
    cw.grab().save(os.path.join(OUT, "04c_settings_bar.png"))
    gone = wait_for(lambda: not cw.bar.isVisible(), 3)
    check("5. the settings bar hides by itself, appears at the top when the mouse moves, hides again",
          hidden and shown and gone)
    cw._show_waiting()
    pump(0.2)
    n_menu = len([a for a in cw.waiting_menu.actions() if a.menu() is not None])
    cw.waiting_menu.close()
    check("5. 'Waiting' lists each camera without video, with Retry / Switch off",
          n_menu == len(cw.waiting_slots()) == 1, cw.waiting_btn.text())
    # 6 -----------------------------------------------------------------
    cams = [dict(s.cfg) for s in cw.slots]
    cams[2]["drone"] = 3
    cams.append({"name": "Cam 6", "address": "192.168.1.26", "enabled": True, "drone": 0})
    cw.apply_cameras(cams)
    pump(0.5)
    saved = json.load(open(os.environ["SWARM_CAMS_CONFIG"]))
    back = swarm_cams.load_config(os.environ["SWARM_CAMS_CONFIG"])
    check("6. a sixth camera added and a drone given: six cameras, kept in the settings file",
          len(cw.slots) == 6 and len(saved["cameras"]) == 6 and back["cameras"][2]["drone"] == 3
          and back["layout"] == "auto", [c["name"] for c in saved["cameras"]])
    wait_for(lambda: len(cw.tiles) == 4, 8)
    # 7 -----------------------------------------------------------------
    s0 = cw.slots[0]
    cw.tiles[s0].photo_btn.click()
    cw.tiles[s0].rec_btn.click()
    pump(0.2)
    rec_shown = cw.tiles[s0].rec_btn.text() == "Stop"
    cw.tiles[s0].rec_btn.click()
    cw.photo_all()
    cw.toggle_record_all()
    pump(0.2)
    calls = [c[0] for c in s0.thread.calls]
    live_n = len(cw.live_slots())
    recs = sum(1 for s in cw.live_slots() if any(c[0] == "rec" for c in s.thread.calls))
    check("7. Photo / Record on one camera, then Photo all and Record all, reach the threads",
          calls[:3] == ["photo", "rec", "stop"] and rec_shown and recs == live_n
          and all(any(c[0] == "photo" for c in s.thread.calls) for s in cw.live_slots()),
          (calls, f"{recs} of {live_n} recording"))
    paths = [c[1] for c in s0.thread.calls if c[1]]
    check("7. files go to camera_captures/swarm/, named after the camera",
          all(os.sep + os.path.join("camera_captures", "swarm") in p and "Cam_1" in p for p in paths), paths[:2])
    cw.toggle_record_all()
    # 8 -----------------------------------------------------------------
    s4 = cw.slots[4]
    wait_for(lambda: s4 in cw.tiles, 5)
    cw.tiles[s4].off_btn.click()
    n = len(THREADS)
    pump(2.5)
    check("8. 'Off' on a picture: it goes, the camera is OFF under 'Waiting' and no longer tried",
          s4.state == "off" and s4 not in cw.tiles and s4 in cw.waiting_slots()
          and not any(t.spec["value"] == urls[4] for t in THREADS[n:]), s4.state)
    cw.set_enabled(s4, True)
    # 9 -----------------------------------------------------------------
    pump(0.5)
    cw.close()
    pump(0.3)
    check("9. closing the window stops every stream", not cw.isVisible()
          and all(s.thread is None for s in cw.slots) and not any(t.running for t in THREADS))
    sw.cams_btn.click()
    ok = wait_for(lambda: len(cw.tiles) >= 3, 8)
    check("9. opening it again starts them again", cw.isVisible() and ok, cw.count.text())
    cw.grab().save(os.path.join(OUT, "05_reopened.png"))
    # 10 ----------------------------------------------------------------
    try:
        import cv2
        import numpy as np
        path = os.path.join(OUT, "test_clip.avi")
        vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 15, (1920, 1080))
        for i in range(90):
            f = np.zeros((1080, 1920, 3), np.uint8)
            f[:, :, 1] = 80
            cv2.putText(f, f"REAL {i}", (700, 560), cv2.FONT_HERSHEY_SIMPLEX, 4, (255, 255, 255), 6)
            vw.write(f)
        vw.release()
        swarm_cams.SwarmCamWindow.__init__ = orig             # the real CameraThread again
        real = swarm_cams.SwarmCamWindow(sw, config_path=os.path.join(OUT, "real.json"))
        real.apply_cameras([{"name": "File cam", "address": path, "enabled": True, "drone": 0}])
        real.resize(900, 560)
        real.show()
        ok = wait_for(lambda: len(real.tiles) == 1, 15)
        img = real.slots[0].image
        check("10. a real 1920x1080 video file appears; frames shrunk to 1280 wide off the GUI thread",
              ok and img is not None and img.width() == 1280, (real.slots[0].message or real.slots[0].state,
                                                               img.width() if img is not None else None))
        real.grab().save(os.path.join(OUT, "06_real_file.png"))
        real.shutdown()
        # 10b. the bench case: five pods that accept the connection and
        # then send nothing. The window must stay responsive.
        import socket
        import threading
        socks = []
        for _ in range(5):
            so = socket.socket()
            so.bind(("127.0.0.1", 0))
            so.listen(10)
            socks.append(so)
            threading.Thread(target=lambda so=so: [so.accept() for _ in range(20)], daemon=True).start()
        silent = swarm_cams.SwarmCamWindow(sw, config_path=os.path.join(OUT, "silent.json"))
        silent.apply_cameras([{"name": f"Pod {i + 1}", "address": f"rtsp://127.0.0.1:{so.getsockname()[1]}/video1",
                               "enabled": True, "drone": 0} for i, so in enumerate(socks)])
        silent.resize(900, 560)
        gaps, last = [0.0], [time.time()]

        def tick():
            now = time.time()
            gaps[0] = max(gaps[0], now - last[0])
            last[0] = now
        tm = QTimer()
        tm.timeout.connect(tick)
        tm.start(50)
        silent.show()
        t0 = time.time()
        seen = {}

        def all_gave_up():
            for s in silent.slots:
                if s.state == "no feed":
                    seen[s.cfg["name"]] = s.message
            return len(seen) == len(silent.slots)
        done = wait_for(all_gave_up, 15)
        took = time.time() - t0
        pump(3)
        tm.stop()
        msgs = set(seen.values())
        check("10b. five pods that connect but send nothing: the window stays responsive",
              gaps[0] < 0.5, f"longest GUI pause {gaps[0] * 1000:.0f} ms")
        check("10b. ... all five give up together within ~2 s (not one after another) and say why",
              done and took < 5 and all("does not answer" in m for m in msgs),
              (f"{took:.1f} s", msgs))
        silent.shutdown()
        wait_for(lambda: not any(t.isRunning() for t in swarm_cams._RETIRED), 12)
        swarm_cams._purge_retired()
        check("10b. stopped threads are kept until they have ended, then released",
              not swarm_cams._RETIRED, len(swarm_cams._RETIRED))
    except ImportError as e:
        check("10. real video through CameraThread (needs OpenCV)", False, e)
    # 11 ----------------------------------------------------------------
    files = sorted(f for f in os.listdir(OUT) if f.endswith(".png"))
    check("11. screenshots saved", len(files) >= 5, files)
    cw.shutdown()
    sw._force_close = True
    ok = sum(RESULTS)
    print(f"\n{ok}/{len(RESULTS)} passed  (screenshots in {OUT})")
    os._exit(0 if ok == len(RESULTS) else 1)


if __name__ == "__main__":
    main()
