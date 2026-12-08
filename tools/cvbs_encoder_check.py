#!/usr/bin/env python
"""Analog camera (e.g. TVF 1500) through a CVBS-to-IP encoder.

  1. the encoder's RTSP URL is built from IP / port / path / login, the
     login escaped, a pasted full URL kept as typed, the password hidden
     in the preview;
  2. the source type gives an "analog" spec, joins auto-detect, is skipped
     when the other camera holds it, and auto-detect reflects it back;
  3. an interlaced PAL 720x576 H.264 clip played through CameraThread comes
     out 768x576 (4:3) with the combing gone; NTSC and an encoder that
     stretched 4:3 to 1080p are corrected too.

Step 3 needs ffmpeg on PATH to make the clip; it is skipped without it.

    QT_QPA_PLATFORM=offscreen python tools/cvbs_encoder_check.py
"""
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.join(HERE, "..", "GCS_Project")
sys.path.insert(0, PROJECT)
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.chdir(PROJECT)
import PyQt6.QtWebEngineWidgets  # noqa: F401  (must precede QApplication)
from PyQt6.QtWidgets import QApplication
app = QApplication(sys.argv)
import numpy as np
import cv2
import gcs_frontend_pyqt6 as g

fails = []
def check(name, ok):
    print(("PASS " if ok else "FAIL ") + name)
    if not ok: fails.append(name)

# URL building
check("url basic", g.cvbs_encoder_url("192.168.1.168", 554, "stream1") == "rtsp://192.168.1.168:554/stream1")
check("url login quoted", g.cvbs_encoder_url("10.0.0.5", 8554, "/0", "admin", "p@ss:1") == "rtsp://admin:p%40ss%3A1@10.0.0.5:8554/0")
check("url full passthrough", g.cvbs_encoder_url(" rtsp://x/y ") == "rtsp://x/y")
check("url empty", g.cvbs_encoder_url("  ") is None)

# Form
f = g.CameraSourceForm(lambda: "", lambda: "")
f.type_combo.setCurrentIndex(4)
check("page shown", f.stack.currentIndex() == 4)
check("no IP -> None", f.spec() is None)
f.cvbs_host_edit.setText("192.168.1.168"); f.cvbs_path_edit.setText("stream1")
f.cvbs_user_edit.setText("admin"); f.cvbs_pass_edit.setText("secret")
s = f.spec()
print("  spec:", s); print("  label:", f.cvbs_url_label.text())
check("spec url", s["value"] == "rtsp://admin:secret@192.168.1.168:554/stream1")
check("spec analog default", s["analog"] == {"deinterlace": True, "aspect": 4/3})
check("preview masks password", "secret" not in f.cvbs_url_label.text() and "****" in f.cvbs_url_label.text())
check("in autodetect", any(c.get("label") == "CVBS encoder" for c in f.candidates()))
check("excluded when in use", not any(c.get("label") == "CVBS encoder" for c in f.candidates(exclude=s)))
f.type_combo.setCurrentIndex(0); f.reflect(s)
check("reflect -> cvbs page", f.type_combo.currentIndex() == 4)
f.cvbs_aspect_combo.setCurrentIndex(2); f.cvbs_deinterlace_check.setChecked(False)
check("options off", f.spec()["analog"] == {"deinterlace": False, "aspect": None})

# Frame path through CameraThread with a real interlaced PAL H.264 clip
if shutil.which("ffmpeg") is None:
    print("SKIP frame path (ffmpeg not on PATH)")
else:
    clip = os.path.join(tempfile.mkdtemp(), "pal_interlaced.mp4")
    subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-y",
                    "-f", "lavfi", "-i", "testsrc2=size=720x576:rate=50",
                    "-t", "3", "-vf", "interlace=scan=tff", "-r", "25",
                    "-c:v", "libx264", "-preset", "ultrafast",
                    "-pix_fmt", "yuv420p", clip], check=True)
    def comb(img):  # energy of line-to-line alternation (combing)
        gr = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32) if img.ndim == 3 else img
        return float(np.mean(np.abs(gr[1:-1] - (gr[:-2] + gr[2:]) / 2)))
    def run(spec):
        frames = []
        t = g.CameraThread(spec["value"], spec=spec)
        t.frame_ready.connect(lambda q: frames.append(q))
        t.start()
        end = time.time() + 6
        while time.time() < end and len(frames) < 20:
            app.processEvents(); time.sleep(0.01)
        t.stop(); app.processEvents()
        return frames
    def qimg_np(q):
        q = q.convertToFormat(q.Format.Format_RGB888)
        ptr = q.constBits(); ptr.setsize(q.sizeInBytes())
        a = np.frombuffer(ptr, np.uint8).reshape(q.height(), q.bytesPerLine())[:, :q.width()*3]
        return a.reshape(q.height(), q.width(), 3)[:, :, ::-1].copy()

    raw = run({"kind": "network", "value": clip})
    fixed = run({"kind": "network", "value": clip, "analog": {"deinterlace": True, "aspect": 4/3}})
    check("raw frames arrive", len(raw) >= 5); check("fixed frames arrive", len(fixed) >= 5)
    print(f"  raw size {raw[5].width()}x{raw[5].height()}, fixed size {fixed[5].width()}x{fixed[5].height()}")
    check("PAL 720x576 shown as 768x576 (4:3)", (fixed[5].width(), fixed[5].height()) == (768, 576))
    cr, cf = comb(qimg_np(raw[5])), comb(qimg_np(fixed[5]))
    print(f"  combing energy raw {cr:.2f} -> fixed {cf:.2f}")
    check("combing reduced by over half", cf < cr * 0.5)

# NTSC and upscaled-encoder sizes
fx = g.AnalogFrameFixer(False, 4/3)
check("NTSC 720x480 -> 640x480", fx(np.zeros((480, 720, 3), np.uint8)).shape[:2] == (480, 640))
check("1920x1080 stretched -> 1440x1080", fx(np.zeros((1080, 1920, 3), np.uint8)).shape[:2] == (1080, 1440))
check("already 4:3 untouched", fx(np.zeros((480, 640, 3), np.uint8)).shape[:2] == (480, 640))
f.cvbs_host_edit.setText(""); f.cvbs_pass_edit.setText("x")
check("password before IP no crash", f.cvbs_url_label.text() == "Enter the encoder's IP address.")

print("FAILED:", fails if fails else "none")
sys.exit(1 if fails else 0)
