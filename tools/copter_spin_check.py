#!/usr/bin/env python
"""The copter on the maps: the team's animated drawing, propellers always
spinning (fast), at about the VTOL's size, with its heading arrow.

assets/copter.svg is the drawing with four rotor groups each turned by an SVG
animation (0.1 s a turn). It is the only copter artwork: drawn on the ground
and in the air alike. The swarm maps re-shade its body in each drone's GCS
colour (GCS_Project/drone_art.py).

  A. main window (Data and Plan maps), no simulator: the copter interface
     draws copter.svg (animated, 0.1 s a turn), scaled to 78 % so it takes
     about the VTOL's space, with the gold heading arrow; the propellers turn
     (the map changes between frames) with the drone on the ground; the VTOL
     interface draws vtol.svg full size and still;
  B. Swarm map and Plan-screen swarm overlay with one ArduCopter SITL drone:
     drawn in its own colour, 34 px (the VTOL box is 44 px), with the arrow;
     spinning on the ground (frames differ) and still spinning in flight.

    QT_QPA_PLATFORM=offscreen python tools/copter_spin_check.py
"""
import os
import re
import shutil
import subprocess
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
SITL = os.environ.get("SITL", "/tmp/claude-0/sitl/arducopter")
PARM = os.environ.get("PARM", "/tmp/claude-0/sitl/copter.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "copter_spin_check"))
os.environ.setdefault("GCS_LOG_DIR", os.path.join(WORK, "flight_logs"))

from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402
from drone_art import art_uri                                   # noqa: E402

RESULTS, PROCS = [], []
T0 = time.time()


def note(m):
    print(f"[{time.time() - T0:6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


def pump(s):
    loop = QEventLoop()
    QTimer.singleShot(int(s * 1000), loop.quit)
    loop.exec()


def wait_for(cond, t, step=0.3):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        pump(step)
    return bool(cond())


def js(view, code):
    box = {}
    view.page().runJavaScript(code, lambda r: box.__setitem__("r", r))
    for _ in range(50):
        if "r" in box:
            break
        pump(0.1)
    return box.get("r")


def img(view, sel):
    """src, width and transform of the first marker image under `sel`."""
    return js(view, f"(function(){{var i=document.querySelector('{sel} img'); if(!i) return null;"
                    "return {src:i.getAttribute('src'), w:i.width, tf:i.style.transform||'',"
                    "arrow:!!i.parentNode.querySelector('svg')};})()") or {}


def turning(view):
    """Do the propellers turn? Two grabs of the map a moment apart differ."""
    f1 = view.grab().toImage()
    pump(0.04)
    f2 = view.grab().toImage()
    return sum(1 for x in range(0, f1.width(), 2) for y in range(0, f1.height(), 2)
               if f1.pixel(x, y) != f2.pixel(x, y))


def main():
    shutil.rmtree(WORK, ignore_errors=True)
    os.makedirs(WORK)
    with open(os.path.join(ROOT, "GCS_Project", "assets", "copter.svg"), encoding="utf-8") as f:
        art = f.read()
    durs = re.findall(r'<animateTransform[^>]*dur="([0-9.]+)s"', art)
    check("0. copter.svg: four rotors animated, 0.1 s a turn", durs == ["0.1"] * 4, durs)
    check("0. the old two-file set-up is gone (no copter_spin.svg)",
          not os.path.exists(os.path.join(ROOT, "GCS_Project", "assets", "copter_spin.svg")))

    app = QApplication(sys.argv)
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    win = g.GroundControlStation()
    win.show()
    pump(2)
    win._switch_tab(1)                     # creates the Plan screen
    pump(2)
    plan = win.mission_planner_window
    wait_for(lambda: win.map_ready and plan.map_ready, 30)
    win._switch_tab(0)
    pump(1)

    # A. main window ------------------------------------------------------
    win.vehicle_buttons["copter"].click()
    pump(0.5)
    win.update_position(33.675, 72.95)
    plan.update_drone_position(33.675, 72.95, 0.0)
    win.update_telemetry({"armed": False, "alt": 0.0, "heading": 30.0})
    win.map_view.page().runJavaScript("map.setView([33.675, 72.95], 19);")
    pump(1.5)
    d, p = img(win.map_view, ".drone-rot"), img(plan.map_view, ".drone-rot")
    check("A. Copter: copter.svg on the Data and Plan maps, on the ground",
          d.get("src", "").endswith("/copter.svg") and p.get("src", "").endswith("/copter.svg"),
          (d.get("src"), p.get("src")))
    check("A. drawn at 78 % so it takes about the VTOL's space, with the heading arrow",
          "scale(0.78)" in d.get("tf", "") and d.get("arrow"), d)
    n = turning(win.map_view)
    check("A. propellers turn with the drone on the ground, disarmed (the map changes between frames)", n > 20, n)
    win.update_telemetry({"armed": True, "alt": 12.0})
    pump(0.8)
    check("A. still the same spinning drawing in flight",
          img(win.map_view, ".drone-rot").get("src", "").endswith("/copter.svg"))
    win.vehicle_buttons["vtol"].click()
    pump(1)
    v = img(win.map_view, ".drone-rot")
    n = turning(win.map_view)
    check("A. VTOL: vtol.svg, full size, not animated",
          v.get("src", "").endswith("/vtol.svg") and "scale" not in v.get("tf", "") and n == 0, (v, n))
    win.vehicle_buttons["copter"].click()
    pump(0.5)
    win.update_telemetry({"armed": False, "alt": 0.0})

    # B. Swarm map + Plan overlay, one SITL copter -------------------------
    d = os.path.join(WORK, "sitl")
    os.makedirs(d)
    PROCS.append(subprocess.Popen(
        [SITL, "-w", "-I0", "--sysid", "1", "--model", "quad", "--home", "33.675,72.95,520,0",
         "--defaults", PARM, "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT))
    time.sleep(6)
    win._switch_tab(4)
    sw = win._swarm_window
    pump(2)
    sw.add_link("tcp:127.0.0.1:5762")
    V = lambda: sw._vehicle(1) or {}
    ok = wait_for(lambda: V().get("ekf_ok") and (V().get("gps_fix") or 0) >= 3, 120)
    check("B. drone 1 LIVE with GPS and EKF", ok)
    pump(2)
    sw.map_view.page().runJavaScript("map.setView([33.675, 72.95], 19);")
    pump(2)
    color = sw.colors.get(1)
    s = img(sw.map_view, ".sw-rot")
    check("B. Swarm map: drone 1 in its own colour, 34 px (VTOL box 44 px), with its arrow",
          s.get("src") == art_uri(color) and s.get("w") == 34 and s.get("arrow"),
          (color, s.get("w"), s.get("arrow"), (s.get("src") or "")[:30]))
    n = turning(sw.map_view)
    check("B. propellers turn on the ground, disarmed (Swarm map frames differ)", n > 20, n)
    win._switch_tab(1)
    pump(3)
    pl = img(plan.map_view, ".sp-rot")
    check("B. Plan overlay: the same coloured, spinning drone, with its arrow",
          pl.get("src") == art_uri(color) and pl.get("arrow"), (pl.get("w"), pl.get("arrow")))
    win._switch_tab(4)
    pump(1)
    sw.group("guided")
    wait_for(lambda: V().get("mode") == "GUIDED", 10)
    for _ in range(8):
        sw.group("arm")
        if wait_for(lambda: V().get("armed"), 6):
            break
        pump(2)
    sw.takeoff_alt.setValue(10)
    sw.group("takeoff")
    ok = wait_for(lambda: (V().get("alt_rel") or 0) > 3, 40)
    pump(2)
    n = turning(sw.map_view)
    check("B. in flight: still the same coloured drone, propellers turning",
          ok and img(sw.map_view, ".sw-rot").get("src") == art_uri(color) and n > 20, (V().get("alt_rel"), n))
    sw.group("land")
    wait_for(lambda: not V().get("armed"), 90)

    sw._force_close = True
    win.close()
    print(f"\ncopter spin check: {sum(RESULTS)}/{len(RESULTS)} checks passed", flush=True)
    return len(RESULTS) - sum(RESULTS)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for p in PROCS:
            p.terminate()
    os._exit(rc)
