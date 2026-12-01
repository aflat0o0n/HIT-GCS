#!/usr/bin/env python
"""The copter on the maps spins its propellers while it flies, and stops when
it has landed.

The artwork is the team's animated SVG: assets/copter_spin.svg (rotors
animated) while flying, assets/copter.svg (the same drawing, still) on the
ground. "Flying" = armed and ArduPilot's landed state is in air / taking off
/ landing; without a landed state, more than 1 m above home.

  A. main window (Data and Plan maps), driven by telemetry, no simulator:
     still when disarmed or armed on the ground; spinning from take-off,
     in the air and while landing; still again on the ground and when
     disarmed; height fallback; the VTOL never spins; a lost link stops it;
  B. Swarm map and Plan-screen swarm overlay with one ArduCopter SITL drone:
     drawn in the drone's own GCS colour (drone_art.py); still on the
     ground, spinning after a Takeoff (and the map pixels really change
     from frame to frame), still after it lands.

    QT_QPA_PLATFORM=offscreen python tools/copter_spin_check.py
"""
import os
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
from drone_art import art_uris                                  # noqa: E402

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


def src(view, sel):
    s = js(view, f"(function(){{var i=document.querySelector('{sel} img');"
                 "return i?i.getAttribute('src'):null;})()") or ""
    return s.rsplit("/", 1)[-1]


def main():
    shutil.rmtree(WORK, ignore_errors=True)
    os.makedirs(WORK)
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
    pump(1)

    def both():
        return src(win.map_view, ".drone-rot"), src(plan.map_view, ".drone-rot")

    def step(name, data, want):
        win.update_telemetry(data)
        pump(0.6)
        got = both()
        check(f"A. {name}: {want} on the Data and Plan maps", got == (want, want), got)

    step("disarmed", {"armed": False, "landed_state": 1, "alt": 0.0}, "copter.svg")
    step("armed on the ground", {"armed": True, "landed_state": 1}, "copter.svg")
    step("taking off", {"landed_state": 3, "alt": 0.8}, "copter_spin.svg")
    step("in the air", {"landed_state": 2, "alt": 12.0}, "copter_spin.svg")
    step("landing", {"landed_state": 4, "alt": 2.0}, "copter_spin.svg")
    step("landed", {"landed_state": 1, "alt": 0.0}, "copter.svg")
    step("disarmed after landing", {"armed": False}, "copter.svg")
    win.drone_landed_state = None
    step("no landed state, armed, 3 m up (height fallback)",
         {"armed": True, "alt": 3.0}, "copter_spin.svg")
    step("no landed state, 0.3 m (down again)", {"alt": 0.3}, "copter.svg")
    check("A. map_glyph() still names the airframe ('copter')", win.map_glyph() == "copter")
    win.update_telemetry({"armed": True, "landed_state": 2, "alt": 10.0})
    pump(0.5)
    win.vehicle_buttons["vtol"].click()
    pump(0.8)
    check("A. VTOL interface: the VTOL artwork, never spinning", both() == ("vtol.svg", "vtol.svg"), both())
    win.vehicle_buttons["copter"].click()
    pump(0.8)
    check("A. back to Copter in the air: spinning again", both() == ("copter_spin.svg",) * 2, both())
    win._clear_vehicle_detection()
    pump(0.8)
    check("A. link lost: the propellers stop", both() == ("copter.svg",) * 2, both())
    win.update_telemetry({"armed": False, "landed_state": 1, "alt": 0.0})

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
    win._switch_tab(1)                     # the Plan screen shows the swarm overlay
    pump(3)

    def full(view, sel):
        return js(view, f"(function(){{var i=document.querySelector('{sel} img');"
                        "return i?i.getAttribute('src'):null;})()") or ""

    def kind(s, color):
        still, spin = art_uris(color)
        return {still: "still in its colour", spin: "spinning in its colour"}.get(s, s.rsplit("/", 1)[-1][:40])

    def swarm_srcs():
        c = sw.colors.get(1)
        return kind(full(sw.map_view, ".sw-rot"), c), kind(full(plan.map_view, ".sp-rot"), c)
    STILL, SPIN = ("still in its colour",) * 2, ("spinning in its colour",) * 2
    ok = wait_for(lambda: swarm_srcs() == STILL, 20)
    check("B. on the ground: still, in its GCS colour, on the Swarm map and the Plan overlay",
          ok, (sw.colors.get(1), swarm_srcs()))

    sw.group("guided")
    wait_for(lambda: V().get("mode") == "GUIDED", 10)
    for _ in range(8):
        sw.group("arm")
        if wait_for(lambda: V().get("armed"), 6):
            break
        pump(2)
    pump(2)
    check("B. armed on the ground: still", swarm_srcs() == STILL, swarm_srcs())
    sw.takeoff_alt.setValue(10)
    sw.group("takeoff")
    ok = wait_for(lambda: (V().get("alt_rel") or 0) > 3, 40)
    pump(2)
    check("B. after Takeoff: spinning, in its colour, on the Swarm map and the Plan overlay",
          ok and swarm_srcs() == SPIN, (V().get("alt_rel"), swarm_srcs()))
    win._switch_tab(4)
    pump(2)
    f1 = sw.map_view.grab().toImage()
    pump(0.06)
    f2 = sw.map_view.grab().toImage()
    changed = sum(1 for x in range(0, f1.width(), 2) for y in range(0, f1.height(), 2)
                  if f1.pixel(x, y) != f2.pixel(x, y))
    check("B. the propellers really turn: the Swarm map changes between frames", changed > 50, changed)
    win._switch_tab(1)
    pump(1)
    sw.group("land")
    ok = wait_for(lambda: not V().get("armed"), 90)
    pump(2)
    check("B. landed and disarmed: still again", ok and swarm_srcs() == STILL, swarm_srcs())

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
