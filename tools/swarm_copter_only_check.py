#!/usr/bin/env python
"""The Swarm is for copters only: a VTOL on a swarm link is shown, never commanded.

One ArduCopter SITL (system ID 1) and one ArduPlane QuadPlane SITL (system ID
2), each on its own TCP link into the Swarm window. Checks:

  1. both appear; the copter is a swarm drone, the VTOL's card reads
     'VTOL - not in the Swarm', its tick box is off and cannot be ticked,
     and the event log says why;
  2. a group command (Guided) goes to the copter only; the confirmation
     lists the VTOL under 'Not sent to' with the reason;
  3. the engine refuses every direct command / mission / parameter job to
     the VTOL ('the Swarm is for copters only');
  4. readiness and Write RTL altitudes skip the VTOL;
  5. the Plan screen has a chip for the copter only, and a note naming the
     VTOL as not in the swarm;
  6. a swarm mission holding a VTOL_TAKEOFF item is not written;
  7. the VTOL still flies nothing: its mode never changed.

    QT_QPA_PLATFORM=offscreen SITL=.../arducopter PARM=.../copter.parm \\
        PLANE=.../arduplane QPARM=.../quadplane_gcs.parm python tools/swarm_copter_only_check.py

Exit status is the number of failed checks.
"""
import os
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
PLANE = os.environ.get("PLANE", "/tmp/claude-0/sitl/arduplane")
QPARM = os.environ.get("QPARM", "/tmp/claude-0/sitl/quadplane_gcs.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_copter_only_check"))
os.makedirs(WORK, exist_ok=True)

from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

RESULTS, PROCS = [], []
T0 = time.time()


def note(m):
    print(f"[{time.time() - T0:6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


def start(binary, inst, sysid, model, parm, home):
    d = os.path.join(WORK, f"sitl{inst}")
    os.makedirs(d, exist_ok=True)
    PROCS.append(subprocess.Popen(
        [binary, "-w", f"-I{inst}", "--sysid", str(sysid), "--model", model,
         "--home", home, "--defaults", parm,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT))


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


def main():
    start(SITL, 0, 1, "quad", PARM, "33.675,72.95,520,0")
    start(PLANE, 1, 2, "quadplane", QPARM, "33.675,72.9503,520,0")
    time.sleep(8)
    app = QApplication(sys.argv)
    DIALOGS = []

    def yes(*a, **k):
        DIALOGS.append(a[2] if len(a) > 2 else "")
        return QMessageBox.StandardButton.Yes
    QMessageBox.question = staticmethod(yes)
    QMessageBox.warning = staticmethod(yes)

    def fake_exec(box):
        DIALOGS.append(box.text())
        return 0
    QMessageBox.exec = fake_exec

    win = g.GroundControlStation()
    win.show()
    pump(2)
    win._switch_tab(4)
    sw = win._swarm_window
    pump(2)
    sw.add_link("tcp:127.0.0.1:5762")
    sw.add_link("tcp:127.0.0.1:5772")
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2], 60)
    wait_for(lambda: all((sw._vehicle(s) or {}).get("lat") for s in (1, 2)), 60)
    pump(2)
    v1, v2 = sw._vehicle(1), sw._vehicle(2)
    check("1. copter and VTOL both shown", ok, [(v["sysid"], v["family"]) for v in sw.snap["vehicles"]])
    check("1. copter is a swarm drone; the VTOL has no swarm interface",
          v1["interface"] == "copter" and v2["interface"] is None, (v1["interface"], v2["interface"], v2["family"]))
    card = sw.cards[2]
    check("1. VTOL card reads 'VTOL / plane - not in the Swarm', tick box off and disabled",
          card.kind.text() == "VTOL / plane - not in the Swarm" and not card.check.isChecked()
          and not card.check.isEnabled(), (card.kind.text(), card.check.isChecked(), card.check.isEnabled()))
    sw._select_all(True)
    check("1. 'All' does not tick the VTOL", not card.check.isChecked() and sw.cards[1].check.isChecked())
    log = sw.log.toPlainText()
    check("1. event log says the VTOL is not in the swarm, and why",
          "copters only" in log and "Drone 2" in log, [l for l in log.splitlines() if "copters only" in l][:1])

    mode2 = v2["mode"]
    n = len(DIALOGS)
    sw._select_all(True)
    sw.group("guided", everyone=True)
    pump(3)
    text = "\n".join(DIALOGS[n:])
    check("2. group command: the VTOL is listed under 'Not sent to' with the reason",
          "Not sent to" in text and "Drone 2: VTOL / plane - the Swarm is for copters only" in text, text.replace("\n", " | ")[-220:])
    check("2. the copter got the command", wait_for(lambda: sw._vehicle(1)["mode"] == "GUIDED", 8),
          sw._vehicle(1)["mode"])

    eng = sw.thread.engine
    refused = {}
    for name, fn in (("arm", lambda: eng.arm(2, True)), ("mode", lambda: eng.action(2, "rtl")),
                     ("takeoff", lambda: eng.takeoff(2, 20)),
                     ("mission upload", lambda: eng.mission_upload(2, [])),
                     ("mission start", lambda: eng.mission_start(2)),
                     ("RTL altitude", lambda: eng.rtl_alt_param(2, 30)),
                     ("readiness", lambda: eng.readiness(2))):
        try:
            fn()
            refused[name] = "NOT refused"
        except ValueError as e:
            refused[name] = "copters only" in str(e)
    check("3. engine refuses every command, mission and parameter job to the VTOL",
          all(v is True for v in refused.values()), refused)

    sw.check_readiness()
    wait_for(lambda: 1 in sw.readiness, 30)
    pump(2)
    rows = [sw.ready_table.item(r, 0).text() for r in range(sw.ready_table.rowCount())]
    check("4. readiness checks the copter only", rows == ["D1"] and 2 not in sw.readiness, rows)
    n = len(DIALOGS)
    sw.write_rtl_altitudes()
    pump(1)
    text = "\n".join(DIALOGS[n:])
    check("4. Write RTL altitudes lists the copter only", "Drone 1" in text and "Drone 2" not in text, text)

    win._switch_tab(1)
    plan = win.mission_planner_window
    bar = plan.swarm_bar
    wait_for(lambda: plan.map_ready and bar.isVisible(), 20)
    pump(2)
    check("5. Plan screen: a chip for the copter only",
          sorted(bar.chips) == [1], sorted(bar.chips))
    check("5. Plan screen notes the VTOL is not in the swarm",
          "drone 2" in bar.not_swarm.text() and "copters only" in bar.not_swarm.text(), bar.not_swarm.text())

    bar.select(1)
    lat, lon = sw._vehicle(1)["lat"], sw._vehicle(1)["lon"]
    plan.waypoints = [{"lat": 0, "lon": 0, "alt": 20, "command": 84, "frame": 3,
                       "param1": 0, "param2": 0, "param3": 0, "param4": 0},
                      {"lat": lat + 0.0003, "lon": lon, "alt": 20, "command": 16, "frame": 3,
                       "param1": 0, "param2": 0, "param3": 0, "param4": 0}]
    plan._refresh_wp_table()
    plan.write_mission()
    pump(1)
    st = plan.status_label.text()
    check("6. a swarm mission with a VTOL_TAKEOFF item is not written",
          bar._job is None and "VTOL_TAKEOFF" in st and "copters only" in st, st)

    check("7. the VTOL's mode never changed", sw._vehicle(2)["mode"] == mode2, (mode2, sw._vehicle(2)["mode"]))
    sw._force_close = True
    win.close()
    failed = [n for n, ok in RESULTS if not ok]
    print(f"\nswarm copter-only check: {len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed", flush=True)
    return len(failed)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for p in PROCS:
            p.terminate()
    sys.exit(rc)
