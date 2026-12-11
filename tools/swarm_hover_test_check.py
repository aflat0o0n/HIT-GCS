#!/usr/bin/env python
"""TEMPORARY test feature "TEST: take off, hover, RTL" (GCS_Project/swarm_hover_test.py),
on three ArduCopter SITL drones standing 3 m apart (so the take-off is the
usual staged one). REMOVE together with the feature in the next build.

  1. The TEST section is there (orange, "removed in the next build").
  2. Take off + RTL, then Cancel while hovering: no RTL is sent, the drones
     keep hovering; RTL ALL brings them home.
  3. Take off + RTL with a 20 s hover: the normal staged take-off, the
     countdown starts once all are at their take-off heights, RTL comes
     20 s later, everyone lands at home.

    QT_QPA_PLATFORM=offscreen python tools/swarm_hover_test_check.py
"""
import math
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_hover_test_check"))
shutil.rmtree(WORK, ignore_errors=True)
os.makedirs(WORK)
os.environ["GCS_LOG_DIR"] = os.path.join(WORK, "flight_logs")
os.environ["OUT_DIR"] = os.path.join(WORK, "_plan_check_unused")
sys.path.insert(0, HERE)

import swarm_plan_check as spc                                  # noqa: E402
from PyQt6.QtWidgets import QApplication, QLabel, QMessageBox   # noqa: E402

g = spc.g
LOC, DRONES = spc.LOC, spc.DRONES
spc.HOMES.update({s: LOC.ll((s - 1) * 3.0, 0.0) for s in DRONES})
UDP = 14597
pump, wait_for, check, phase, now = spc.pump, spc.wait_for, spc.check, spc.phase, spc.now


def main():
    for i, sid in enumerate(DRONES):
        spc.start_sitl(i, sid)
    time.sleep(7)
    ref = {sid: spc.Referee(sid, 5761 + 10 * i) for i, sid in enumerate(DRONES)}
    for r in ref.values():
        r.start()
    app = QApplication(sys.argv)                                # noqa: F841
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    QMessageBox.warning = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    QMessageBox.exec = lambda box: 0
    win = g.GroundControlStation()
    win.resize(1600, 940)
    win.show()
    pump(2)
    win._switch_tab(4)
    sw = win._swarm_window
    sw.resize(1600, 940)
    pump(2)
    ht = sw._hover_test

    def V(s):
        return sw._vehicle(s) or {}

    def log():
        return sw.log.toPlainText()

    phase("1. Connect")
    link = spc.LossyLink([5762 + 10 * i for i in range(3)], UDP)
    link.start()
    sw.add_link(f"udpin:0.0.0.0:{UDP}")
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 90)
    check("1. three drones on one link", ok)
    ok = wait_for(lambda: all(V(s).get("ekf_ok") and (V(s).get("gps_fix") or 0) >= 3 and V(s).get("home")
                              for s in DRONES), 120)
    check("1. GPS, EKF and home on all three", ok)
    sw.rtl_base.setValue(30)
    sw.rtl_step.setValue(5)
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in log().splitlines() if "RTL altitude" in l and "accepted" in l) >= 3, 60)
    check("1. the TEST section is there, marked temporary",
          ht is not None and ht.start_btn.text() == "Take off + RTL" and ht.hover.value() == 60
          and any("removed in the next build" in lab.text() for lab in sw.findChildren(QLabel)))
    sw._select_all(True)
    pump(0.5)

    def arm_all():
        sw.group("guided")
        wait_for(lambda: all(ref[s].s["mode"] == "GUIDED" for s in DRONES), 15)
        for _ in range(10):
            sw.group("arm")
            if wait_for(lambda: all(ref[s].s["armed"] for s in DRONES), 6):
                break
            pump(3)
        wait_for(lambda: all(V(s).get("armed") for s in DRONES), 10)
        return all(ref[s].s["armed"] for s in DRONES)

    # 2 -----------------------------------------------------------------
    phase("2. Take off + RTL, then Cancel")
    check("2. armed", arm_all())
    ht.hover.setValue(20)
    ht.start()
    ok = wait_for(lambda: "RTL in" in ht.status.text(), 120)
    check("2. normal (staged) take-off, then the countdown", ok and "Staged take-off" in log()
          and "[TEST] all at take-off height" in log(),
          {s: round(ref[s].s["alt"] or 0, 1) for s in DRONES})
    pump(3)
    ht.cancel("by the operator")
    pump(25)
    check("2. Cancel: no RTL sent, the drones keep hovering in GUIDED",
          all(ref[s].s["mode"] == "GUIDED" for s in DRONES) and "[TEST] hover time over" not in log()
          and ht.run is None, {s: ref[s].s["mode"] for s in DRONES})
    sw.group("rtl", everyone=True)
    down = wait_for(lambda: all(ref[s].s["armed"] is False for s in DRONES), 300, 1)
    check("2. RTL ALL: landed", down)
    pump(3)
    # 3 -----------------------------------------------------------------
    phase("3. Take off + RTL, 20 s hover")
    check("3. armed again", arm_all())
    t0 = len(log().splitlines())
    ht.hover.setValue(20)
    ht.start()
    t_up = None
    t_rtl = {}
    end = time.time() + 200
    while time.time() < end:
        if t_up is None and "[TEST] all at take-off height" in "\n".join(log().splitlines()[t0:]):
            t_up = time.time()
        for s in DRONES:
            if s not in t_rtl and ref[s].s["mode"] == "RTL":
                t_rtl[s] = time.time()
        if len(t_rtl) == 3:
            break
        pump(0.3)
    heights = {s: round(ref[s].s["alt"] or 0, 1) for s in DRONES}
    check("3. RTL came 20 s after all reached their take-off heights, to all three",
          t_up is not None and len(t_rtl) == 3 and all(19 <= t - t_up <= 25 for t in t_rtl.values()),
          {s: round(t - (t_up or 0), 1) for s, t in t_rtl.items()})
    check("3. the log says [TEST] RTL sent", "[TEST] hover time over - RTL sent to drones 1, 2, 3" in log(),
          [l for l in log().splitlines() if "[TEST]" in l][-2:])
    down = wait_for(lambda: all(ref[s].s["armed"] is False for s in DRONES), 300, 1)
    dist = {}
    for s in DRONES:
        e, n = LOC.en(ref[s].s["lat"], ref[s].s["lon"])
        he, hn = LOC.en(*spc.HOMES[s])
        dist[s] = round(math.hypot(e - he, n - hn), 1)
    check("3. everyone landed at home", down and all(d < 3 for d in dist.values()), (dist, heights))
    phase("end")
    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(log())
    sw.grab().save(os.path.join(WORK, "swarm.png"))
    sw._force_close = True
    win.close()
    failed = [r for r in spc.RESULTS if not r["ok"]]
    print(f"\nhover test check: {len(spc.RESULTS) - len(failed)}/{len(spc.RESULTS)} checks passed; "
          f"results in {WORK}", flush=True)
    return len(failed)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for p in spc.PROCS:
            p.terminate()
    os._exit(rc)
