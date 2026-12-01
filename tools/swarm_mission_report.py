#!/usr/bin/env python
"""A full swarm mission, planned and flown through the GCS, recorded for a report.

Three ArduCopter SITL drones, 15 m apart on one field, share ONE UDP link
(like the ESP32 ground station) that loses LOSS (default 3 %) of the MAVLink
messages each way. As on the first real three-drone flight, each drone's GPS
sea-level height is off by a different amount (homes at 520 / 515 / 510 m).
A referee link per drone (SITL SERIAL1), never used by the GCS, records what
each drone really does.

  1. Connect; Check; Apply fail-safe (GCS loss + battery); Write staggered RTL
     altitudes; Check again: all ready.
  2. Plan screen: drone 1 gets a survey-style route by map clicks; 'Copy
     route to others' gives drones 2 and 3 the route, shifted sideways and
     on their own height layers; 'Check spacing'; 'Upload all'; the referee
     reads every mission back from the drone.
  3. Swarm window: Arm, Auto. All three fly their missions at once.
  4. RTL ALL: each returns at its own height and lands at its own spot.

Writes OUT_DIR (default ./swarm_mission_report): results.json (checks,
timeline, missions, 2 Hz tracks, link statistics), swarm_log.txt, shots/,
and the GCS's own automatic flight log in flight_logs/.

    QT_QPA_PLATFORM=offscreen python tools/swarm_mission_report.py
"""
import json
import math
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_mission_report"))
shutil.rmtree(WORK, ignore_errors=True)
os.makedirs(WORK)
os.environ["GCS_LOG_DIR"] = os.path.join(WORK, "flight_logs")
os.environ["OUT_DIR"] = os.path.join(WORK, "_plan_check_unused")     # for the helpers' import
sys.path.insert(0, HERE)

import swarm_plan_check as spc                                  # noqa: E402  (shared helpers)
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

g = spc.g
LOC, DRONES, UDP = spc.LOC, spc.DRONES, 14591
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS)
HOME_AMSL = {1: 520.0, 2: 515.0, 3: 510.0}       # GPS sea-level heights 5 m apart (as on the real flight)
pump, wait_for, check, phase, now = spc.pump, spc.wait_for, spc.check, spc.phase, spc.now


def start_sitl(i, sid):
    d = os.path.join(WORK, f"sitl{i}")
    os.makedirs(d, exist_ok=True)
    h = spc.HOMES[sid]
    spc.PROCS.append(subprocess.Popen(
        [spc.SITL, "-w", f"-I{i}", "--sysid", str(sid), "--model", "quad",
         "--home", f"{h[0]:.7f},{h[1]:.7f},{HOME_AMSL[sid]},0", "--defaults", spc.PARM,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT))


def main():
    for i, sid in enumerate(DRONES):
        start_sitl(i, sid)
    time.sleep(7)
    ref = {sid: spc.Referee(sid, 5761 + 10 * i) for i, sid in enumerate(DRONES)}
    for r in ref.values():
        r.start()
    app = QApplication(sys.argv)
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
    shots = []

    def shot(widget, name, caption, step):
        p = os.path.join(SHOTS, f"{len(shots) + 1:02d}_{name}.png")
        widget.grab().save(p)
        shots.append({"file": os.path.basename(p), "caption": caption, "t": now(), "step": step})

    def V(s):
        return sw._vehicle(s) or {}

    def log_count(text):
        return sw.log.toPlainText().count(text)

    # 1 -----------------------------------------------------------------
    phase("1. Connect and get ready")
    link = spc.LossyLink([5762 + 10 * i for i in range(3)], UDP)
    link.start()
    sw.add_link(f"udpin:0.0.0.0:{UDP}")
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 40)
    check("1. three drones on one shared lossy link", ok, [v["sysid"] for v in sw.snap["vehicles"]])
    ok = wait_for(lambda: all(V(s).get("ekf_ok") and (V(s).get("gps_fix") or 0) >= 3 and V(s).get("home")
                              for s in DRONES), 120)
    check("1. GPS, EKF and home on all three", ok,
          {s: {k: V(s).get(k) for k in ("ekf_ok", "gps_fix", "sats", "home", "lat")} for s in DRONES})
    pump(3)
    sw.check_readiness()
    wait_for(lambda: len(sw.readiness) == 3, 60)
    pump(1)
    before = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
    shot(sw, "readiness_before", "Check on fresh drones: GCS ID, GCS-loss fail-safe and return heights not set "
         "yet; the battery fail-safe is off (details in the log).", 1)
    sw.apply_failsafe()
    ok = wait_for(lambda: log_count("Fail-safe accepted") >= 3, 90)
    check("1. Apply fail-safe accepted on all three (GCS loss + battery)", ok)
    sw.rtl_base.setValue(30)
    sw.rtl_step.setValue(5)
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines()
                         if "RTL altitude" in l and "accepted" in l) >= 3, 60)
    pump(3)
    sw.readiness = {}
    sw.check_readiness()
    wait_for(lambda: len(sw.readiness) == 3, 60)
    pump(1)
    after = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
    check("1. Check after the fixes: every drone OK, 'All drones ready for swarm flight'",
          after == ["OK"] * 3 and "All drones ready" in sw.ready_note.text(), (before, after, sw.ready_note.text()))
    shot(sw, "readiness_ok", "After Apply fail-safe and Write staggered RTL altitudes: all three drones ready "
         "(return heights 30 / 35 / 40 m).", 1)

    # 2 -----------------------------------------------------------------
    phase("2. Plan the missions on the Plan screen")
    win._switch_tab(1)
    plan = win.mission_planner_window
    plan.resize(1600, 940)
    bar = plan.swarm_bar
    wait_for(lambda: plan.map_ready, 20)
    ok = wait_for(lambda: bar.isVisible() and sorted(bar.chips) == [1, 2, 3], 15)
    check("2. Plan screen shows a 'Mission for' chip per drone", ok, sorted(bar.chips))

    def click(e, n):
        lat, lon = LOC.ll(e, n)
        before_n = len(plan.waypoints)
        plan.map_view.page().runJavaScript(
            f"lastClickSeq += 1; lastClickLat = {lat}; lastClickLon = {lon};")
        return wait_for(lambda: len(plan.waypoints) == before_n + 1, 5, 0.2)

    bar.select(1)
    pump(0.5)
    route = [(-15, 30), (-15, 90), (-30, 90), (-30, 30), (-45, 30), (-45, 90)]   # a small survey pattern
    ok = all(click(e, n) for e, n in route)
    check("2. drone 1: six map clicks became six waypoints at its height layer (20 m)",
          ok and len(plan.waypoints) == 6 and all(w["alt"] == 20 for w in plan.waypoints),
          [w["alt"] for w in plan.waypoints])
    pump(1.5)
    shot(plan, "plan_d1", "Drone 1's survey route, drawn by six clicks on the Plan screen.", 2)
    bar.copy_to_others()
    pump(1.5)
    hts = {s: spc.cruise_alt(bar.mission(s)) for s in DRONES}
    check("2. Copy route to others: drones 2 and 3 get the route on 25 m and 30 m", hts == {1: 20, 2: 25, 3: 30}, hts)
    conflicts = bar.show_check()
    check("2. Check spacing: no conflict", conflicts == [], conflicts)
    pump(1)
    shot(plan, "plan_all", "Copy route to others: the same survey for drones 2 and 3, shifted sideways and on "
         "their own heights (20 / 25 / 30 m). Check spacing: OK.", 2)
    t_up = time.time()
    bar.upload_all()
    started = wait_for(lambda: bar._job is not None, 5)
    done = wait_for(lambda: bar._job is None and started, 180, 0.5)
    up_s = round(time.time() - t_up, 1)
    marks = {s: bar._mark(s, bar.vehicles()) for s in DRONES}
    check("2. Upload all over the lossy link: every chip marked written (✓)",
          done and all(m == "✓" for m in marks.values()), (marks, f"{up_s} s"))
    same = {}
    for s in DRONES:
        on = ref[s].read_mission()
        planned = [w for w in bar.mission(s)]
        same[s] = (len(on) == len(planned) and all(
            a["command"] == b["command"] and abs(a["alt"] - b["alt"]) < 0.01
            and (b["command"] == 22 or (abs(a["lat"] - b["lat"]) < 1e-6 and abs(a["lon"] - b["lon"]) < 1e-6))
            for a, b in zip(on, planned)))
    check("2. read back from each drone: identical to the plan (takeoff added first)", all(same.values()), same)
    bar.select(None)
    pump(1.5)
    shot(plan, "plan_uploaded", "All three missions written: every chip shows ✓.", 2)

    # 3 -----------------------------------------------------------------
    phase("3. Fly the missions")
    win._switch_tab(4)
    pump(1)
    sw._select_all(True)
    armed = False
    for _ in range(10):
        sw.group("arm")
        if wait_for(lambda: all(ref[s].s["armed"] for s in DRONES), 6):
            armed = True
            break
        pump(3)
    check("3. Arm: all three armed", armed)
    t_auto = now()
    sw.group("auto")
    ok = wait_for(lambda: all(ref[s].s["mode"] == "AUTO" for s in DRONES), 15)
    check("3. Auto: each drone starts its own mission (takeoff from the plan)", ok,
          {s: ref[s].s["mode"] for s in DRONES})
    wait_for(lambda: all((ref[s].s["alt"] or 0) > 10 for s in DRONES), 40)
    pump(8)
    sw.map_view.page().runJavaScript("window.swarm && swarm.fit();")
    pump(2)
    shot(sw, "flying_swarm", "Swarm window in flight: each drone in its own colour with its heading arrow, "
         "propellers spinning, on its own height.", 3)
    win._switch_tab(1)
    pump(3)
    shot(plan, "flying_plan", "Plan screen during the flight: the live drones over their three routes.", 3)
    win._switch_tab(4)
    last = {s: len(bar.mission(s)) for s in DRONES}
    ok = wait_for(lambda: all(any(q >= last[s] for _, q in ref[s].reached) for s in DRONES), 300, 1)
    t_done = now()
    check("3. every drone reached its last waypoint", ok,
          {s: sorted({q for _, q in ref[s].reached}) for s in DRONES})
    pump(2)
    shot(sw, "mission_done", "All three missions complete: holding at their last waypoints.", 3)

    # 4 -----------------------------------------------------------------
    phase("4. RTL ALL")
    t_rtl = now()
    sw.group("rtl", everyone=True)
    wait_for(lambda: all((ref[s].s["alt"] or 0) > 28 + 5 * (s - 1) for s in DRONES), 40)
    pump(2)
    shot(sw, "rtl", "RTL ALL: each drone climbs to its own return height (30 / 35 / 40 m) and flies home.", 4)
    down = wait_for(lambda: all(ref[s].s["armed"] is False for s in DRONES), 240, 1)
    t_down = now()
    dist = {}
    for s in DRONES:
        e, n = LOC.en(ref[s].s["lat"], ref[s].s["lon"])
        he, hn = LOC.en(*spc.HOMES[s])
        dist[s] = round(math.hypot(e - he, n - hn), 1)
    check("4. all landed and disarmed at their own take-off spots", down and all(d < 3 for d in dist.values()), dist)
    pump(3)
    shot(sw, "landed", "Landed and disarmed, each on its own take-off spot.", 4)

    log = sw.log.toPlainText()
    seps = [l for l in log.splitlines() if "too close" in l]
    check("no separation alarm during the whole flight", not seps, seps[:3])
    swarm_window_mod = sys.modules[type(sw).__module__]
    swarm_window_mod.FLIGHT_LOG_IDLE_S = 3.0
    wait_for(lambda: "Flight log saved" in sw.log.toPlainText(), 20)
    logs = sorted(os.listdir(os.path.join(WORK, "flight_logs"))) if os.path.isdir(os.path.join(WORK, "flight_logs")) else []
    check("the GCS saved its own flight log (events + telemetry) by itself",
          any(f.endswith("_events.log") for f in logs) and any(f.endswith("_telemetry.csv") for f in logs), logs)
    phase("end")

    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(sw.log.toPlainText())
    out = {"loss": spc.LOSS, "link": {"sent": link.sent, "dropped": link.dropped},
           "results": spc.RESULTS, "timeline": spc.TIMELINE, "shots": shots, "upload_s": up_s,
           "times": {"auto": t_auto, "missions_done": t_done, "rtl": t_rtl, "landed": t_down},
           "missions": {s: bar.mission(s) for s in DRONES}, "homes": {s: spc.HOMES[s] for s in DRONES},
           "home_amsl": HOME_AMSL, "colors": {s: sw.colors.get(s) for s in DRONES},
           "tracks": {s: ref[s].track for s in DRONES},
           "reached": {s: ref[s].reached for s in DRONES}, "home_error_m": dist, "flight_logs": logs}
    with open(os.path.join(WORK, "results.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    sw._force_close = True
    win.close()
    failed = [r for r in spc.RESULTS if not r["ok"]]
    print(f"\nswarm mission report: {len(spc.RESULTS) - len(failed)}/{len(spc.RESULTS)} checks passed; "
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
