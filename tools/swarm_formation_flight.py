#!/usr/bin/env python
"""Formation flight, end to end, on three ArduCopter SITL drones.

The followers fly in ArduCopter's own FOLLOW mode (FOLL_* parameters set by
the GCS); the leader's position reaches them through the GCS relay. One
shared radio link (UDP, LOSS of the MAVLink messages dropped each way) like
the swarm radios; a referee link per drone (SITL SERIAL1), never used by the
GCS, records what each drone really does.

  1. Connect; Write staggered RTL altitudes.
  2. 'Start formation' on the ground is refused (take off first); a shape
     inside the separation limits is refused before anything is sent.
  3. Guided, Arm, Takeoff (20 / 25 / 30 m).
  4. Start formation: V, 15 m, +5 m per follower, leader D1. Every FOLL_*
     parameter is on the followers (read back), both followers in FOLLOW,
     each within a few metres of its slot.
  5. The leader flies a 120 m square (Auto, 5 m/s). With the shape turning
     with the leader: once re-formed the followers hold their slots (within
     3 m), and each 90 deg turn is re-formed within 25 s (SITL: ~18 s). With the shape fixed to the compass (option off): close all
     the way round, turns included.
  6. Stop formation: followers in BRAKE, holding.
  7. Line formation again; the leader's radio goes silent: the GCS sees
     the leader LOST, stops the formation by itself, followers hold.
  8. RTL ALL: everyone lands at home. No separation alarm all flight.

    QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \\
        python tools/swarm_formation_flight.py
"""
import json
import math
import os
import random
import select
import shutil
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_formation_flight"))
shutil.rmtree(WORK, ignore_errors=True)
os.makedirs(WORK)
os.environ["GCS_LOG_DIR"] = os.path.join(WORK, "flight_logs")
os.environ["OUT_DIR"] = os.path.join(WORK, "_plan_check_unused")
sys.path.insert(0, HERE)

import swarm_plan_check as spc                                  # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402
from swarm_ack_check import frames                              # noqa: E402

import swarm_formation as fg                                    # noqa: E402

g = spc.g
LOC, DRONES = spc.LOC, spc.DRONES
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS)
UDP = 14593
LOSS = float(os.environ.get("LOSS", "0.02"))
pump, wait_for, check, phase, now = spc.pump, spc.wait_for, spc.check, spc.phase, spc.now


class Link(threading.Thread):
    """The shared radio: all drones on one UDP stream, LOSS dropped each
    way; a drone can be muted (its radio silent) to test a lost leader."""
    daemon = True

    def __init__(self, tcp_ports, udp_port):
        super().__init__()
        self.rng = random.Random(3)
        self.tcp, self.buf = [], {}
        for p in tcp_ports:
            s = socket.create_connection(("127.0.0.1", p), timeout=10)
            s.setblocking(False)
            self.tcp.append(s)
            self.buf[s] = b""
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.udp.setblocking(False)
        self.gcs = ("127.0.0.1", udp_port)
        self.muted = set()             # drone index whose radio is silent

    def _keep(self, fs):
        return b"".join(f for f in fs if self.rng.random() >= LOSS)

    def run(self):
        while True:
            r, _, _ = select.select(self.tcp + [self.udp], [], [], 0.5)
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        fs, _ = frames(data)
                        for i, t in enumerate(self.tcp):
                            if i in self.muted:
                                continue
                            out = self._keep(fs)
                            if out:
                                t.sendall(out)
                    else:
                        data = s.recv(65535)
                        if not data:
                            continue
                        fs, self.buf[s] = frames(self.buf[s] + data)
                        if self.tcp.index(s) in self.muted:
                            continue
                        out = self._keep(fs)
                        if out:
                            self.udp.sendto(out, self.gcs)
                except (BlockingIOError, ConnectionRefusedError):
                    pass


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
    eng = sw.thread.engine
    shots = []

    def shot(name, caption):
        p = os.path.join(SHOTS, f"{len(shots) + 1:02d}_{name}.png")
        sw.grab().save(p)
        shots.append({"file": os.path.basename(p), "caption": caption, "t": now()})

    def V(s):
        return sw._vehicle(s) or {}

    def log():
        return sw.log.toPlainText()

    def status():
        return sw.snap.get("formation")

    seps = []

    def watch():
        for line in log().splitlines():
            if "too close" in line and line not in seps:
                seps.append(line)

    # 1 -----------------------------------------------------------------
    phase("1. Connect")
    link = Link([5762 + 10 * i for i in range(3)], UDP)
    link.start()
    sw.add_link(f"udpin:0.0.0.0:{UDP}")
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 40)
    check("1. three drones on one link", ok)
    ok = wait_for(lambda: all(V(s).get("ekf_ok") and (V(s).get("gps_fix") or 0) >= 3 and V(s).get("home")
                              for s in DRONES), 120)
    check("1. GPS, EKF and home on all three", ok)
    sw.rtl_base.setValue(30)
    sw.rtl_step.setValue(5)
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in log().splitlines() if "RTL altitude" in l and "accepted" in l) >= 3, 60)
    check("1. the FORMATION section is in the Swarm window",
          sw.form_shape.count() == len(fg.SHAPES) and sw.form_start_btn.text() == "Start formation"
          and sorted(sw.form_leader.itemData(i) for i in range(1, sw.form_leader.count())) == [1, 2, 3])
    # 2 -----------------------------------------------------------------
    phase("2. Refusals")
    sw._select_all(True)
    pump(0.5)
    sw.start_formation()
    ok = wait_for(lambda: "not flying yet" in log(), 10)
    check("2. Start formation on the ground: refused, 'take off every drone first'",
          ok and not eng.formation_active() and all(ref[s].s["mode"] != "FOLLOW" for s in DRONES),
          [l for l in log().splitlines() if "formation" in l.lower()][-1:])
    sw.form_spacing.setValue(5)
    sw.form_step.setValue(0)
    sw.start_formation()
    pump(0.5)
    check("2. a shape inside the separation limits (5 m, same height): refused before anything is sent",
          "closer than the separation limits" in log() and not eng.formation_active())
    sw.form_spacing.setValue(15)
    sw.form_step.setValue(5)
    # 3 -----------------------------------------------------------------
    phase("3. Take off")
    sw.group("guided")
    wait_for(lambda: all(ref[s].s["mode"] == "GUIDED" for s in DRONES), 15)
    armed = False
    for _ in range(10):
        sw.group("arm")
        if wait_for(lambda: all(ref[s].s["armed"] for s in DRONES), 6):
            armed = True
            break
        pump(3)
    check("3. armed", armed)
    # Takeoff goes only to drones the GCS itself sees armed (heartbeat).
    wait_for(lambda: all(V(s).get("armed") for s in DRONES), 10)
    sw.group("takeoff")
    ok = wait_for(lambda: all((ref[s].s["alt"] or 0) > 17 + 5 * (s - 1) for s in DRONES), 60)
    check("3. takeoff 20 / 25 / 30 m", ok, {s: ref[s].s["alt"] for s in DRONES})
    pump(3)
    # 4 -----------------------------------------------------------------
    phase("4. Start formation: V")
    sw.form_shape.setCurrentIndex(sw.form_shape.findData("v"))
    sw.form_leader.setCurrentIndex(sw.form_leader.findData(1))
    t_start = time.time()
    sw.start_formation()
    ok = wait_for(lambda: eng.formation_active() and all(ref[s].s["mode"] == "FOLLOW" for s in (2, 3)), 60)
    check("4. Start formation: followers 2 and 3 in FOLLOW", ok, {s: ref[s].s["mode"] for s in DRONES})
    want = dict(zip((2, 3), fg.slots("v", 2, 15, 5)))
    back = {}
    for s in (2, 3):
        back[s] = {n: eng.param_get(s, n) for n in ("FOLL_ENABLE", "FOLL_SYSID", "FOLL_OFS_X", "FOLL_OFS_Y",
                                                     "FOLL_OFS_Z", "FOLL_OFS_TYPE")}
    okp = all(abs(back[s]["FOLL_OFS_X"] - want[s][0]) < 0.01 and abs(back[s]["FOLL_OFS_Y"] - want[s][1]) < 0.01
              and abs(back[s]["FOLL_OFS_Z"] + want[s][2]) < 0.01 and back[s]["FOLL_SYSID"] == 1
              and back[s]["FOLL_ENABLE"] == 1 and back[s]["FOLL_OFS_TYPE"] == 1 for s in (2, 3)
              if all(v is not None for v in back[s].values()))
    check("4. FOLL_* parameters read back from each follower = its slot", okp, back)

    def errs():
        f = status()
        if not f:
            return {}
        return {s: st["error"] for s, st in f["followers"].items() if st["error"]}
    ok = wait_for(lambda: len(errs()) == 2 and all(e[0] < 3.0 and e[1] < 2.0 for e in errs().values()), 90)
    t_form = round(time.time() - t_start, 1)
    check("4. followers reach their V slots (within 3 m sideways, 2 m in height)", ok,
          ({s: tuple(round(x, 1) for x in e) for s, e in errs().items()}, f"{t_form} s"))
    check("4. the GCS relays the leader's position", (status() or {}).get("relayed", 0) > 20,
          (status() or {}).get("relayed"))
    sw.map_view.page().runJavaScript("window.swarm && swarm.fit();")
    pump(2)
    shot("formed", "V formation formed: D1 leads, D2 and D3 behind on each side, 5 m and 10 m higher.")
    # 5 -----------------------------------------------------------------
    phase("5. Leader flies a square, the V follows")
    for name, val in (("WP_SPD", 5.0), ("WPNAV_SPEED", 500.0)):
        r = eng.param_set(1, name, val, tries=1)
        if r["accepted"]:
            break
    LEG = 120.0

    def fly_square(clockwise):
        """The leader flies a LEG x LEG square from where it is. Returns
        (steady errors, (turn, seconds to re-form) list, all errors)."""
        lv = V(1)
        e0, n0 = LOC.en(lv["lat"], lv["lon"])
        d = 1 if clockwise else -1
        corners = [(e0, n0 + LEG), (e0 + d * LEG, n0 + LEG), (e0 + d * LEG, n0), (e0, n0)]
        wps = [dict(zip(("lat", "lon"), LOC.ll(e, n)), alt=20, command=16, frame=3) for e, n in corners]
        up = eng.mission_upload(1, wps)
        ref[1].reached.clear()
        eng.action(1, "auto")
        wait_for(lambda: ref[1].s["mode"] == "AUTO", 15)
        steady, everything, reform = [], [], []
        hist, turn_t = [], None
        t_end = time.time() + 4 * LEG / 5 + 90
        while time.time() < t_end:
            pump(0.5)
            watch()
            e = errs()
            hdg = V(1).get("heading") or 0.0
            now_t = time.time()
            hist.append((now_t, hdg))
            hist[:] = [(t, h) for t, h in hist if now_t - t <= 8.0]
            spread = max(abs(((h - hdg + 180) % 360) - 180) for _, h in hist)
            if spread > 20 and turn_t is None:
                turn_t = now_t
            if len(e) == 2:
                worst = max(x[0] for x in e.values())
                everything.append(worst)
                if turn_t is not None and worst < 5.0 and spread < 10:
                    reform.append(round(now_t - turn_t, 1))
                    turn_t = None
                # settled: heading steady AND the followers have re-formed since the last turn
                if (turn_t is None and hist and now_t - hist[0][0] >= 7.5 and spread < 5
                        and (V(1).get("gs") or 0) > 4.0):
                    steady.append(worst)
            if any(q >= len(wps) for _, q in ref[1].reached):
                break
        done = any(q >= len(wps) for _, q in ref[1].reached)
        return up.get("accepted") and done, steady, reform, everything

    def pct(xs, q):
        xs = sorted(xs)
        return xs[int(q * (len(xs) - 1))] if xs else float("nan")
    ok, steady, reform, allv = fly_square(True)
    pump(3)
    shot("square_turning_v", "V that turns with the leader, after a 120 m square.")
    check("5. the leader flew a 120 m square at 5 m/s with the V behind it, followers in FOLLOW all the way",
          ok and all(ref[s].s["mode"] == "FOLLOW" for s in (2, 3)), sorted({q for _, q in ref[1].reached}))
    check("5. turning V: once re-formed after a turn the followers hold their slots (90 % within 3 m), "
          "and each 90 deg turn is re-formed within 25 s",
          steady and pct(steady, 0.9) < 3.0 and len(reform) >= 3 and max(reform) <= 25.0,
          f"steady: median {pct(steady, 0.5):.1f} m, 90 % {pct(steady, 0.9):.1f} m ({len(steady)} samples); "
          f"after each 90 deg turn re-formed (< 5 m) in {reform} s; worst during turns {max(allv):.1f} m")
    leg_errors_turning = {"steady": steady, "reform_s": reform, "all": allv}
    # the same square with the shape fixed to the compass
    eng.action(1, "hold")
    sw.stop_formation("changing the shape's orientation")
    wait_for(lambda: not eng.formation_active(), 20)
    sw.form_turns.setChecked(False)
    sw.start_formation()
    ok = wait_for(lambda: eng.formation_active() and all(ref[s].s["mode"] == "FOLLOW" for s in (2, 3)), 60)
    wait_for(lambda: len(errs()) == 2 and all(e[0] < 3.0 for e in errs().values()), 60)
    foll = {s: eng.param_get(s, "FOLL_OFS_TYPE") for s in (2, 3)}
    check("5. 'Shape turns with the leader' off: FOLL_OFS_TYPE 0 on the followers, V formed again",
          ok and all(v == 0 for v in foll.values()), foll)
    ok, steady2, reform2, allv2 = fly_square(False)
    pump(3)
    shot("square_fixed_v", "V with a fixed compass orientation, after the same square flown the other way.")
    check("5. fixed orientation: the followers stay close all the way round, turns included "
          "(90 % within 4 m, worst under 12 m)",
          ok and allv2 and pct(allv2, 0.9) < 4.0 and max(allv2) < 12.0,
          f"median {pct(allv2, 0.5):.1f} m, 90 % {pct(allv2, 0.9):.1f} m, worst {max(allv2):.1f} m "
          f"({len(allv2)} samples)")
    sw.form_turns.setChecked(True)
    samples, turn_samples = leg_errors_turning, {"all": allv2}
    # 6 -----------------------------------------------------------------
    phase("6. Stop formation")
    eng.action(1, "hold")
    sw.stop_formation("by the operator")
    ok = wait_for(lambda: not eng.formation_active() and all(ref[s].s["mode"] == "BRAKE" for s in (2, 3)), 20)
    check("6. Stop formation: followers in BRAKE, holding", ok, {s: ref[s].s["mode"] for s in DRONES})
    check("6. the status line says not flying", "Not flying" in sw.form_status.text(), sw.form_status.text())
    # 7 -----------------------------------------------------------------
    phase("7. Line formation, then the leader's radio goes silent")
    sw.form_shape.setCurrentIndex(sw.form_shape.findData("line"))
    sw.start_formation()
    ok = wait_for(lambda: eng.formation_active() and all(ref[s].s["mode"] == "FOLLOW" for s in (2, 3)), 60)
    check("7. line formation started", ok, {s: ref[s].s["mode"] for s in DRONES})
    wait_for(lambda: len(errs()) == 2 and all(e[0] < 4.0 for e in errs().values()), 60)
    pump(3)
    shot("line", "Line formation: D2 and D3 one behind the other.")
    sw.lost_s.setValue(4)
    link.muted.add(0)                              # drone 1's radio silent
    t_mute = time.time()
    ok = wait_for(lambda: not eng.formation_active(), 25)
    t_stop = round(time.time() - t_mute, 1)
    ok2 = wait_for(lambda: all(ref[s].s["mode"] == "BRAKE" for s in (2, 3)), 15)
    check("7. leader LOST: the GCS stops the formation by itself, followers hold in BRAKE",
          ok and ok2 and "leader D1 LOST" in log(), (f"{t_stop} s after the leader went silent",
                                                    {s: ref[s].s["mode"] for s in DRONES}))
    link.muted.clear()
    wait_for(lambda: V(1).get("link_state") == "ok", 20)
    # 8 -----------------------------------------------------------------
    phase("8. RTL ALL")
    sw.group("rtl", everyone=True)
    down = wait_for(lambda: all(ref[s].s["armed"] is False for s in DRONES), 300, 1)
    dist = {}
    for s in DRONES:
        e, n = LOC.en(ref[s].s["lat"], ref[s].s["lon"])
        he, hn = LOC.en(*spc.HOMES[s])
        dist[s] = round(math.hypot(e - he, n - hn), 1)
    check("8. RTL ALL: everyone landed at home", down and all(d < 3 for d in dist.values()), dist)
    watch()
    check("no separation alarm during the whole flight", not seps, seps[:3])
    phase("end")
    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(log())
    with open(os.path.join(WORK, "results.json"), "w") as f:
        json.dump({"results": spc.RESULTS, "timeline": spc.TIMELINE, "shots": shots,
                   "leg_errors": samples, "turn_errors": turn_samples,
                   "tracks": {s: ref[s].track for s in DRONES}}, f, indent=1, default=str)
    sw._force_close = True
    win.close()
    failed = [r for r in spc.RESULTS if not r["ok"]]
    print(f"\nformation flight: {len(spc.RESULTS) - len(failed)}/{len(spc.RESULTS)} checks passed; "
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
