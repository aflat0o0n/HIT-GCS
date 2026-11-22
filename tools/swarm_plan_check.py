#!/usr/bin/env python
"""Swarm missions from the Plan screen, end to end, on three SITL drones.

Three ArduCopter SITL drones share ONE UDP link (like the ESP32-S3) through a
relay that drops LOSS (default 3 %) of MAVLink messages at random, both ways.
A referee link per drone (SITL SERIAL1), never used by the GCS, reads each
drone's mission back and watches the flight.

  1. Plan screen shows a 'Mission for' chip per drone.
  2. Drone 1's route is drawn by clicking the map.
  3. 'Copy route to others' gives drones 2 and 3 the route, shifted sideways
     and on their own heights; 'Check spacing' finds no conflict.
  4. Drone 2 is re-planned to cross drone 1's route at the same height:
     'Check spacing' finds the conflict.
  5. 'Upload all': the spacing dialog offers 'Fix with height layers', the
     fix is applied, every mission is written over the lossy link, and the
     referee reads each one back from the drone: identical.
  6. 'This vehicle' still has its own (empty) plan; Write there still uses
     the header connection ('Not connected').
  7. From the Swarm window: Guided, Arm, Auto. Each drone flies its own
     mission (starting with the takeoff the plan added), on its own height;
     no separation alarm. RTL ALL, everyone lands at home.

    QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \\
        python tools/swarm_plan_check.py

Writes OUT_DIR (default ./swarm_plan_check): results.json, swarm_log.txt,
shots/. Exit status is the number of failed checks.
"""
import json
import math
import os
import queue
import random
import select
import socket
import subprocess
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
sys.path.insert(0, HERE)
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
SITL = os.environ.get("SITL", "/tmp/claude-0/sitl/arducopter")
PARM = os.environ.get("PARM", "/tmp/claude-0/sitl/copter.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_plan_check"))
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS, exist_ok=True)
LOSS = float(os.environ.get("LOSS", "0.03"))
UDP = 14590
ORIGIN = (33.675, 72.95)
DRONES = (1, 2, 3)
SPACING = 15.0

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402
from swarm_ack_check import frames                              # noqa: E402
from swarm_plan import Local, cruise_alt                        # noqa: E402

C = mavutil.mavlink
RESULTS, PROCS, TIMELINE = [], [], []
T0 = time.time()
LOC = Local(*ORIGIN)
HOMES = {s: LOC.ll((s - 1) * SPACING, 0.0) for s in DRONES}


def now():
    return round(time.time() - T0, 1)


def note(m):
    print(f"[{now():6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append({"name": name, "ok": bool(ok), "detail": str(detail)[:400], "t": now()})
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


def phase(name):
    TIMELINE.append({"t": now(), "phase": name})
    note(f"=== {name}")


def start_sitl(i, sid):
    d = os.path.join(WORK, f"sitl{i}")
    os.makedirs(d, exist_ok=True)
    h = HOMES[sid]
    PROCS.append(subprocess.Popen(
        [SITL, "-w", f"-I{i}", "--sysid", str(sid), "--model", "quad",
         "--home", f"{h[0]:.7f},{h[1]:.7f},520,0", "--defaults", PARM,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT))


class LossyLink(threading.Thread):
    """The shared radio: all drones on one UDP stream; LOSS of the MAVLink
    messages dropped at random in each direction."""
    daemon = True

    def __init__(self, tcp_ports, udp_port):
        super().__init__()
        self.rng = random.Random(5)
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
        self.sent = self.dropped = 0

    def _keep(self, fs):
        keep = []
        for f in fs:
            self.sent += 1
            if self.rng.random() < LOSS:
                self.dropped += 1
            else:
                keep.append(f)
        return b"".join(keep)

    def run(self):
        while True:
            r, _, _ = select.select(self.tcp + [self.udp], [], [], 0.5)
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        fs, _ = frames(data)
                        for t in self.tcp:                 # each drone hears on its own
                            out = self._keep(fs)
                            if out:
                                t.sendall(out)
                    else:
                        data = s.recv(65535)
                        if not data:
                            continue
                        fs, self.buf[s] = frames(self.buf[s] + data)
                        out = self._keep(fs)
                        if out:
                            self.udp.sendto(out, self.gcs)
                except (BlockingIOError, ConnectionRefusedError):
                    pass


class Referee(threading.Thread):
    """SITL SERIAL1 per drone: flight state, and the mission really on board."""
    daemon = True

    def __init__(self, sid, port):
        super().__init__()
        self.sid, self.port = sid, port
        self.s = {"mode": None, "armed": None, "alt": None, "lat": None, "lon": None}
        self.track, self.reached, self.texts = [], [], []
        self.req = queue.Queue()
        self.mission = None
        self.ready = threading.Event()

    def read_mission(self, timeout=30):
        self.mission = None
        self.req.put("read")
        end = time.time() + timeout
        while time.time() < end and self.mission is None:
            time.sleep(0.2)
        return self.mission

    def _download(self, m):
        m.mav.mission_request_list_send(m.target_system, m.target_component, 0)
        cnt = m.recv_match(type="MISSION_COUNT", blocking=True, timeout=5)
        if cnt is None:
            return None
        items = []
        for seq in range(cnt.count):
            m.mav.mission_request_int_send(m.target_system, m.target_component, seq, 0)
            it = m.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=5)
            if it is None:
                return None
            items.append({"seq": it.seq, "command": it.command, "lat": it.x / 1e7,
                          "lon": it.y / 1e7, "alt": it.z})
        m.mav.mission_ack_send(m.target_system, m.target_component, 0, 0)
        return [x for x in items if x["seq"] != 0]

    def run(self):
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=200)
        m.wait_heartbeat(timeout=60)
        m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 5, 1)
        self.ready.set()
        last = 0
        while True:
            try:
                if self.req.get_nowait() == "read":
                    self.mission = self._download(m) or []
            except queue.Empty:
                pass
            x = m.recv_match(blocking=True, timeout=0.2)
            if x is None:
                continue
            t = x.get_type()
            if t == "HEARTBEAT" and x.get_srcComponent() == 1 and x.type != 6:
                self.s["mode"], self.s["armed"] = m.flightmode, bool(x.base_mode & 128)
            elif t == "GLOBAL_POSITION_INT":
                self.s.update(alt=x.relative_alt / 1000.0, lat=x.lat / 1e7, lon=x.lon / 1e7)
                if time.time() - last > 0.5 and abs(self.s["lat"]) > 1:
                    last = time.time()
                    e, n = LOC.en(self.s["lat"], self.s["lon"])
                    self.track.append([now(), round(e, 2), round(n, 2), round(self.s["alt"], 2),
                                       self.s["mode"], self.s["armed"]])
            elif t == "MISSION_ITEM_REACHED":
                if not self.reached or self.reached[-1][1] != x.seq:
                    self.reached.append((now(), x.seq))
            elif t == "STATUSTEXT":
                self.texts.append((now(), x.text))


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
    for i, sid in enumerate(DRONES):
        start_sitl(i, sid)
    time.sleep(7)
    ref = {sid: Referee(sid, 5761 + 10 * i) for i, sid in enumerate(DRONES)}
    for r in ref.values():
        r.start()
    app = QApplication(sys.argv)
    PICK = {"fix": "Fix with height layers"}

    def yes(*a, **k):
        return QMessageBox.StandardButton.Yes
    QMessageBox.question = staticmethod(yes)
    QMessageBox.warning = staticmethod(yes)
    DIALOGS = []

    def fake_exec(box):
        DIALOGS.append(box.text())
        for b in box.buttons():
            if b.text().startswith("Arm all") or b.text() == PICK["fix"]:
                b.click()
                return 0
        return 0
    QMessageBox.exec = fake_exec

    main_win = g.GroundControlStation()
    main_win.resize(1400, 860)
    main_win.show()
    pump(2)
    main_win._switch_tab(4)
    sw = main_win._swarm_window
    sw.resize(1280, 760)
    pump(2)
    shots = []

    def shot(win, name, caption, step):
        p = os.path.join(SHOTS, f"{len(shots) + 1:02d}_{name}.png")
        win.grab().save(p)
        shots.append({"file": os.path.basename(p), "caption": caption, "t": now(), "step": step})

    def V(s):
        return sw._vehicle(s) or {}

    phase("1. Connect and open the Plan screen")
    link = LossyLink([5762 + 10 * i for i in range(3)], UDP)
    link.start()
    sw.add_link(f"udpin:0.0.0.0:{UDP}")
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 40)
    wait_for(lambda: all(V(s).get("lat") and V(s).get("home") for s in DRONES), 60)
    check("1. three drones on one lossy link in the Swarm window", ok, [v["sysid"] for v in sw.snap["vehicles"]])
    main_win._switch_tab(1)
    plan = main_win.mission_planner_window
    plan.resize(1280, 800)
    bar = plan.swarm_bar
    wait_for(lambda: plan.map_ready, 20)
    ok = wait_for(lambda: bar.isVisible() and sorted(bar.chips) == [1, 2, 3], 15)
    check("1. Plan screen shows a 'Mission for' chip per drone", ok, sorted(bar.chips))

    def click(e, n):
        lat, lon = LOC.ll(e, n)
        before = len(plan.waypoints)
        plan.map_view.page().runJavaScript(
            f"lastClickSeq += 1; lastClickLat = {lat}; lastClickLon = {lon};")
        return wait_for(lambda: len(plan.waypoints) == before + 1, 5, 0.2)

    phase("2. Plan drone 1 by clicking the map")
    bar.select(1)
    pump(0.5)
    route1 = [(-10, 25), (-10, 75), (-40, 75), (-40, 25)]
    clicks = all(click(e, n) for e, n in route1)
    alts = [w["alt"] for w in plan.waypoints]
    check("2. drone 1: four map clicks became four waypoints at its height layer (20 m)",
          clicks and len(plan.waypoints) == 4 and all(a == 20 for a in alts), alts)
    pump(1.5)
    shot(plan, "plan_d1", "Drone 1's route planned on the Plan screen (chips per drone at the top of the list).", 2)

    phase("3. Copy the route to drones 2 and 3")
    bar.copy_to_others()
    pump(1.5)
    m2, m3 = bar.mission(2), bar.mission(3)
    e1, n1 = LOC.en(bar.mission(1)[0]["lat"], bar.mission(1)[0]["lon"])
    e2, n2 = LOC.en(m2[0]["lat"], m2[0]["lon"])
    e3, n3 = LOC.en(m3[0]["lat"], m3[0]["lon"])
    side = (round(math.hypot(e2 - e1, n2 - n1), 1), round(math.hypot(e3 - e1, n3 - n1), 1))
    hts = (cruise_alt(bar.mission(1)), cruise_alt(m2), cruise_alt(m3))
    check("3. copies shifted sideways 15 m / 30 m, on heights 20 / 25 / 30 m",
          len(m2) == 4 and len(m3) == 4 and abs(side[0] - 15) < 0.5 and abs(side[1] - 30) < 0.5
          and hts == (20, 25, 30), f"sideways {side} m, heights {hts}")
    conflicts = bar.show_check()
    check("3. 'Check spacing': copied routes are clear of each other", conflicts == [], conflicts)
    bar.select(2)
    pump(1.5)
    shot(plan, "copied", "Route copied: drone 2 selected (editable), drones 1 and 3 shown faint in their colours.", 3)

    phase("4. Re-plan drone 2 to cross drone 1's route at the same height")
    plan.clear_waypoints()
    for e, n in [(-25, 10), (-25, 90)]:
        click(e, n)
    for w in plan.waypoints:
        w["alt"] = 20.0                         # the operator types 20 m in the table
    plan._refresh_wp_table()
    conflicts = bar.show_check()
    check("4. 'Check spacing' finds drone 2 crossing drone 1 at the same height",
          any({c["a"], c["b"]} == {1, 2} and c["v"] < 3 for c in conflicts),
          [(c["a"], c["b"], c["h"], c["v"]) for c in conflicts])
    pump(1)
    shot(plan, "conflict", "Drone 2 re-planned to cross drone 1's route at 20 m: Check spacing reports it.", 4)

    phase("5. Upload all (fix with height layers)")
    n_dialogs = len(DIALOGS)
    bar.upload_all()
    spacing_dialog = any("too close" in d.lower() or "closer than" in d for d in DIALOGS[n_dialogs:])
    started = wait_for(lambda: bar._job is not None, 5)
    t_up = time.time()
    done = wait_for(lambda: bar._job is None and started, 120, 0.5)
    up_s = round(time.time() - t_up, 1)
    res = {s: r.get("accepted") for s, a, r in getattr(bar, "results", []) if a == "upload"}
    check("5. the spacing dialog offered 'Fix with height layers' and it was applied",
          spacing_dialog and cruise_alt(bar.mission(2)) == 25 and bar.check() == [],
          f"drone 2 now at {cruise_alt(bar.mission(2))} m, remaining conflicts {bar.check()}")
    check("5. all three missions written over the lossy link, one after another",
          done and res == {1: True, 2: True, 3: True}, f"{res}, {up_s} s")
    marks = {s: bar._mark(s, bar.vehicles()) for s in DRONES}
    check("5. chips show every drone as written (✓)", all(m == "✓" for m in marks.values()), marks)
    same = {}
    for s in DRONES:
        on_board = ref[s].read_mission()
        planned = [w for w in bar.mission(s)]
        ok = on_board is not None and len(on_board) >= len(planned)
        if ok:
            # the engine may add a leg under a positioned takeoff; compare item by item otherwise
            ok = all(int(a["command"]) == int(b["command"]) and abs(a["alt"] - b["alt"]) < 0.05 and
                     (abs(a["lat"] - b["lat"]) < 2e-7 and abs(a["lon"] - b["lon"]) < 2e-7 or
                      int(b["command"]) == 22)
                     for a, b in zip(on_board, planned))
        same[s] = (ok, len(on_board or []), len(planned))
    check("5. referee reads each mission back from the drone: identical to the plan",
          all(v[0] for v in same.values()), same)
    bar.select(1)
    pump(1.5)
    shot(plan, "uploaded", "After Upload all: height layers 20 / 25 / 30 m, every chip marked written.", 5)

    phase("6. 'This vehicle' is still the header connection")
    bar.select(None)
    pump(0.5)
    plan.write_mission()
    st = plan.status_label.text()
    check("6. 'This vehicle' keeps its own plan; Write there still uses the header link",
          plan.waypoints == [] and "Not connected" in st, st)

    phase("7. Fly: readiness, Guided, Arm, Auto from the Swarm window")
    main_win._switch_tab(4)
    sw.apply_failsafe()
    wait_for(lambda: sw.log.toPlainText().count("Fail-safe accepted") >= 3, 60)
    sw.rtl_base.setValue(30)
    sw.rtl_step.setValue(5)
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines()
                         if "RTL altitude" in l and "accepted" in l) >= 3, 60)
    for s, c in sw.cards.items():
        c.check.setChecked(True)
    sw.group("guided")
    wait_for(lambda: all(ref[s].s["mode"] == "GUIDED" for s in DRONES), 10)
    armed = False
    for _ in range(10):
        sw._select_all(True)
        sw.group("arm")
        if wait_for(lambda: all(ref[s].s["armed"] for s in DRONES), 6):
            armed = True
            break
        pump(3)
    check("7. all three armed", armed)
    sw.group("auto")
    ok = wait_for(lambda: all(ref[s].s["mode"] == "AUTO" for s in DRONES), 15)
    check("7. Auto on all three: each starts its own mission (takeoff from the plan)", ok,
          {s: ref[s].s["mode"] for s in DRONES})
    pump(25)
    shot(sw, "flying_swarm", "Swarm window: the three missions flying at once.", 7)
    main_win._switch_tab(1)
    pump(2)
    shot(plan, "flying_plan", "Plan screen during the flight: live drone markers over the three routes.", 7)
    main_win._switch_tab(4)
    last = {s: len(bar.mission(s)) for s in DRONES}
    ok = wait_for(lambda: all(any(q >= last[s] for _, q in ref[s].reached) for s in DRONES), 240, 1)
    reached = {s: sorted({q for _, q in ref[s].reached}) for s in DRONES}
    check("7. every drone reached its last waypoint", ok, reached)
    cruise = {}
    for s in DRONES:
        a = [p[3] for p in ref[s].track if p[4] == "AUTO" and p[3] > 5]
        cruise[s] = round(sorted(a)[len(a) // 2], 1) if a else None
    check("7. each drone flew on its own height layer (20 / 25 / 30 m)",
          all(cruise[s] is not None and abs(cruise[s] - (15 + 5 * s)) < 1.5 for s in DRONES), cruise)
    sep = [str(k) for k in sw._alarm_keys if k[0] == "separation"]
    log = sw.log.toPlainText()
    check("7. no separation alarm during the flight", "too close" not in log, sep)

    phase("8. RTL ALL")
    sw.group("rtl", everyone=True)
    down = wait_for(lambda: all(ref[s].s["armed"] is False for s in DRONES), 240, 1)
    dist = {}
    for s in DRONES:
        e, n = LOC.en(ref[s].s["lat"], ref[s].s["lon"])
        he, hn = LOC.en(*HOMES[s])
        dist[s] = round(math.hypot(e - he, n - hn), 1)
    check("8. all landed and disarmed at their own homes", down and all(d < 3 for d in dist.values()), dist)
    phase("end")

    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(sw.log.toPlainText())
    out = {"loss": LOSS, "link": {"sent": link.sent, "dropped": link.dropped},
           "results": RESULTS, "timeline": TIMELINE, "shots": shots, "upload_s": up_s,
           "missions": {s: bar.mission(s) for s in DRONES},
           "tracks": {s: ref[s].track for s in DRONES},
           "reached": {s: ref[s].reached for s in DRONES}, "cruise": cruise, "home_error_m": dist}
    with open(os.path.join(WORK, "results.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    sw._force_close = True
    main_win.close()
    failed = [r for r in RESULTS if not r["ok"]]
    print(f"\nswarm plan check: {len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed; "
          f"results in {WORK}", flush=True)
    return len(failed)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for p in PROCS:
            p.terminate()
    sys.exit(rc)
