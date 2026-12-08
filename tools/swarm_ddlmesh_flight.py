#!/usr/bin/env python
"""A full three-drone swarm mission over an emulated DDLmesh network.

The radios (as on the team's bench):
  * AIR units: DDLmesh airborne units (model prefix AB, e.g. AB20-2x2-...),
    one per drone, wired to the flight controller's telemetry port. Each
    multicasts its drone's MAVLink to the group 224.0.0.1:1024 from its own
    IP, and passes whatever is unicast to its IP:1024 on to the FC.
  * GROUND unit: a DDLmesh ground station / mobile node, Ethernet to the
    laptop (192.168.1.6 on the bench).
The GCS uses the Swarm window's "DDL radios (multicast or to this PC)" link - no relay
script.

Emulation (no radio hardware here; the figures are assumptions, not
DDLmesh specifications): air unit i is 127.0.0.(12+i) (the bench uses
192.168.1.12, .13 ...), the laptop is 127.0.0.1, the ground node 127.0.0.2.
An air unit cuts its drone's serial stream into datagrams every FLUSH_MS or
MAX_CHUNK bytes, WHEREVER that falls - so MAVLink messages are split over
two datagrams. Each datagram crosses the mesh in MESH_MS +- JITTER_MS (in
order) and is lost with LOSS, both ways. The ground node multicasts a copy
of some air datagrams (an echo) and its own status packets: the GCS must
ignore them.

Three ArduCopter SITL drones, 15 m apart, GPS sea-level heights 5 m apart
(as on the first real flight). A referee link per drone (SITL SERIAL1),
never used by the GCS, records what each drone really does.

  1. Connect: multicast link from the link bar; three drones on ONE link;
     the log says which air unit carries each; the ground node is ignored.
     Check; Apply fail-safe; Write staggered RTL altitudes; Check: ready.
  2. Plan screen: drone 1's survey route by map clicks; Copy route to
     others; Check spacing; Upload all over the mesh; read back = plan.
  3. Arm, Auto: all three fly their missions at once.
  4. RTL ALL: each returns at its own height, lands at its own spot.
  Throughout: no ID CONFLICT, no separation alarm, and every command
  reached ONLY its own drone's air unit.

Writes OUT_DIR (default ./swarm_ddlmesh_flight): results.json, swarm_log.txt,
shots/, flight_logs/ (the GCS's own logs, including the link .tlog).

    QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \\
        python tools/swarm_ddlmesh_flight.py
"""
import heapq
import json
import math
import os
import random
import select
import shutil
import socket
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_ddlmesh_flight"))
shutil.rmtree(WORK, ignore_errors=True)
os.makedirs(WORK)
os.environ["GCS_LOG_DIR"] = os.path.join(WORK, "flight_logs")
os.environ["OUT_DIR"] = os.path.join(WORK, "_plan_check_unused")     # for the helpers' import
sys.path.insert(0, HERE)

import swarm_plan_check as spc                                  # noqa: E402  (shared helpers)
from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

g = spc.g
MAV = mavutil.mavlink
LOC, DRONES = spc.LOC, spc.DRONES
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS)
HOME_AMSL = {1: 520.0, 2: 515.0, 3: 510.0}
pump, wait_for, check, phase, now = spc.pump, spc.wait_for, spc.check, spc.phase, spc.now

GROUP, PORT = "224.0.0.1", 1024
PC_IP, GROUND_IP = "127.0.0.1", "127.0.0.2"
AIR_IP = {s: f"127.0.0.{11 + s}" for s in DRONES}          # 127.0.0.12, .13, .14
FLUSH_MS = float(os.environ.get("FLUSH_MS", "20"))
MAX_CHUNK = int(os.environ.get("MAX_CHUNK", "200"))
MESH_MS = float(os.environ.get("MESH_MS", "25"))
JITTER_MS = float(os.environ.get("JITTER_MS", "15"))
LOSS = float(os.environ.get("LOSS", "0.01"))
ECHO = float(os.environ.get("ECHO", "0.05"))


def start_sitl(i, sid):
    d = os.path.join(WORK, f"sitl{i}")
    os.makedirs(d, exist_ok=True)
    h = spc.HOMES[sid]
    spc.PROCS.append(subprocess.Popen(
        [spc.SITL, "-w", f"-I{i}", "--sysid", str(sid), "--model", "quad",
         "--home", f"{h[0]:.7f},{h[1]:.7f},{HOME_AMSL[sid]},0", "--defaults", spc.PARM,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT))


class DDLMesh(threading.Thread):
    """The emulated DDLmesh network: one AB air unit per drone + the ground node."""
    daemon = True

    def __init__(self):
        super().__init__()
        self.rng = random.Random(8)
        self.units = {}
        for i, s in enumerate(DRONES):
            tcp = socket.create_connection(("127.0.0.1", 5762 + 10 * i), timeout=10)
            tcp.setblocking(False)
            u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            u.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            u.bind((AIR_IP[s], PORT))
            u.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(PC_IP))
            u.setblocking(False)
            self.units[s] = {"tcp": tcp, "udp": u, "buf": bytearray(), "t_buf": 0.0,
                             "parser": MAV.MAVLink(None), "last_due_dn": 0.0, "last_due_up": 0.0}
        self.ground = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ground.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.ground.bind((GROUND_IP, PORT))
        self.ground.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(PC_IP))
        self.heap, self.n = [], 0
        self.lock = threading.Lock()
        self.stats = {s: {"dn_dgrams": 0, "dn_lost": 0, "dn_bytes": 0, "split": 0,
                          "up_dgrams": 0, "up_lost": 0, "up_msgs": 0, "up_for_other": 0,
                          "up_cmds": 0} for s in DRONES}
        self.stats["ground"] = {"echo": 0, "status": 0}
        self.running = True

    def _schedule(self, due, fn):
        with self.lock:
            heapq.heappush(self.heap, (due, self.n, fn))
            self.n += 1

    def _delay(self):
        return max(0.0, self.rng.gauss(MESH_MS, JITTER_MS / 2)) / 1000.0

    def _flush(self, s, now):
        u = self.units[s]
        data = bytes(u["buf"])
        u["buf"].clear()
        if not data:
            return
        st = self.stats[s]
        st["dn_dgrams"] += 1
        st["dn_bytes"] += len(data)
        # Does the datagram end inside a MAVLink message? (a split message)
        p = u["parser"]
        p.parse_buffer(data)
        if len(p.buf) - p.buf_index > 0:                  # part of a message left over
            st["split"] += 1
        if self.rng.random() < LOSS:
            st["dn_lost"] += 1
            return
        due = max(u["last_due_dn"], now + self._delay())
        u["last_due_dn"] = due
        self._schedule(due, lambda: u["udp"].sendto(data, (GROUP, PORT)))
        if self.rng.random() < ECHO:                       # the ground node echoes it
            self.stats["ground"]["echo"] += 1
            self._schedule(due + 0.005, lambda: self.ground.sendto(data, (GROUP, PORT)))

    def _uplink(self, s, data, now):
        u, st = self.units[s], self.stats[s]
        st["up_dgrams"] += 1
        for m in u.setdefault("up_parser", MAV.MAVLink(None)).parse_buffer(data) or []:
            st["up_msgs"] += 1
            tgt = getattr(m, "target_system", 0) or 0
            if tgt and tgt != s:
                st["up_for_other"] += 1
            if m.get_type() == "COMMAND_LONG":
                st["up_cmds"] += 1
        if self.rng.random() < LOSS:
            st["up_lost"] += 1
            return
        due = max(u["last_due_up"], now + self._delay())
        u["last_due_up"] = due

        def give():
            try:
                u["tcp"].sendall(data)
            except OSError:
                pass
        self._schedule(due, give)

    def run(self):
        socks = {}
        for s, u in self.units.items():
            socks[u["tcp"]] = ("fc", s)
            socks[u["udp"]] = ("gcs", s)
        t_status = 0.0
        while self.running:
            now = time.time()
            with self.lock:
                due = [heapq.heappop(self.heap) for _ in range(len(self.heap))
                       if self.heap and self.heap[0][0] <= now]
            for _, _, fn in due:
                try:
                    fn()
                except OSError:
                    pass
            with self.lock:
                wait = min(0.005, max(0.0, self.heap[0][0] - now)) if self.heap else 0.005
            r, _, _ = select.select(list(socks), [], [], wait)
            now = time.time()
            for sock in r:
                kind, s = socks[sock]
                try:
                    if kind == "fc":
                        data = sock.recv(65535)
                        if not data:
                            continue
                        u = self.units[s]
                        if not u["buf"]:
                            u["t_buf"] = now
                        u["buf"].extend(data)
                        while len(u["buf"]) >= MAX_CHUNK:          # cut wherever MAX_CHUNK falls
                            rest = bytes(u["buf"][MAX_CHUNK:])
                            del u["buf"][MAX_CHUNK:]
                            self._flush(s, now)
                            u["buf"].extend(rest)
                            u["t_buf"] = now
                    else:
                        data, _ = sock.recvfrom(65535)
                        self._uplink(s, data, now)
                except (BlockingIOError, ConnectionResetError):
                    pass
            for s, u in self.units.items():
                if u["buf"] and (now - u["t_buf"]) * 1000 >= FLUSH_MS:
                    self._flush(s, now)
            if now - t_status > 1.0:                       # the ground node's own status packet
                t_status = now
                self.stats["ground"]["status"] += 1
                try:
                    self.ground.sendto(b"DDLMESH-GND STATUS rssi=-61 snr=24", (GROUP, PORT))
                except OSError:
                    pass


def main():
    for i, sid in enumerate(DRONES):
        start_sitl(i, sid)
    time.sleep(7)
    ref = {sid: spc.Referee(sid, 5761 + 10 * i) for i, sid in enumerate(DRONES)}
    for r in ref.values():
        r.start()
    mesh = DDLMesh()
    mesh.start()
    app = QApplication(sys.argv)                             # noqa: F841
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

    conflicts_seen = set()

    def watch_conflicts():
        for v in sw.snap["vehicles"]:
            if v.get("conflict"):
                conflicts_seen.add(v["sysid"])

    # 1 -----------------------------------------------------------------
    phase("1. Connect over DDLmesh and get ready")
    sw.link_type.setCurrentIndex(2)
    sw.mc_group.setText(f"{GROUP}:{PORT}")
    sw.mc_iface.setText(PC_IP)
    sw.mc_radios.setText(", ".join(AIR_IP[s] for s in DRONES))
    pump(0.5)
    shot(sw, "link_bar", f"Link bar: DDL radios (multicast or to this PC), group {GROUP}:{PORT}, PC IP, and the three "
         "AB air units' IPs (in the emulation 127.0.0.12-14; on the bench 192.168.1.12, .13 ...).", 1)
    sw.add_link_from_fields()
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 40)
    links = sw.snap["links"]
    check("1. three drones on ONE multicast link", ok and len(links) == 1
          and links[0]["connection"].startswith("mcast:") and all(
              v["link_id"] == links[0]["id"] for v in sw.snap["vehicles"]),
          ([v["sysid"] for v in sw.snap["vehicles"]], [l["connection"] for l in links]))
    ok = wait_for(lambda: all(V(s).get("ekf_ok") and (V(s).get("gps_fix") or 0) >= 3 and V(s).get("home")
                              for s in DRONES), 120)
    check("1. GPS, EKF and home on all three", ok,
          {s: {k: V(s).get(k) for k in ("ekf_ok", "gps_fix", "sats", "home")} for s in DRONES})
    log = sw.log.toPlainText()
    which = {s: f"system ID {s} comes from radio {AIR_IP[s]}" in log for s in DRONES}
    check("1. the log names each drone's air unit", all(which.values()), which)
    check("1. the ground node's echo and status packets are ignored (noted once)",
          f"ignoring data from {GROUND_IP}" in log and log.count(f"ignoring data from {GROUND_IP}") == 1,
          [l for l in log.splitlines() if "ignoring" in l][:2])
    pump(3)
    sw.check_readiness()
    wait_for(lambda: len(sw.readiness) == 3, 60)
    pump(1)
    shot(sw, "readiness_before", "Check on fresh drones: GCS ID, fail-safes and return heights not set yet.", 1)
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
    check("1. Check after the fixes: every drone OK", after == ["OK"] * 3
          and "All drones ready" in sw.ready_note.text(), (after, sw.ready_note.text()))
    shot(sw, "readiness_ok", "All three drones ready (return heights 30 / 35 / 40 m), over DDLmesh.", 1)
    watch_conflicts()

    # 2 -----------------------------------------------------------------
    phase("2. Plan the missions and upload over the mesh")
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
    route = [(-15, 30), (-15, 90), (-30, 90), (-30, 30), (-45, 30), (-45, 90)]
    ok = all(click(e, n) for e, n in route)
    check("2. drone 1: six map clicks became six waypoints at 20 m",
          ok and len(plan.waypoints) == 6 and all(w["alt"] == 20 for w in plan.waypoints))
    bar.copy_to_others()
    pump(1.5)
    hts = {s: spc.cruise_alt(bar.mission(s)) for s in DRONES}
    check("2. Copy route to others: 20 / 25 / 30 m", hts == {1: 20, 2: 25, 3: 30}, hts)
    conflicts = bar.show_check()
    check("2. Check spacing: no conflict", conflicts == [], conflicts)
    pump(1)
    shot(plan, "plan_all", "The survey route for all three drones, on 20 / 25 / 30 m.", 2)
    t_up = time.time()
    bar.upload_all()
    started = wait_for(lambda: bar._job is not None, 5)
    done = wait_for(lambda: bar._job is None and started, 180, 0.5)
    up_s = round(time.time() - t_up, 1)
    marks = {s: bar._mark(s, bar.vehicles()) for s in DRONES}
    check("2. Upload all over DDLmesh: every chip marked written", done and all(m == "✓" for m in marks.values()),
          (marks, f"{up_s} s"))
    same = {}
    for s in DRONES:
        on = ref[s].read_mission()
        planned = bar.mission(s)
        same[s] = (len(on) == len(planned) and all(
            a["command"] == b["command"] and abs(a["alt"] - b["alt"]) < 0.01
            and (b["command"] == 22 or (abs(a["lat"] - b["lat"]) < 1e-6 and abs(a["lon"] - b["lon"]) < 1e-6))
            for a, b in zip(on, planned)))
    check("2. read back from each drone: identical to the plan", all(same.values()), same)
    bar.select(None)
    pump(1.5)
    shot(plan, "plan_uploaded", "All three missions written over DDLmesh: every chip shows ✓.", 2)
    watch_conflicts()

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
    check("3. Auto: each drone starts its own mission", ok, {s: ref[s].s["mode"] for s in DRONES})
    wait_for(lambda: all((ref[s].s["alt"] or 0) > 10 for s in DRONES), 40)
    pump(8)
    sw.map_view.page().runJavaScript("window.swarm && swarm.fit();")
    pump(2)
    shot(sw, "flying_swarm", "In flight over DDLmesh: three drones, each on its own height.", 3)
    win._switch_tab(1)
    pump(3)
    shot(plan, "flying_plan", "Plan screen during the flight: the live drones over their routes.", 3)
    win._switch_tab(4)
    last = {s: len(bar.mission(s)) for s in DRONES}

    def all_reached():
        watch_conflicts()
        return all(any(q >= last[s] for _, q in ref[s].reached) for s in DRONES)
    ok = wait_for(all_reached, 300, 1)
    t_done = now()
    check("3. every drone reached its last waypoint", ok,
          {s: sorted({q for _, q in ref[s].reached}) for s in DRONES})
    pump(2)
    shot(sw, "mission_done", "All three missions complete.", 3)

    # 4 -----------------------------------------------------------------
    phase("4. RTL ALL")
    t_rtl = now()
    sw.group("rtl", everyone=True)
    wait_for(lambda: all((ref[s].s["alt"] or 0) > 28 + 5 * (s - 1) for s in DRONES), 40)
    pump(2)
    shot(sw, "rtl", "RTL ALL: each drone climbs to its own return height (30 / 35 / 40 m) and flies home.", 4)

    def all_down():
        watch_conflicts()
        return all(ref[s].s["armed"] is False for s in DRONES)
    down = wait_for(all_down, 240, 1)
    t_down = now()
    dist = {}
    for s in DRONES:
        e, n = LOC.en(ref[s].s["lat"], ref[s].s["lon"])
        he, hn = LOC.en(*spc.HOMES[s])
        dist[s] = round(math.hypot(e - he, n - hn), 1)
    check("4. all landed and disarmed at their own take-off spots", down and all(d < 3 for d in dist.values()), dist)
    pump(3)
    shot(sw, "landed", "Landed and disarmed, each on its own take-off spot.", 4)

    # whole flight -------------------------------------------------------
    log = sw.log.toPlainText()
    check("no ID CONFLICT at any time", not conflicts_seen and "TWO flight controllers" not in log,
          sorted(conflicts_seen))
    seps = [l for l in log.splitlines() if "too close" in l]
    check("no separation alarm during the whole flight", not seps, seps[:3])
    lost = [l for l in log.splitlines() if "LINK LOST" in l]
    check("no LINK LOST during the whole flight", not lost, lost[:3])
    st = mesh.stats
    other = {s: st[s]["up_for_other"] for s in DRONES}
    cmds = {s: st[s]["up_cmds"] for s in DRONES}
    check("every addressed message reached ONLY its own drone's air unit", all(v == 0 for v in other.values())
          and all(cmds[s] > 0 for s in DRONES), {"for another drone": other, "commands": cmds})
    split = {s: st[s]["split"] for s in DRONES}
    check("the air units split messages over datagrams, and the GCS put them back together",
          all(v > 50 for v in split.values()), split)
    swarm_window_mod = sys.modules[type(sw).__module__]
    swarm_window_mod.FLIGHT_LOG_IDLE_S = 3.0
    wait_for(lambda: "Flight log saved" in sw.log.toPlainText(), 20)
    logs = sorted(os.listdir(os.path.join(WORK, "flight_logs")))
    check("the GCS saved its flight log and the link recording (.tlog)",
          any(f.endswith("_events.log") for f in logs) and any(f.endswith(".tlog") for f in logs), logs)
    phase("end")

    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(sw.log.toPlainText())
    out = {"radio": {"group": f"{GROUP}:{PORT}", "pc_ip": PC_IP, "ground_ip": GROUND_IP, "air_ip": AIR_IP,
                     "flush_ms": FLUSH_MS, "max_chunk": MAX_CHUNK, "mesh_ms": MESH_MS,
                     "jitter_ms": JITTER_MS, "loss": LOSS, "echo": ECHO},
           "mesh_stats": st, "results": spc.RESULTS, "timeline": spc.TIMELINE, "shots": shots,
           "upload_s": up_s, "times": {"auto": t_auto, "missions_done": t_done, "rtl": t_rtl, "landed": t_down},
           "missions": {s: bar.mission(s) for s in DRONES}, "homes": {s: spc.HOMES[s] for s in DRONES},
           "home_amsl": HOME_AMSL, "colors": {s: sw.colors.get(s) for s in DRONES},
           "tracks": {s: ref[s].track for s in DRONES}, "reached": {s: ref[s].reached for s in DRONES},
           "home_error_m": dist, "flight_logs": logs}
    with open(os.path.join(WORK, "results.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    mesh.running = False
    sw._force_close = True
    win.close()
    failed = [r for r in spc.RESULTS if not r["ok"]]
    print(f"\nDDLmesh swarm flight: {len(spc.RESULTS) - len(failed)}/{len(spc.RESULTS)} checks passed; "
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
