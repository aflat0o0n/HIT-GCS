#!/usr/bin/env python
"""Two-drone mission flight through the Swarm window, over an emulated
ESP-NOW link (one ground ESP32 on USB, one air ESP32 per drone).

    drone 1 FC --UART-- air ESP 1 --+
                                    +-- ESP-NOW --> ground ESP --USB serial--> HIT GCS Swarm
    drone 2 FC --UART-- air ESP 2 --+

The ESP-NOW part is emulated in this script (class EspNowLink):
  * the GCS sees ONE serial port (a pseudo-terminal) carrying both drones;
  * every ESP-NOW packet carries at most 250 bytes. The air and ground
    "firmware" pack whole MAVLink messages into packets and split a message
    longer than that into fragments, which are re-joined on the far side
    (a lost fragment loses that one message);
  * LOSS of the packets are dropped at random, in both directions. Drone to
    ground is unicast, ground to drones is broadcast (each drone gets its
    own independent loss);
  * `out_of_range` drops everything to and from one drone: flying out of
    ESP-NOW range.

ArduCopter SITL drones (system IDs 1 and 2), homes about 20 m apart. Each
drone also has an observer link (SITL SERIAL1) that the GCS never uses: it
records the flight track and is the referee for every check. The Swarm
window cannot upload missions yet, so each drone's mission is loaded over
its observer link before the flight (as the Plan screen would do).

Flight, all from the Swarm window:
  1. Connect: one Serial link (the ground ESP); both drones LIVE.
  2. Readiness: Apply fail-safe, Write staggered RTL altitudes (30 / 35 m).
  3. Guided, Arm, Takeoff (20 / 25 m).
  4. Auto: each drone flies its own box mission at once.
  5. Hold drone 2 only mid-mission, then Auto again: it resumes.
  6. Both missions complete; separation kept all flight.
  7. Drone 2 out of ESP range: LOST in the GCS, its own fail-safe flies
     it home; drone 1 unaffected. Link restored.
  8. RTL ALL: both land at their own homes and disarm.

    QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \\
        python tools/swarm_mission_flight.py

Writes OUT_DIR (default ./swarm_flight): results.json (checks, tracks,
link statistics, timeline), swarm_log.txt and shots/*.png.
Exit status is the number of failed checks.
"""
import json
import math
import os
import pty
import random
import select
import socket
import subprocess
import sys
import threading
import time
import tty

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
SITL = os.environ.get("SITL", "/tmp/claude-0/sitl/arducopter")
PARM = os.environ.get("PARM", "/tmp/claude-0/sitl/copter.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_flight"))
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS, exist_ok=True)
LOSS = float(os.environ.get("LOSS", "0.02"))
ESPNOW_MAX = 250
SEED = int(os.environ.get("SEED", "7"))
DRONES = (1, 2)
HOMES = {1: (33.675, 72.95), 2: (33.675, 72.95022)}
ALTS = {1: 20.0, 2: 25.0}
RTL_ALTS = {1: 30.0, 2: 35.0}

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

RESULTS, PROCS, TIMELINE = [], [], []
T0 = time.time()


def now():
    return round(time.time() - T0, 1)


def note(m):
    print(f"[{now():6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append({"name": name, "ok": bool(ok), "detail": str(detail)[:300], "t": now()})
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


def phase(name):
    TIMELINE.append({"t": now(), "phase": name})
    note(f"=== {name}")


def metres(lat, lon, ref=HOMES[1]):
    """Local east/north metres from drone 1's home."""
    n = (lat - ref[0]) * 111320.0
    e = (lon - ref[1]) * 111320.0 * math.cos(math.radians(ref[0]))
    return e, n


def offset(home, east, north):
    lat = home[0] + north / 111320.0
    lon = home[1] + east / (111320.0 * math.cos(math.radians(home[0])))
    return lat, lon


# Each drone flies a 50 m box on its own side, at its own height.
def mission_for(sid):
    h, alt = HOMES[sid], ALTS[sid]
    sign = -1 if sid == 1 else 1
    corners = [(sign * 15, 15), (sign * 65, 15), (sign * 65, 65), (sign * 15, 65), (sign * 15, 15)]
    pts = [offset(h, e, n) for e, n in corners]
    return alt, pts


def start_sitl(inst, sysid, home):
    d = os.path.join(WORK, f"sitl{inst}")
    os.makedirs(d, exist_ok=True)
    p = subprocess.Popen(
        [SITL, "-w", f"-I{inst}", "--sysid", str(sysid), "--model", "quad",
         "--home", f"{home[0]},{home[1]},520,0", "--defaults", PARM,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT)
    PROCS.append(p)
    return p


# --------------------------------------------------------------- observers
class Observer(threading.Thread):
    """Referee link per drone (SITL SERIAL1). Uploads the mission first."""
    daemon = True

    def __init__(self, sid, port, mission):
        super().__init__()
        self.sid, self.port, self.mission = sid, port, mission
        self.s = {"mode": None, "armed": None, "alt": None, "lat": None, "lon": None,
                  "gs": None, "wp_current": None}
        self.reached = []
        self.track = []
        self.modes = []
        self.uploaded = threading.Event()
        self.upload_ok = False
        self.texts = []

    def _upload(self, m):
        alt, pts = self.mission
        F = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        C = mavutil.mavlink
        items = [(C.MAV_CMD_NAV_WAYPOINT, 0, 0, 0)]                     # 0: home placeholder
        items.append((C.MAV_CMD_NAV_TAKEOFF, HOMES[self.sid][0], HOMES[self.sid][1], alt))
        for la, lo in pts:
            items.append((C.MAV_CMD_NAV_WAYPOINT, la, lo, alt))
        m.mav.mission_count_send(m.target_system, m.target_component, len(items), 0)
        end = time.time() + 20
        while time.time() < end:
            x = m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                             blocking=True, timeout=2)
            if x is None:
                continue
            if x.get_type() == "MISSION_ACK":
                return x.type == 0, len(items)
            cmd, la, lo, al = items[x.seq]
            m.mav.mission_item_int_send(m.target_system, m.target_component, x.seq, F, cmd,
                                        0, 1, 0, 0, 0, 0, int(la * 1e7), int(lo * 1e7), al, 0)
        return False, len(items)

    def run(self):
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=200)
        m.wait_heartbeat(timeout=60)
        for _ in range(3):
            ok, n = self._upload(m)
            if ok:
                break
        self.upload_ok, self.n_items = ok, n
        self.uploaded.set()
        m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 5, 1)
        last_t = 0
        while True:
            x = m.recv_match(blocking=True, timeout=1)
            if x is None:
                continue
            t = x.get_type()
            if t == "HEARTBEAT" and x.get_srcComponent() == 1 and x.type != 6:
                mode, armed = m.flightmode, bool(x.base_mode & 128)
                if mode != self.s["mode"]:
                    self.modes.append((now(), mode))
                self.s["mode"], self.s["armed"] = mode, armed
            elif t == "GLOBAL_POSITION_INT":
                self.s.update(alt=x.relative_alt / 1000.0, lat=x.lat / 1e7, lon=x.lon / 1e7,
                              gs=math.hypot(x.vx, x.vy) / 100.0)
                tt = time.time()
                if tt - last_t >= 0.5:
                    last_t = tt
                    e, n = metres(self.s["lat"], self.s["lon"])
                    self.track.append([now(), round(e, 2), round(n, 2),
                                       round(self.s["alt"], 2), round(self.s["gs"], 2),
                                       self.s["mode"], self.s["armed"]])
            elif t == "MISSION_ITEM_REACHED":
                if not self.reached or self.reached[-1][1] != x.seq:
                    self.reached.append((now(), x.seq))
            elif t == "MISSION_CURRENT":
                self.s["wp_current"] = x.seq
            elif t == "STATUSTEXT":
                self.texts.append((now(), x.text))


# ---------------------------------------------------------- ESP-NOW model
class Framer:
    """Cuts a byte stream into whole MAVLink frames (v1 and v2)."""

    def __init__(self):
        self.buf = bytearray()
        self.junk = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = 0
            while i < len(self.buf) and self.buf[i] not in (0xFD, 0xFE):
                i += 1
            if i:
                self.junk += i
                del self.buf[:i]
            if len(self.buf) < 3:
                return out
            if self.buf[0] == 0xFE:
                total = self.buf[1] + 8
            else:
                total = self.buf[1] + 12 + (13 if self.buf[2] & 1 else 0)
            if len(self.buf) < total:
                return out
            out.append(bytes(self.buf[:total]))
            del self.buf[:total]


class Dir:
    """Statistics for one direction of one air ESP."""

    def __init__(self):
        self.packets = self.dropped = self.bytes = self.frames = 0
        self.frags = self.frames_lost = self.max_frame = self.max_packet = 0
        self.frames_over_250 = 0

    def as_dict(self):
        return dict(self.__dict__)


class EspNowLink(threading.Thread):
    """Air ESPs on the drones' SITL SERIAL2, ground ESP on a pseudo-terminal."""
    daemon = True
    FRAG_HDR = 4                          # fragment id, index, count, flags

    def __init__(self, ports):
        super().__init__()
        self.rng = random.Random(SEED)
        self.master_fd, slave_fd = pty.openpty()
        tty.setraw(slave_fd)
        self._slave_fd = slave_fd           # kept open so the master never sees EIO
        self.serial_path = os.ttyname(slave_fd)
        self.air = {}
        for sid, port in ports.items():
            s = socket.create_connection(("127.0.0.1", port), timeout=10)
            s.setblocking(False)
            self.air[sid] = s
        self.up = {sid: Dir() for sid in ports}          # drone -> ground
        self.down = {sid: Dir() for sid in ports}        # ground -> drone
        self.framers = {sid: Framer() for sid in ports}
        self.gframer = Framer()
        self.out_of_range = set()
        self._fid = 0

    def _packets(self, frames, st):
        """Pack whole frames into <=250-byte packets; split longer frames."""
        pkts, cur, size = [], [], 0
        for f in frames:
            st.frames += 1
            st.max_frame = max(st.max_frame, len(f))
            if len(f) > ESPNOW_MAX:
                st.frames_over_250 += 1
                if cur:
                    pkts.append(cur)
                    cur, size = [], 0
                self._fid = (self._fid + 1) % 256
                step = ESPNOW_MAX - self.FRAG_HDR
                parts = [f[i:i + step] for i in range(0, len(f), step)]
                for k, p in enumerate(parts):
                    pkts.append([("frag", self._fid, k, len(parts), p)])
                    st.frags += 1
                continue
            if size + len(f) > ESPNOW_MAX:
                pkts.append(cur)
                cur, size = [], 0
            cur.append(("whole", f))
            size += len(f)
        if cur:
            pkts.append(cur)
        return pkts

    @staticmethod
    def _psize(p):
        return sum(len(it[-1]) + (EspNowLink.FRAG_HDR if it[0] == "frag" else 0) for it in p)

    def _deliver(self, pkts, st, lost_all, reasm):
        """Send packets over the air; returns the frames that arrive whole."""
        out = []
        for p in pkts:
            st.packets += 1
            sz = self._psize(p)
            st.bytes += sz
            st.max_packet = max(st.max_packet, sz)
            if lost_all or self.rng.random() < LOSS:
                st.dropped += 1
                st.frames_lost += sum(1 for it in p if it[0] == "whole")
                if p[0][0] == "frag":
                    reasm.pop(p[0][1], None)
                    reasm[("dead", p[0][1])] = True
                continue
            for it in p:
                if it[0] == "whole":
                    out.append(it[1])
                else:
                    _, fid, k, n, part = it
                    if reasm.get(("dead", fid)):
                        if k == n - 1:
                            reasm.pop(("dead", fid), None)
                            st.frames_lost += 1
                        continue
                    lst = reasm.setdefault(fid, [])
                    if len(lst) != k:
                        reasm.pop(fid, None)
                        st.frames_lost += 1
                        continue
                    lst.append(part)
                    if k == n - 1:
                        out.append(b"".join(reasm.pop(fid)))
        return out

    def run(self):
        reasm_up = {sid: {} for sid in self.air}
        reasm_down = {sid: {} for sid in self.air}
        by_sock = {s: sid for sid, s in self.air.items()}
        while True:
            r, _, _ = select.select(list(self.air.values()) + [self.master_fd], [], [], 0.5)
            for s in r:
                if s == self.master_fd:
                    try:
                        data = os.read(self.master_fd, 65535)
                    except OSError:
                        continue
                    frames = self.gframer.feed(data)
                    if not frames:
                        continue
                    # Ground ESP broadcasts: every drone hears it, each with
                    # its own loss. MAVLink target_system picks the drone.
                    for sid, sock in self.air.items():
                        pkts = self._packets(frames, self.down[sid])
                        got = self._deliver(pkts, self.down[sid], sid in self.out_of_range,
                                            reasm_down[sid])
                        if got:
                            try:
                                sock.sendall(b"".join(got))
                            except (BlockingIOError, OSError):
                                pass
                else:
                    sid = by_sock[s]
                    try:
                        data = s.recv(65535)
                    except (BlockingIOError, ConnectionRefusedError):
                        continue
                    if not data:
                        continue
                    frames = self.framers[sid].feed(data)
                    pkts = self._packets(frames, self.up[sid])
                    got = self._deliver(pkts, self.up[sid], sid in self.out_of_range,
                                        reasm_up[sid])
                    if got:
                        blob = b"".join(got)
                        while blob:
                            try:
                                n = os.write(self.master_fd, blob)
                                blob = blob[n:]
                            except BlockingIOError:
                                time.sleep(0.001)

    def stats(self):
        return {"up": {s: d.as_dict() for s, d in self.up.items()},
                "down": {s: d.as_dict() for s, d in self.down.items()}}


# ---------------------------------------------------------------- helpers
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
    random.seed(SEED)
    for i, sid in enumerate(DRONES):
        start_sitl(i, sid, HOMES[sid])
    time.sleep(7)
    obs = {sid: Observer(sid, 5761 + 10 * i, mission_for(sid)) for i, sid in enumerate(DRONES)}
    for o in obs.values():
        o.start()

    app = QApplication(sys.argv)
    DIALOGS = []

    def yes(*a, **k):
        DIALOGS.append(a[2] if len(a) > 2 else "")
        return QMessageBox.StandardButton.Yes
    QMessageBox.question = staticmethod(yes)
    QMessageBox.warning = staticmethod(yes)

    def fake_exec(box):                 # the Swarm Arm chooser
        DIALOGS.append(box.text())
        for b in box.buttons():
            if b.text().startswith("Arm all"):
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
    sw.resize(1600, 980)
    pump(3)
    shots = []

    def shot(name, caption):
        p = os.path.join(SHOTS, f"{len(shots) + 1:02d}_{name}.png")
        sw.grab().save(p)
        shots.append({"file": os.path.basename(p), "caption": caption, "t": now()})

    def V(sid):
        return sw._vehicle(sid) or {}

    hb_samples = {sid: [] for sid in DRONES}
    sep = {"min_3d": None, "min_h": None, "at": None, "alarms": set()}

    def sample():
        for sid in DRONES:
            v = V(sid)
            if v.get("hb_age") is not None and v.get("link_state") != "lost":
                hb_samples[sid].append(v["hb_age"])
        a, b = obs[1].s, obs[2].s
        if a["lat"] and b["lat"] and (a["alt"] or 0) > 2 and (b["alt"] or 0) > 2:
            e1, n1 = metres(a["lat"], a["lon"])
            e2, n2 = metres(b["lat"], b["lon"])
            h = math.hypot(e1 - e2, n1 - n2)
            d = math.hypot(h, a["alt"] - b["alt"])
            if sep["min_3d"] is None or d < sep["min_3d"]:
                sep.update(min_3d=round(d, 1), min_h=round(h, 1), at=now())
        for k in sw._alarm_keys:
            if k[0] == "separation":
                sep["alarms"].add(str(k))
    sampler = QTimer()
    sampler.timeout.connect(sample)
    sampler.start(500)

    def retry(kind, sids, cond, tries=4, wait=6, everyone=False):
        """Click a group button; re-click for drones not yet there, as an
        operator would after a lost packet. Returns the number of clicks."""
        for n in range(1, tries + 1):
            for s, c in sw.cards.items():
                c.check.setChecked(s in sids)
            sw.group(kind, everyone=everyone)
            if wait_for(lambda: all(cond(s) for s in sids), wait):
                return n
            sids = [s for s in sids if not cond(s)]
            note(f"re-click {kind} for {sids}")
        return None

    for o in obs.values():
        o.uploaded.wait(60)
    check("0. missions loaded on both drones (observer link)",
          all(o.upload_ok for o in obs.values()), {s: o.n_items for s, o in obs.items()})

    # ---------------------------------------------------------- 1. connect
    phase("1. Connect the ground ESP")
    esp = EspNowLink({1: 5762, 2: 5772})
    esp.start()
    note(f"ground ESP serial port: {esp.serial_path}")
    sw.add_link(esp.serial_path, 115200)
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2], 40)
    check("1. both drones join on the one ESP serial link", ok,
          [v["sysid"] for v in sw.snap["vehicles"]])
    wait_for(lambda: all(V(s).get("lat") and V(s).get("sats") for s in DRONES), 40)
    pump(3)
    links = {l["connection"]: l["vehicles"] for l in sw.snap["links"]}
    check("1. one link, two drones on it", links.get(esp.serial_path) == 2, links)
    check("1. both Copter and LIVE",
          all(V(s).get("interface") == "copter" and V(s).get("link_state") == "ok" for s in DRONES),
          {s: (V(s).get("interface"), V(s).get("link_state")) for s in DRONES})
    shot("connected", "Both drones on one ESP-NOW serial link (ground ESP), LIVE heartbeats.")

    # -------------------------------------------------------- 2. readiness
    phase("2. Readiness")
    sw.check_readiness()
    wait_for(lambda: len(sw.readiness) == 2, 40)
    pump(1)
    before = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
    note(f"readiness before: {before}")
    sw.apply_failsafe()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines()
                         if "Fail-safe accepted" in l) >= 2, 45)
    sw.rtl_base.setValue(RTL_ALTS[1])
    sw.rtl_step.setValue(RTL_ALTS[2] - RTL_ALTS[1])
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines()
                         if "RTL altitude" in l and "accepted" in l) >= 2, 40)
    pump(2)
    after = None
    for attempt in range(3):              # a lost PARAM_VALUE reads as "not read"
        sw.readiness = {}
        sw.check_readiness()
        wait_for(lambda: len(sw.readiness) == 2, 40)
        pump(1)
        after = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
        if after == ["OK", "OK"]:
            break
    check("2. readiness all OK after Apply fail-safe + RTL altitudes",
          after == ["OK", "OK"], f"before {before}; after {after} (check {attempt + 1})")
    alts = {s: round(sw.readiness[s]["rtl_alt"][1]) for s in DRONES if sw.readiness.get(s)}
    check("2. RTL altitudes 30 / 35 m on the drones", alts == {1: 30, 2: 35}, alts)
    shot("readiness", "Readiness after Apply fail-safe and staggered RTL altitudes.")

    # ---------------------------------------------------- 3. arm + takeoff
    phase("3. Guided, Arm, Takeoff")
    n_g = retry("guided", list(DRONES), lambda s: obs[s].s["mode"] == "GUIDED")
    n_a = None
    for attempt in range(10):
        sw._select_all(True)
        sw.group("arm")
        if wait_for(lambda: all(obs[s].s["armed"] for s in DRONES), 6):
            n_a = attempt + 1
            break
        pump(2)
    check("3. Guided + Arm: both armed", n_a is not None, f"guided clicks {n_g}, arm clicks {n_a}")
    wait_for(lambda: all(V(s).get("armed") for s in DRONES), 6)
    sw.takeoff_alt.setValue(ALTS[1])
    sw.takeoff_step.setValue(ALTS[2] - ALTS[1])
    n_t = retry("takeoff", list(DRONES), lambda s: (obs[s].s["alt"] or 0) > 2, wait=8)
    ok = wait_for(lambda: all((obs[s].s["alt"] or 0) >= ALTS[s] - 1 for s in DRONES), 60)
    pump(3)
    got = {s: round(obs[s].s["alt"] or 0, 1) for s in DRONES}
    check("3. Takeoff: each drone to its own height (20 / 25 m)",
          ok and all(abs(got[s] - ALTS[s]) < 1.5 for s in DRONES), f"{got}, clicks {n_t}")
    shot("airborne", "Both airborne at 20 m and 25 m.")

    # ---------------------------------------------------------- 4. AUTO
    phase("4. Auto: both missions")
    n_auto = retry("auto", list(DRONES), lambda s: obs[s].s["mode"] == "AUTO")
    check("4. Auto: both drones flying their missions", n_auto is not None,
          f"{ {s: obs[s].s['mode'] for s in DRONES} }, clicks {n_auto}")
    wait_for(lambda: all((obs[s].s["wp_current"] or 0) >= 3 for s in DRONES), 60)
    pump(2)
    shot("auto", "Both drones in AUTO, each flying its own box.")

    # --------------------------------------------- 5. hold drone 2 only
    phase("5. Hold drone 2, then resume")
    wait_for(lambda: (obs[2].s["wp_current"] or 0) >= 4, 60)
    n_h = retry("hold", [2], lambda s: obs[s].s["mode"] == "BRAKE")
    pump(1)
    held_at = obs[2].s["wp_current"]
    check("5. Hold drone 2 only: 2 in BRAKE, drone 1 still AUTO",
          n_h is not None and obs[1].s["mode"] == "AUTO",
          {s: obs[s].s["mode"] for s in DRONES})
    pump(5)
    gs_held = obs[2].s["gs"]
    check("5. drone 2 stopped while held", (gs_held or 9) < 0.6, f"ground speed {gs_held}")
    shot("hold", "Drone 2 held (BRAKE) mid-mission; drone 1 carries on in AUTO.")
    n_r = retry("auto", [2], lambda s: obs[s].s["mode"] == "AUTO")
    ok = wait_for(lambda: (obs[2].s["gs"] or 0) > 2, 15)
    check("5. Auto again: drone 2 resumes its mission where it stopped",
          n_r is not None and ok and obs[2].s["wp_current"] == held_at,
          f"waypoint {held_at} -> {obs[2].s['wp_current']}, gs {obs[2].s['gs']}")
    sw._select_all(True)

    # ------------------------------------------------ 6. missions done
    phase("6. Missions complete")
    last = {s: obs[s].n_items - 1 for s in DRONES}
    ok = wait_for(lambda: all(any(seq == last[s] for _, seq in obs[s].reached) for s in DRONES),
                  180, 1)
    reached = {s: [seq for _, seq in obs[s].reached] for s in DRONES}
    check("6. every waypoint reached by both drones",
          ok and all(set(range(2, last[s] + 1)) <= set(reached[s]) for s in DRONES), reached)
    check("6. no separation alarm during the missions", not sep["alarms"], sorted(sep["alarms"]))
    check("6. closest approach in the air over 10 m",
          (sep["min_3d"] or 0) > 10, f"{sep['min_3d']} m (horizontal {sep['min_h']} m) at {sep['at']} s")
    pump(2)
    shot("missions_done", "Both missions complete; drones hold at their last waypoint.")

    # ------------------------------------------ 7. drone 2 out of range
    phase("7. Drone 2 out of ESP-NOW range")
    esp.out_of_range.add(2)
    lost = wait_for(lambda: V(2).get("link_state") == "lost", 15)
    check("7. GCS shows drone 2 LOST, drone 1 LIVE",
          lost and V(1).get("link_state") == "ok", {s: V(s).get("link_state") for s in DRONES})
    check("7. link-loss alarm for drone 2 only",
          {k[1] for k in sw._alarm_keys if k[0] == "link"} == {(2,)}, sorted(map(str, sw._alarm_keys)))
    shot("drone2_lost", "Drone 2 out of ESP-NOW range: LOST in the GCS, alarm raised.")
    ok = wait_for(lambda: obs[2].s["mode"] == "RTL", 20)
    check("7. drone 2's own GCS fail-safe flies it home (RTL); drone 1 still AUTO",
          ok and obs[1].s["mode"] == "AUTO", {s: obs[s].s["mode"] for s in DRONES})
    pump(6)
    esp.out_of_range.discard(2)
    check("7. back in range: drone 2 LIVE again",
          wait_for(lambda: V(2).get("link_state") == "ok", 15))

    # ------------------------------------------------------- 8. RTL ALL
    phase("8. RTL ALL and land")
    n_rtl = retry("rtl", list(DRONES), lambda s: obs[s].s["mode"] in ("RTL", "LAND"), everyone=True)
    check("8. RTL ALL reaches both drones", n_rtl is not None, f"clicks {n_rtl}")
    pump(8)
    shot("rtl", "RTL ALL: both drones returning at their own RTL heights.")
    down = wait_for(lambda: all(obs[s].s["armed"] is False for s in DRONES), 200, 1)
    from swarm_engine import haversine_m
    dists = {s: round(haversine_m(obs[s].s["lat"], obs[s].s["lon"], *HOMES[s]), 1) for s in DRONES}
    check("8. both landed and disarmed, each at its own home", down and all(d < 3 for d in dists.values()),
          f"distance from home {dists} m")
    pump(3)
    shot("landed", "Both landed and disarmed at their own homes.")
    phase("end")
    sampler.stop()

    log = sw.log.toPlainText()
    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(log)

    def pct(xs, q):
        xs = sorted(xs)
        return round(xs[min(len(xs) - 1, int(q * len(xs)))], 2) if xs else None
    out = {
        "loss": LOSS, "espnow_max": ESPNOW_MAX, "seed": SEED,
        "homes": HOMES, "alts": ALTS, "rtl_alts": RTL_ALTS,
        "missions": {s: [list(metres(*p)) for p in mission_for(s)[1]] for s in DRONES},
        "results": RESULTS, "timeline": TIMELINE, "shots": shots,
        "tracks": {s: obs[s].track for s in DRONES},
        "modes": {s: obs[s].modes for s in DRONES},
        "reached": {s: obs[s].reached for s in DRONES},
        "vehicle_text": {s: obs[s].texts for s in DRONES},
        "link": esp.stats(),
        "hb_age": {s: {"median": pct(hb_samples[s], 0.5), "p95": pct(hb_samples[s], 0.95),
                       "max": pct(hb_samples[s], 1.0), "n": len(hb_samples[s])} for s in DRONES},
        "separation": {k: (sorted(v) if isinstance(v, set) else v) for k, v in sep.items()},
        "home_error_m": dists,
        "gcs_log_counts": {
            "accepted": log.count("accepted"),
            "failed": sum(1 for l in log.splitlines() if "fail" in l.lower() and "fail-safe" not in l.lower()),
        },
        "duration_s": now(),
    }
    with open(os.path.join(WORK, "results.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    main_win.close()
    failed = [r for r in RESULTS if not r["ok"]]
    print(f"\nswarm mission flight: {len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed; "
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
