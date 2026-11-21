#!/usr/bin/env python
"""Three-drone swarm over ESP-NOW, simulated end to end, flown from the
Swarm window.

The hardware being simulated is the demo kit:

    ground station : ESP32-S3 on the GCS laptop's USB port (one serial port),
                     PCB antenna on a 2 m pole
    each drone     : ESP32 DevKit (WROOM-32, PCB antenna) on TELEM2

    drone 1 FC --UART-- ESP32 --+
    drone 2 FC --UART-- ESP32 --+-- ESP-NOW --> ESP32-S3 --USB--> HIT GCS Swarm window
    drone 3 FC --UART-- ESP32 --+

The flight controllers are ArduCopter SITL (system IDs 1-3). The four ESP32
boards are a model (class EspLink):
  * ESP-NOW packets of at most 250 bytes. The "firmware" packs whole MAVLink
    messages into packets and splits longer ones (a lost fragment loses the
    message);
  * packet loss rises with each drone's slant distance from the ground ESP,
    calibrated to typical PCB-antenna figures (see loss_at()): about 1 % up
    close, 5 % at 100 m, 50 % at 150 m, nearly all by 200 m. Loss is the
    same both ways, after ESP-NOW's own retries;
  * drone to ground is unicast, ground to drones is broadcast (each drone
    hears the ground on its own, with its own loss).

A referee link per drone (SITL SERIAL1), never used by the GCS, uploads the
missions, sets the geofence and the parameters a test harness needs, records
the track and judges every check. The Swarm window cannot upload missions or
set the fence yet; on real drones you would do those from the Plan and
Parameter screens.

Flight, all commands from the Swarm window:
  1. Connect: one Serial link (the ESP32-S3); three drones LIVE.
  2. Readiness: Apply fail-safe, staggered RTL altitudes 30 / 35 / 40 m.
  3. Guided, Arm, Takeoff 20 / 25 / 30 m.
  4. Auto: drones 1 and 2 fly their boxes. Drone 3 flies its box, then its
     mission heads out of range; its 60 m geofence turns it back (RTL)
     while the link is still good, and it lands at home.
  5. Range probe: drone 3's fence off, take off again, Auto to the far
     waypoint. The GCS shows it STALE, then LOST; drone 3's own GCS
     fail-safe flies it home; the link comes back as it returns. Drones 1
     and 2 keep hovering, unaffected.
  6. RTL ALL: everyone lands at home and disarms.

    QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \\
        python tools/swarm_esp32_sim.py

Writes OUT_DIR (default ./swarm_esp32): results.json, swarm_log.txt, shots/.
Exit status is the number of failed checks.
"""
import json
import math
import os
import pty
import queue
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
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_esp32"))
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS, exist_ok=True)
SEED = int(os.environ.get("SEED", "11"))
ESPNOW_MAX = 250

# Geometry: metres east / north of a field origin (the take-off line).
ORIGIN = (33.675, 72.95)
DRONES = (1, 2, 3)
# Take-off spots 15 m apart: more than the Swarm window's 10 m horizontal
# separation limit. At 10 m the drones climb and land side by side inside
# that limit and the separation alarm (rightly) fires.
HOME_EN = {1: (0.0, 0.0), 2: (15.0, 0.0), 3: (30.0, 0.0)}
GS_EN, GS_H = (15.0, -10.0), 2.0          # ESP32-S3 on a 2 m pole behind the line
ALTS = {1: 20.0, 2: 25.0, 3: 30.0}
RTL_ALTS = {1: 30.0, 2: 35.0, 3: 40.0}
FENCE_RADIUS, FENCE_ALT = 60.0, 50.0
# Boxes 10 m apart sideways (plus 5 m in height); all within ~55 m of the GS.
BOXES = {1: [(-10, 5), (-40, 5), (-40, 35), (-10, 35), (-10, 5)],
         2: [(5, 25), (25, 25), (25, 45), (5, 45), (5, 25)],
         3: [(40, 5), (65, 5), (65, 30), (40, 30), (40, 5)]}
FAR_WP = (245.0, 20.0)                     # drone 3's last waypoint, out of range

# PCB-antenna ESP-NOW model: loss after retries vs slant distance.
P_MIN, D50, K = 0.01, 150.0, 14.0


def loss_at(d):
    return P_MIN + (1 - P_MIN) / (1 + math.exp(-(d - D50) / K))


from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

RESULTS, PROCS, TIMELINE = [], [], []
T0 = time.time()
C = mavutil.mavlink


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


def to_ll(e, n):
    lat = ORIGIN[0] + n / 111320.0
    lon = ORIGIN[1] + e / (111320.0 * math.cos(math.radians(ORIGIN[0])))
    return lat, lon


def to_en(lat, lon):
    return ((lon - ORIGIN[1]) * 111320.0 * math.cos(math.radians(ORIGIN[0])),
            (lat - ORIGIN[0]) * 111320.0)


HOMES = {s: to_ll(*HOME_EN[s]) for s in DRONES}


def start_sitl(inst, sysid, home):
    d = os.path.join(WORK, f"sitl{inst}")
    os.makedirs(d, exist_ok=True)
    p = subprocess.Popen(
        [SITL, "-w", f"-I{inst}", "--sysid", str(sysid), "--model", "quad",
         "--home", f"{home[0]},{home[1]},520,0", "--defaults", PARM,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT)
    PROCS.append(p)


# ---------------------------------------------------------------- referee
class Observer(threading.Thread):
    """Referee link per drone. Uploads the mission, then records; other
    threads queue parameter writes and 'set current waypoint' requests."""
    daemon = True

    def __init__(self, sid, port):
        super().__init__()
        self.sid, self.port = sid, port
        self.s = {"mode": None, "armed": None, "alt": None, "lat": None, "lon": None,
                  "gs": None, "wp_current": None}
        self.track, self.modes, self.reached, self.texts = [], [], [], []
        self.params = {}
        self.req = queue.Queue()
        self.ready = threading.Event()
        self.upload_ok, self.n_items = False, 0

    def mission(self):
        alt = ALTS[self.sid]
        pts = list(BOXES[self.sid])
        if self.sid == 3:
            pts.append(FAR_WP)
        items = [(C.MAV_CMD_NAV_WAYPOINT, *HOMES[self.sid], 0)]
        items.append((C.MAV_CMD_NAV_TAKEOFF, *HOMES[self.sid], alt))
        items += [(C.MAV_CMD_NAV_WAYPOINT, *to_ll(e, n), alt) for e, n in pts]
        return items

    def _upload(self, m):
        items = self.mission()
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
            m.mav.mission_item_int_send(m.target_system, m.target_component, x.seq,
                                        C.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd, 0, 1,
                                        0, 0, 0, 0, int(la * 1e7), int(lo * 1e7), al, 0)
        return False, len(items)

    def set_param(self, name, value, timeout=8):
        self.params.pop(name, None)
        self.req.put(("param", name, value))
        end = time.time() + timeout
        while time.time() < end:
            if name in self.params:
                return abs(self.params[name] - value) < 1e-3
            time.sleep(0.1)
        return False

    def set_current(self, seq):
        self.req.put(("current", seq))

    def run(self):
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=200)
        m.wait_heartbeat(timeout=60)
        for _ in range(3):
            ok, n = self._upload(m)
            if ok:
                break
        self.upload_ok, self.n_items = ok, n
        m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 5, 1)
        self.ready.set()
        last_t = 0
        while True:
            try:
                while True:
                    r = self.req.get_nowait()
                    if r[0] == "param":
                        m.mav.param_set_send(m.target_system, m.target_component,
                                             r[1].encode(), float(r[2]), C.MAV_PARAM_TYPE_REAL32)
                    elif r[0] == "current":
                        m.mav.command_long_send(m.target_system, m.target_component,
                                                C.MAV_CMD_DO_SET_MISSION_CURRENT, 0,
                                                r[1], 0, 0, 0, 0, 0, 0)
            except queue.Empty:
                pass
            x = m.recv_match(blocking=True, timeout=0.2)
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
                if tt - last_t >= 0.5 and abs(self.s["lat"]) > 1:
                    last_t = tt
                    e, n = to_en(self.s["lat"], self.s["lon"])
                    self.track.append([now(), round(e, 2), round(n, 2), round(self.s["alt"], 2),
                                       round(self.s["gs"], 2), self.s["mode"], self.s["armed"]])
            elif t == "MISSION_ITEM_REACHED":
                if not self.reached or self.reached[-1][1] != x.seq:
                    self.reached.append((now(), x.seq))
            elif t == "MISSION_CURRENT":
                self.s["wp_current"] = x.seq
            elif t == "PARAM_VALUE":
                self.params[x.param_id] = x.param_value
            elif t == "STATUSTEXT":
                self.texts.append((now(), x.text))

    def en(self):
        if self.s["lat"] is None or abs(self.s["lat"]) < 1:
            return None
        return to_en(self.s["lat"], self.s["lon"])

    def dist_gs(self):
        p = self.en()
        if p is None:
            return 0.0
        return math.sqrt((p[0] - GS_EN[0]) ** 2 + (p[1] - GS_EN[1]) ** 2
                         + ((self.s["alt"] or 0) - GS_H) ** 2)

    def dist_home(self):
        p = self.en()
        if p is None:
            return 0.0
        h = HOME_EN[self.sid]
        return math.hypot(p[0] - h[0], p[1] - h[1])


# --------------------------------------------------------- ESP-NOW model
class Framer:
    """Cuts a byte stream into whole MAVLink frames (v1 and v2)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = 0
            while i < len(self.buf) and self.buf[i] not in (0xFD, 0xFE):
                i += 1
            del self.buf[:i]
            if len(self.buf) < 3:
                return out
            total = self.buf[1] + 8 if self.buf[0] == 0xFE else \
                self.buf[1] + 12 + (13 if self.buf[2] & 1 else 0)
            if len(self.buf) < total:
                return out
            out.append(bytes(self.buf[:total]))
            del self.buf[:total]


class Stats:
    def __init__(self):
        self.packets = self.dropped = self.bytes = self.frames = 0
        self.frames_lost = self.max_frame = self.frags = 0


class EspLink(threading.Thread):
    """Air ESP32s on the drones' SITL SERIAL2, the ESP32-S3 on a pty."""
    daemon = True
    FRAG_HDR = 4

    def __init__(self, ports, observers):
        super().__init__()
        self.rng = random.Random(SEED)
        self.master_fd, slave_fd = pty.openpty()
        tty.setraw(slave_fd)
        self._slave_fd = slave_fd
        self.serial_path = os.ttyname(slave_fd)
        self.obs = observers
        self.air = {}
        for sid, port in ports.items():
            s = socket.create_connection(("127.0.0.1", port), timeout=10)
            s.setblocking(False)
            self.air[sid] = s
        self.up = {s: Stats() for s in ports}
        self.down = {s: Stats() for s in ports}
        self.framers = {s: Framer() for s in ports}
        self.gframer = Framer()
        self._fid = 0

    def loss(self, sid):
        return loss_at(self.obs[sid].dist_gs())

    def _packets(self, frames, st):
        pkts, cur, size = [], [], 0
        for f in frames:
            st.frames += 1
            st.max_frame = max(st.max_frame, len(f))
            if len(f) > ESPNOW_MAX:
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

    def _deliver(self, pkts, st, p_loss, reasm):
        out = []
        for p in pkts:
            st.packets += 1
            st.bytes += sum(len(it[-1]) for it in p)
            if self.rng.random() < p_loss:
                st.dropped += 1
                st.frames_lost += sum(1 for it in p if it[0] == "whole")
                if p[0][0] == "frag":
                    reasm.pop(p[0][1], None)
                    reasm[("dead", p[0][1])] = True
                continue
            for it in p:
                if it[0] == "whole":
                    out.append(it[1])
                    continue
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
        ra_up = {s: {} for s in self.air}
        ra_dn = {s: {} for s in self.air}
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
                    for sid, sock in self.air.items():          # broadcast
                        got = self._deliver(self._packets(frames, self.down[sid]),
                                            self.down[sid], self.loss(sid), ra_dn[sid])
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
                    got = self._deliver(self._packets(frames, self.up[sid]),
                                        self.up[sid], self.loss(sid), ra_up[sid])
                    blob = b"".join(got)
                    while blob:
                        try:
                            n = os.write(self.master_fd, blob)
                            blob = blob[n:]
                        except BlockingIOError:
                            time.sleep(0.001)

    def totals(self, sid):
        return (self.up[sid].packets + self.down[sid].packets,
                self.up[sid].dropped + self.down[sid].dropped)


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
    for i, sid in enumerate(DRONES):
        start_sitl(i, sid, HOMES[sid])
    time.sleep(7)
    obs = {sid: Observer(sid, 5761 + 10 * i) for i, sid in enumerate(DRONES)}
    for o in obs.values():
        o.start()

    app = QApplication(sys.argv)

    def yes(*a, **k):
        return QMessageBox.StandardButton.Yes
    QMessageBox.question = staticmethod(yes)
    QMessageBox.warning = staticmethod(yes)

    def fake_exec(box):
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
    sw.resize(1600, 960)
    pump(3)
    shots = []

    def shot(name, caption, step):
        p = os.path.join(SHOTS, f"{len(shots) + 1:02d}_{name}.png")
        sw.grab().save(p)
        shots.append({"file": os.path.basename(p), "caption": caption, "t": now(), "step": step})

    def V(sid):
        return sw._vehicle(sid) or {}

    def pick(sids):
        for s, c in sw.cards.items():
            c.check.setChecked(s in sids)

    def retry(kind, sids, cond, tries=4, wait=6, everyone=False):
        for n in range(1, tries + 1):
            pick(sids)
            sw.group(kind, everyone=everyone)
            if wait_for(lambda: all(cond(s) for s in sids), wait):
                return n
            sids = [s for s in sids if not cond(s)]
            note(f"re-click {kind} for {sids}")
        return None

    # 0.5 s samples: distance to the GS, packet loss, what the GCS shows.
    samples = []
    sep = {"min": None, "at": None, "alarms": set()}
    prev = {}
    esp_box = {}

    def sample():
        esp = esp_box.get("esp")
        row = {"t": now()}
        for s in DRONES:
            d = obs[s].dist_gs()
            v = V(s)
            loss = None
            if esp:
                tot, drp = esp.totals(s)
                pt, pd = prev.get(s, (0, 0))
                n_pk, n_lost = tot - pt, drp - pd
                prev[s] = (tot, drp)
                if n_pk >= 3:
                    loss = round(n_lost / n_pk, 3)
            else:
                n_pk = n_lost = 0
            row[s] = {"d": round(d, 1), "n": n_pk, "lost": n_lost, "home": round(obs[s].dist_home(), 1),
                      "state": v.get("link_state"), "hb": round(v.get("hb_age") or 0, 2),
                      "loss": loss, "model": round(loss_at(d), 3), "mode": obs[s].s["mode"],
                      "alt": obs[s].s["alt"]}
        samples.append(row)
        pts = {s: obs[s].en() for s in DRONES}
        for a in DRONES:
            for b in DRONES:
                if a < b and pts[a] and pts[b] and (obs[a].s["alt"] or 0) > 3 and (obs[b].s["alt"] or 0) > 3:
                    h = math.hypot(pts[a][0] - pts[b][0], pts[a][1] - pts[b][1])
                    dd = math.hypot(h, obs[a].s["alt"] - obs[b].s["alt"])
                    if sep["min"] is None or dd < sep["min"]:
                        sep.update(min=round(dd, 1), at=now(), pair=(a, b))
        for k in sw._alarm_keys:
            if k[0] == "separation":
                sep["alarms"].add(str(k))
    sampler = QTimer()
    sampler.timeout.connect(sample)
    sampler.start(500)

    for o in obs.values():
        o.ready.wait(60)
    check("0. missions loaded on all three drones (referee link)",
          all(o.upload_ok for o in obs.values()), {s: o.n_items for s, o in obs.items()})
    fence = {}
    for s in DRONES:
        ok = all(obs[s].set_param(n, v) for n, v in (
            ("FENCE_TYPE", 3), ("FENCE_RADIUS", FENCE_RADIUS), ("FENCE_ALT_MAX", FENCE_ALT),
            ("FENCE_ACTION", 1), ("FENCE_ENABLE", 1)))
        fence[s] = ok
    check(f"0. geofence on every drone: {FENCE_RADIUS:.0f} m radius, {FENCE_ALT:.0f} m high, RTL",
          all(fence.values()), fence)

    # ---------------------------------------------------------- 1. connect
    phase("1. Connect the ESP32-S3")
    esp = EspLink({1: 5762, 2: 5772, 3: 5782}, obs)
    esp.start()
    esp_box["esp"] = esp
    sw.add_link(esp.serial_path, 115200)
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 40)
    check("1. three drones join on the one ESP32-S3 serial port", ok,
          [v["sysid"] for v in sw.snap["vehicles"]])
    wait_for(lambda: all(V(s).get("lat") and V(s).get("sats") for s in DRONES), 40)
    pump(3)
    links = {l["connection"]: l["vehicles"] for l in sw.snap["links"]}
    check("1. one link carrying three drones, all Copter and LIVE",
          links.get(esp.serial_path) == 3 and all(
              V(s).get("interface") == "copter" and V(s).get("link_state") == "ok" for s in DRONES),
          {"links": links, "state": {s: V(s).get("link_state") for s in DRONES}})
    shot("connected", "Three drones on one ESP32-S3 serial port, LIVE heartbeats.", 1)

    # -------------------------------------------------------- 2. readiness
    phase("2. Readiness")
    sw.apply_failsafe()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines()
                         if "Fail-safe accepted" in l) >= 3, 45)
    sw.rtl_base.setValue(RTL_ALTS[1])
    sw.rtl_step.setValue(RTL_ALTS[2] - RTL_ALTS[1])
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines()
                         if "RTL altitude" in l and "accepted" in l) >= 3, 40)
    pump(2)
    after = None
    for attempt in range(3):
        sw.readiness = {}
        sw.check_readiness()
        wait_for(lambda: len(sw.readiness) == 3, 40)
        pump(1)
        after = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
        if after == ["OK", "OK", "OK"]:
            break
    check("2. readiness OK on all three after Apply fail-safe + RTL altitudes",
          after == ["OK", "OK", "OK"], after)
    shot("readiness", "Readiness: fail-safe on, RTL altitudes 30 / 35 / 40 m.", 2)

    # --------------------------------------------------- 3. arm + takeoff
    phase("3. Guided, Arm, Takeoff")
    retry("guided", list(DRONES), lambda s: obs[s].s["mode"] == "GUIDED")
    n_a = None
    for attempt in range(10):
        pick(list(DRONES))
        sw.group("arm")
        if wait_for(lambda: all(obs[s].s["armed"] for s in DRONES), 6):
            n_a = attempt + 1
            break
        pump(2)
    check("3. all three armed", n_a is not None, f"arm clicks {n_a}")
    wait_for(lambda: all(V(s).get("armed") for s in DRONES), 6)
    sw.takeoff_alt.setValue(ALTS[1])
    sw.takeoff_step.setValue(ALTS[2] - ALTS[1])
    n_t = retry("takeoff", list(DRONES), lambda s: (obs[s].s["alt"] or 0) > 2, wait=8)
    ok = wait_for(lambda: all((obs[s].s["alt"] or 0) >= ALTS[s] - 1 for s in DRONES), 60)
    pump(3)
    got = {s: round(obs[s].s["alt"] or 0, 1) for s in DRONES}
    check("3. takeoff to 20 / 25 / 30 m", ok, f"{got}, clicks {n_t}")
    shot("airborne", "All three airborne at 20, 25 and 30 m.", 3)

    # ------------------------------------------------------------ 4. AUTO
    phase("4. Missions (drone 3 heads out; its fence turns it back)")
    n_auto = retry("auto", list(DRONES), lambda s: obs[s].s["mode"] == "AUTO")
    check("4. Auto on all three", n_auto is not None, f"clicks {n_auto}")
    last = {s: obs[s].n_items - 1 for s in DRONES}
    box_last = {1: last[1], 2: last[2], 3: last[3] - 1}
    wait_for(lambda: all(obs[s].s["wp_current"] and obs[s].s["wp_current"] >= 4 for s in DRONES), 60)
    pump(1)
    shot("missions", "Missions in progress: each drone in its own box.", 4)
    ok = wait_for(lambda: obs[3].s["mode"] == "RTL", 120, 0.5)
    breach = {"home": round(obs[3].dist_home(), 1), "gs": round(obs[3].dist_gs(), 1),
              "state": V(3).get("link_state"), "t": now()}
    fence_txt = [t for _, t in obs[3].texts if "ence" in t]
    check("4. drone 3's 60 m geofence turns it back (RTL) before the link fails",
          ok and breach["state"] == "ok" and breach["home"] < 75,
          f"RTL at {breach['home']} m from home, {breach['gs']} m from the ground ESP, "
          f"GCS shows {breach['state']}; {fence_txt[:2]}")
    pump(1)
    shot("fence", "Drone 3 reaches its 60 m fence and turns back; the link is still LIVE.", 4)
    ok = wait_for(lambda: all(any(q == box_last[s] for _, q in obs[s].reached) for s in (1, 2)), 120, 1)
    reached = {s: sorted({q for _, q in obs[s].reached}) for s in DRONES}
    check("4. drones 1 and 2 reach every waypoint of their boxes",
          ok and all(set(range(2, box_last[s] + 1)) <= set(reached[s]) for s in (1, 2)), reached)
    ok = wait_for(lambda: obs[3].s["armed"] is False, 120, 1)
    check("4. drone 3 lands at home and disarms",
          ok and obs[3].dist_home() < 3, f"{obs[3].dist_home():.1f} m from home")
    # Judge the link on totals: a 0.5 s window holds only a few packets, so
    # one lost packet already reads as 25 %.
    near = [r[s] for r in samples for s in DRONES if r[s].get("n") and r[s]["d"] < 80]
    n_pk = sum(x["n"] for x in near)
    n_lost = sum(x["lost"] for x in near)
    frac = n_lost / n_pk if n_pk else None
    check("4. link healthy inside the demo area (packet loss within 80 m of the ESP32-S3 under 5 %)",
          frac is not None and frac < 0.05,
          f"{n_lost} of {n_pk} packets lost ({(frac or 0) * 100:.1f} %)")
    check("4. no separation alarm", not sep["alarms"], sorted(sep["alarms"]))

    # ---------------------------------------------------- 5. range probe
    phase("5. Range probe: drone 3, fence off")
    ok = obs[3].set_param("FENCE_ENABLE", 0)
    check("5. drone 3 fence off for the range probe (referee link)", ok)
    n_g = retry("guided", [3], lambda s: obs[s].s["mode"] == "GUIDED")
    n_a = None
    for attempt in range(6):
        pick([3])
        sw.group("arm")
        if wait_for(lambda: obs[3].s["armed"], 6):
            n_a = attempt + 1
            break
        pump(2)
    wait_for(lambda: V(3).get("armed"), 6)
    sw.takeoff_alt.setValue(ALTS[3])
    retry("takeoff", [3], lambda s: (obs[s].s["alt"] or 0) > 2, wait=8)
    wait_for(lambda: (obs[3].s["alt"] or 0) >= ALTS[3] - 1, 40)
    obs[3].set_current(last[3])
    pump(1)
    n_auto = retry("auto", [3], lambda s: obs[s].s["mode"] == "AUTO")
    check("5. drone 3 re-armed, up to 30 m, Auto to the far waypoint",
          n_a is not None and n_auto is not None, f"arm {n_a}, auto {n_auto}")
    t_probe = now()
    ev = {}

    def watch():
        st = V(3).get("link_state")
        d = round(obs[3].dist_gs(), 1)
        if st == "stale" and "stale" not in ev:
            ev["stale"] = (now(), d)
        if st == "lost" and "lost" not in ev:
            ev["lost"] = (now(), d)
        if obs[3].s["mode"] == "RTL" and "rtl" not in ev:
            ev["rtl"] = (now(), d)
        if "lost" in ev and st == "ok" and "back" not in ev:
            ev["back"] = (now(), d)
        return "back" in ev
    w = QTimer()
    w.timeout.connect(watch)
    w.start(200)
    wait_for(lambda: "lost" in ev, 90, 0.5)
    pump(1)
    shot("drone3_lost", "Range probe: drone 3 out of ESP-NOW range, LOST in the GCS.", 5)
    wait_for(lambda: "back" in ev, 120, 0.5)
    w.stop()
    others = {s: (V(s).get("link_state"), obs[s].s["mode"]) for s in (1, 2)}
    check("5. GCS shows drone 3 STALE as it nears the edge of range",
          "stale" in ev, f"STALE at {ev.get('stale', (0, '-'))[1]} m from the ground ESP")
    check("5. GCS shows drone 3 LOST beyond the edge",
          "lost" in ev, f"LOST at {ev.get('lost', (0, '-'))[1]} m")
    check("5. drone 3's own GCS fail-safe flies it home (RTL)",
          "rtl" in ev and any("ailsafe" in t for tt, t in obs[3].texts if tt >= t_probe),
          f"RTL at {ev.get('rtl', (0, '-'))[1]} m; {[t for tt, t in obs[3].texts if tt >= t_probe and 'ail' in t][:2]}")
    check("5. link back (LIVE) as drone 3 returns",
          "back" in ev, f"LIVE again at {ev.get('back', (0, '-'))[1]} m")
    check("5. drones 1 and 2 unaffected (LIVE, still in AUTO)",
          all(st == "ok" and m == "AUTO" for st, m in others.values()), others)
    wait_for(lambda: obs[3].s["armed"] is False, 150, 1)
    check("5. drone 3 lands at home after the fail-safe",
          obs[3].s["armed"] is False and obs[3].dist_home() < 3, f"{obs[3].dist_home():.1f} m")

    # -------------------------------------------------------- 6. RTL ALL
    phase("6. RTL ALL")
    n_rtl = retry("rtl", [1, 2], lambda s: obs[s].s["mode"] in ("RTL", "LAND"), everyone=True)
    check("6. RTL ALL reaches drones 1 and 2", n_rtl is not None, f"clicks {n_rtl}")
    pump(8)
    shot("rtl_all", "RTL ALL: drones 1 and 2 return at 30 and 35 m.", 6)
    down = wait_for(lambda: all(obs[s].s["armed"] is False for s in DRONES), 200, 1)
    dists = {s: round(obs[s].dist_home(), 1) for s in DRONES}
    check("6. all three landed and disarmed at their own homes",
          down and all(d < 3 for d in dists.values()), dists)
    pump(3)
    shot("landed", "All three landed and disarmed.", 6)
    phase("end")
    sampler.stop()

    log = sw.log.toPlainText()
    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(log)
    st = {d: {s: dict(vars(getattr(esp, d)[s])) for s in DRONES} for d in ("up", "down")}
    out = {
        "seed": SEED, "espnow_max": ESPNOW_MAX,
        "model": {"p_min": P_MIN, "d50": D50, "k": K},
        "origin": ORIGIN, "homes_en": HOME_EN, "gs_en": GS_EN, "gs_h": GS_H,
        "alts": ALTS, "rtl_alts": RTL_ALTS, "fence": [FENCE_RADIUS, FENCE_ALT],
        "boxes": BOXES, "far_wp": FAR_WP,
        "results": RESULTS, "timeline": TIMELINE, "shots": shots,
        "tracks": {s: obs[s].track for s in DRONES},
        "modes": {s: obs[s].modes for s in DRONES},
        "reached": {s: obs[s].reached for s in DRONES},
        "vehicle_text": {s: obs[s].texts for s in DRONES},
        "samples": samples, "link": st, "breach": breach,
        "probe": {k: list(v) for k, v in ev.items()},
        "separation": {"min": sep["min"], "at": sep["at"], "pair": sep.get("pair"),
                       "alarms": sorted(sep["alarms"])},
        "home_error_m": dists, "duration_s": now(),
    }
    with open(os.path.join(WORK, "results.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    main_win.close()
    failed = [r for r in RESULTS if not r["ok"]]
    print(f"\nswarm ESP32 sim: {len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed; "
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
