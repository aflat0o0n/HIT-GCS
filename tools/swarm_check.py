#!/usr/bin/env python
"""Acceptance test for the Swarm window: three ArduCopter SITL drones at once.

Starts three ArduCopter SITL instances itself (system IDs 1, 2, 3, homes
about 6.5 m apart), and connects them the two ways a real fleet would be:

    drones 1 + 2  -> one SHARED UDP link through a relay that behaves like a
                     Wi-Fi router / mesh radio (every packet to everyone)
    drone 3       -> its own TCP link

Every check is made against a separate observer link per drone (SITL
SERIAL1) that the GCS never uses. In order:

  1. Fleet: three cards, right IDs and types, LIVE heartbeats, link counts.
  2. Readiness: finds GCS ID 254 unheard, GCS fail-safe off, equal RTL
     altitudes; Apply fail-safe + Write staggered RTL altitudes fix all of
     it (verified on each vehicle).
  3. Arm all; Takeoff all to 20 / 25 / 30 m - each drone to its OWN height,
     which proves per-drone addressing over the shared link.
  4. Separation alarm: raising the vertical limit above the 5 m stagger
     flags exactly the neighbouring pairs, and clears again.
  5. Hold on drone 2 only: only drone 2 changes mode.
  6. Link loss: the shared link goes silent; drones 1 and 2 show LOST and
     their own GCS fail-safe (set in step 2) flies them home; drone 3 on its
     own link is unaffected.
  7. RTL ALL: everything lands at its own home and disarms.
  8. A fourth drone that also claims system ID 2 is flagged ID CONFLICT and
     commands to drone 2 are refused.

    QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \\
        python tools/swarm_check.py

Exit status is the number of failed checks.
"""
import os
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
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
SITL = os.environ.get("SITL", "/tmp/claude-0/sitl/arducopter")
PARM = os.environ.get("PARM", "/tmp/claude-0/sitl/copter.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_check"))
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS, exist_ok=True)
GCS_UDP = 14560
HOMES = {1: (33.675, 72.95), 2: (33.675, 72.95007), 3: (33.675, 72.95014)}

from pymavlink import mavutil                                   # noqa: E402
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


class Observer(threading.Thread):
    daemon = True

    def __init__(self, port):
        super().__init__()
        self.port, self.s = port, {"mode": None, "armed": None, "alt": None,
                                   "lat": None, "lon": None}

    def run(self):
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=200)
        m.wait_heartbeat(timeout=60)
        m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 4, 1)
        while True:
            x = m.recv_match(blocking=True, timeout=1)
            if x is None:
                continue
            if x.get_type() == "HEARTBEAT" and x.get_srcComponent() == 1 and x.type != 6:
                self.s["mode"], self.s["armed"] = m.flightmode, bool(x.base_mode & 128)
            elif x.get_type() == "GLOBAL_POSITION_INT":
                self.s.update(alt=x.relative_alt / 1000.0, lat=x.lat / 1e7, lon=x.lon / 1e7)


class Relay(threading.Thread):
    """A shared radio: every byte from any drone goes to the GCS, every byte
    from the GCS goes to every drone. `enabled=False` is the link dying."""
    daemon = True

    def __init__(self, tcp_ports, gcs_port):
        super().__init__()
        self.tcp = []
        for p in tcp_ports:
            s = socket.create_connection(("127.0.0.1", p), timeout=10)
            s.setblocking(False)
            self.tcp.append(s)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.udp.setblocking(False)
        self.gcs = ("127.0.0.1", gcs_port)
        self.enabled = True

    def run(self):
        while True:
            r, _, _ = select.select(self.tcp + [self.udp], [], [], 0.5)
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        if self.enabled:
                            for t in self.tcp:
                                t.sendall(data)
                    else:
                        data = s.recv(65535)
                        if data and self.enabled:
                            self.udp.sendto(data, self.gcs)
                except (BlockingIOError, ConnectionRefusedError):
                    pass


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
    for i, sid in enumerate((1, 2, 3)):
        start_sitl(i, sid, HOMES[sid])
    time.sleep(7)
    obs = {sid: Observer(5761 + 10 * i) for i, sid in enumerate((1, 2, 3))}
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
    shot_n = [0]

    def shot(name):
        shot_n[0] += 1
        sw.grab().save(os.path.join(SHOTS, f"{shot_n[0]:02d}_{name}.png"))

    def V(sid):
        return sw._vehicle(sid) or {}

    check("Swarm tab opens the Swarm window", sw.isVisible())
    # ---------------------------------------------------------- 1. fleet
    relay = Relay([5762, 5772], GCS_UDP)
    relay.start()
    sw.add_link(f"udpin:0.0.0.0:{GCS_UDP}")
    sw.add_link("tcp:127.0.0.1:5782")
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 40)
    check("1. three drones join (IDs 1, 2, 3)", ok, [v["sysid"] for v in sw.snap["vehicles"]])
    wait_for(lambda: all(V(s).get("lat") and V(s).get("sats") for s in (1, 2, 3)), 30)
    pump(3)
    check("1. all Copter, all LIVE",
          all(V(s).get("interface") == "copter" and V(s).get("link_state") == "ok" for s in (1, 2, 3)),
          {s: (V(s).get("interface"), V(s).get("link_state")) for s in (1, 2, 3)})
    links = {l["connection"]: l["vehicles"] for l in sw.snap["links"]}
    check("1. shared UDP link carries 2 drones, TCP link 1",
          links.get(f"udpin:0.0.0.0:{GCS_UDP}") == 2 and links.get("tcp:127.0.0.1:5782") == 1, links)
    check("1. heartbeat ages under 2 s",
          all(V(s).get("hb_age", 99) < 2 for s in (1, 2, 3)),
          {s: round(V(s).get("hb_age", 99), 2) for s in (1, 2, 3)})
    check("1. cards show telemetry (battery, GPS)",
          all(sw.cards[s].vals["batt"].text() != "--" and sw.cards[s].vals["gps"].text() != "--"
              for s in (1, 2, 3)), {s: (sw.cards[s].vals["batt"].text(), sw.cards[s].vals["gps"].text())
                                     for s in (1, 2, 3)})
    nmark = {"n": None}
    sw.map_view.page().runJavaScript("window.swarm ? document.querySelectorAll('.sw-rot').length : -1",
                                     lambda n: nmark.__setitem__("n", n))
    pump(1)
    check("1. three drone markers on the map", nmark["n"] == 3, nmark["n"])
    shot("fleet_connected")

    # ------------------------------------------------------ 2. readiness
    sw.check_readiness()
    wait_for(lambda: len(sw.readiness) == 3, 30)
    pump(1)
    res = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
    check("2. readiness finds the problems on fresh drones",
          len(res) == 3 and all("GCS 254 not heard" in t and "GCS fail-safe off" in t
                                and "same RTL alt" in t for t in res), res)
    shot("readiness_before")
    sw.apply_failsafe()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines() if "Fail-safe accepted" in l) >= 3, 40)
    sw.rtl_base.setValue(30)
    sw.rtl_step.setValue(5)
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in sw.log.toPlainText().splitlines() if "RTL altitude" in l
                         and "accepted" in l) >= 3, 30)
    pump(2)
    sw.readiness = {}
    sw.check_readiness()
    wait_for(lambda: len(sw.readiness) == 3, 30)
    pump(1)
    res = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
    alts = {s: sw.readiness[s]["rtl_alt"] for s in (1, 2, 3)}
    check("2. after Apply fail-safe + RTL altitudes: all OK",
          res == ["OK", "OK", "OK"], res)
    check("2. RTL altitudes 30 / 35 / 40 m on the vehicles",
          [round(alts[s][1]) for s in (1, 2, 3)] == [30, 35, 40], alts)
    # The automatic re-check after the writes must agree, with nothing
    # "not read": overlapping reads of one parameter used to time out.
    pump(6)
    wait_for(lambda: sw.ready_table.rowCount() == 3 and all(
        sw.ready_table.item(r, 4) for r in range(3)), 20)
    pump(2)
    res2 = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
    check("2. automatic re-check after the writes: all OK, nothing 'not read'",
          res2 == ["OK", "OK", "OK"], res2)
    shot("readiness_after")

    # ------------------------------------------------ 3. arm + takeoff
    sw.group("guided")
    wait_for(lambda: all(obs[s].s["mode"] == "GUIDED" for s in (1, 2, 3)), 10)
    for attempt in range(10):
        sw.group("arm")              # excludes drones already armed
        if wait_for(lambda: all(obs[s].s["armed"] for s in (1, 2, 3)), 5):
            break
        pump(2)
    check("3. Arm all: all three armed (observer)", all(obs[s].s["armed"] for s in (1, 2, 3)),
          f"after {attempt + 1} attempt(s)")
    # Act on what the GCS shows, as an operator does: armed state arrives
    # in the 1 Hz heartbeat, so the GCS can trail the observer by a second.
    check("3. GCS shows all three ARMED",
          wait_for(lambda: all(V(s).get("armed") for s in (1, 2, 3)), 5))
    sw.takeoff_alt.setValue(20)
    sw.takeoff_step.setValue(5)
    sw.group("takeoff")
    targets = {1: 20, 2: 25, 3: 30}
    ok = wait_for(lambda: all((obs[s].s["alt"] or 0) >= targets[s] - 1.0 for s in (1, 2, 3)), 60)
    pump(4)
    got = {s: round(obs[s].s["alt"] or 0, 1) for s in (1, 2, 3)}
    check("3. Takeoff all: each drone to its own height 20/25/30 m",
          ok and all(abs(got[s] - targets[s]) < 1.5 for s in (1, 2, 3)), got)
    shot("airborne_staggered")

    # --------------------------------------------- 4. separation alarm
    # The stagger puts neighbours 5 m apart in height and about 6.5 m apart
    # sideways. Limits are set clearly either side of that 5 m: altitude
    # reads wander by centimetres, so a limit AT 5 m would flip on noise.
    def settle():
        pump(3.8)                      # past the 3 s alarm hold (no flicker)

    def pairs():
        return sorted(k[1] for k in sw._alarm_keys if k[0] == "separation")
    sw.min_v.setValue(4.0)
    settle()
    check("4. 4 m vertical limit: no separation alarm (stagger is 5 m)",
          pairs() == [], pairs())
    sw.min_v.setValue(6.0)
    settle()
    check("4. 6 m vertical limit: alarms for pairs 1-2 and 2-3 only (1-3 is 10 m apart)",
          pairs() == [(1, 2), (2, 3)], pairs())
    check("4. alarm banner and both drones' cards flagged",
          not sw.alarm_banner.isHidden() and sw.cards[2].alarm, sw.alarm_banner.text()[:120])
    shot("separation_alarm")
    sw.min_v.setValue(4.0)
    settle()
    check("4. alarms clear when the limit is lowered again",
          pairs() == [] and sw.alarm_banner.isHidden(), pairs())
    sw.min_v.setValue(3.0)

    # ----------------------------------------------- 5. hold one drone
    for s, c in sw.cards.items():
        c.check.setChecked(s == 2)
    sw.group("hold")
    ok = wait_for(lambda: obs[2].s["mode"] == "BRAKE", 10)
    pump(2)
    check("5. Hold on drone 2 only: 2 in BRAKE, 1 and 3 still GUIDED",
          ok and obs[1].s["mode"] == "GUIDED" and obs[3].s["mode"] == "GUIDED",
          {s: obs[s].s["mode"] for s in (1, 2, 3)})
    sw._select_all(True)

    # ------------------------------------------------- 6. link loss
    relay.enabled = False
    note("shared link silenced")
    lost = wait_for(lambda: V(1).get("link_state") == "lost" and V(2).get("link_state") == "lost", 15)
    check("6. drones 1 and 2 shown LOST, drone 3 still LIVE",
          lost and V(3).get("link_state") == "ok",
          {s: V(s).get("link_state") for s in (1, 2, 3)})
    check("6. link-loss alarms raised",
          {k[1] for k in sw._alarm_keys if k[0] == "link"} == {(1,), (2,)},
          [k for k in sw._alarm_keys])
    shot("link_lost")
    ok = wait_for(lambda: obs[1].s["mode"] == "RTL" and obs[2].s["mode"] == "RTL", 20)
    check("6. their own GCS fail-safe flies 1 and 2 home (RTL); 3 unaffected",
          ok and obs[3].s["mode"] == "GUIDED", {s: obs[s].s["mode"] for s in (1, 2, 3)})
    relay.enabled = True
    check("6. link restored: 1 and 2 LIVE again",
          wait_for(lambda: V(1).get("link_state") == "ok" and V(2).get("link_state") == "ok", 15))

    # ------------------------------------------------------ 7. RTL ALL
    sw.group("rtl", everyone=True)
    ok = wait_for(lambda: obs[3].s["mode"] == "RTL", 10)
    check("7. RTL ALL reaches drone 3", ok, obs[3].s["mode"])
    down = wait_for(lambda: all(obs[s].s["armed"] is False for s in (1, 2, 3)), 150, 1)
    from swarm_engine import haversine_m
    dists = {s: round(haversine_m(obs[s].s["lat"], obs[s].s["lon"], *HOMES[s]), 1)
             for s in (1, 2, 3)}
    check("7. all landed and disarmed, each at its own home",
          down and all(d < 3.0 for d in dists.values()), dists)
    pump(3)
    shot("landed")

    # ------------------------------------------------ 8. SYSID conflict
    start_sitl(3, 2, (33.6752, 72.9502))         # a 4th drone, also ID 2
    time.sleep(7)
    sw.add_link("tcp:127.0.0.1:5792")
    ok = wait_for(lambda: V(2).get("link_state") == "conflict", 20)
    check("8. second aircraft with ID 2 -> drone 2 ID CONFLICT", ok, V(2).get("link_state"))
    for s, c in sw.cards.items():
        c.check.setChecked(s == 2)
    n_before = len(sw.log.toPlainText().splitlines())
    sw.group("guided")
    pump(1)
    tail = "\n".join(sw.log.toPlainText().splitlines()[n_before:])
    check("8. commands to drone 2 refused (duplicate system ID)",
          "duplicate system ID" in tail, tail[-160:])
    shot("conflict")

    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(sw.log.toPlainText())
    main_win.close()
    for p in PROCS:
        p.terminate()
    failed = [n for n, ok in RESULTS if not ok]
    print(f"\nswarm check: {len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed; "
          f"screenshots in {SHOTS}", flush=True)
    return len(failed)


if __name__ == "__main__":
    try:
        rc = main()
    finally:
        for p in PROCS:
            p.terminate()
    sys.exit(rc)
