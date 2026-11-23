#!/usr/bin/env python
"""Set ID and restart detection on a shared link (simulated ESP32 bench).

Reproduces the real-hardware bench: drones that all left the box as system
ID 1, on one ESP32 ground station, one of them restarting by itself every
~33 s. Two ArduCopter SITL drones (both ID 1, saved parameters kept between
restarts, like a real flight controller) joined onto one UDP link by a relay
that reconnects when a drone is switched off and on. A referee link per
drone (SERIAL1) checks what each really does.

  1. both on ID 1: ID CONFLICT; Set ID is refused (in the window and in the
     engine) and neither drone changes ID;
  2. drone B switched off, link re-added: drone 1 alone, no conflict; Set ID
     -> 2 takes effect (the FC itself now sends as 2), card 1 is replaced by
     card 2 without a conflict or a restart warning;
  3. drone B switched on again: two cards, 1 and 2, no conflict; Arm with
     only drone 1 ticked arms drone B and NOT drone A;
  4. drone A (now ID 2) switched off and on: a restart warning names it and
     says the GCS did not ask; a second restart raises an alarm; the
     renumbered ID survived the restart; drone 1 gets no false warning;
  5. a watchdog message from a drone is reported as a software fault.

    QT_QPA_PLATFORM=offscreen python tools/swarm_setid_check.py
"""
import os
import select
import shutil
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
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_setid_check"))
UDP = 14598

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QInputDialog, QMessageBox  # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402
from swarm_ack_check import frames                              # noqa: E402

RESULTS = []
T0 = time.time()
HOMES = {0: "33.675,72.95,520,0", 1: "33.675,72.95020,520,0"}
PROCS = {}


def note(m):
    print(f"[{time.time() - T0:6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


def power_on(inst):
    """Start a drone. No -w and no --sysid: like a real FC it starts from
    its saved parameters, so an ID written by Set ID survives a restart."""
    d = os.path.join(WORK, f"sitl{inst}")
    os.makedirs(d, exist_ok=True)
    PROCS[inst] = subprocess.Popen(
        [SITL, f"-I{inst}", "--model", "quad", "--home", HOMES[inst], "--defaults", PARM,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "a"), stderr=subprocess.STDOUT)


def power_off(inst):
    p = PROCS.pop(inst, None)
    if p:
        p.terminate()
        p.wait(10)


class Bridge(threading.Thread):
    """Every drone's SERIAL2 onto one UDP stream (the ESP32 ground station).
    Reconnects to a drone that was switched off and on."""
    daemon = True

    def __init__(self, ports, udp_port):
        super().__init__()
        self.ports = ports
        self.socks = {}                          # port -> socket
        self.buf = {}
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.udp.setblocking(False)
        self.gcs = ("127.0.0.1", udp_port)
        self.running = True
        self.last_try = 0

    def _connect(self):
        if time.time() - self.last_try < 1:
            return
        self.last_try = time.time()
        for p in self.ports:
            if p not in self.socks:
                try:
                    s = socket.create_connection(("127.0.0.1", p), timeout=0.5)
                    s.setblocking(False)
                    self.socks[p], self.buf[p] = s, b""
                except OSError:
                    pass

    def _drop(self, p):
        s = self.socks.pop(p, None)
        if s:
            s.close()

    def run(self):
        while self.running:
            self._connect()
            rev = {s: p for p, s in self.socks.items()}
            r, _, _ = select.select(list(rev) + [self.udp], [], [], 0.3)
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        for p, t in list(self.socks.items()):
                            try:
                                t.sendall(data)
                            except OSError:
                                self._drop(p)
                    else:
                        p = rev[s]
                        data = s.recv(65535)
                        if not data:
                            self._drop(p)
                            continue
                        fs, self.buf[p] = frames(self.buf[p] + data)
                        if fs:
                            self.udp.sendto(b"".join(fs), self.gcs)
                except BlockingIOError:
                    pass
                except OSError:
                    if s is not self.udp:
                        self._drop(rev[s])
        for p in list(self.socks):
            self._drop(p)
        self.udp.close()


class Referee(threading.Thread):
    """What one drone really does, on its own SERIAL1."""
    daemon = True

    def __init__(self, port):
        super().__init__()
        self.port = port
        self.sysid = None
        self.armed_ever = False

    def run(self):
        while True:
            try:
                m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=200,
                                               autoreconnect=True, retries=1000)
                while True:
                    x = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
                    if x is not None and x.get_srcComponent() == 1 and x.type != 6:
                        self.sysid = x.get_srcSystem()
                        if x.base_mode & 128:
                            self.armed_ever = True
            except Exception:
                time.sleep(1)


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
    shutil.rmtree(WORK, ignore_errors=True)
    os.makedirs(WORK)
    power_on(0)
    power_on(1)
    time.sleep(7)
    ref = {0: Referee(5761), 1: Referee(5771)}
    for r in ref.values():
        r.start()
    app = QApplication(sys.argv)
    asked = []
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    QMessageBox.warning = staticmethod(lambda *a, **k: asked.append(a[2]) or QMessageBox.StandardButton.Ok)
    want_id = [2]
    QInputDialog.getInt = staticmethod(lambda *a, **k: (want_id[0], True))
    win = g.GroundControlStation()
    win.show()
    pump(2)
    win._switch_tab(4)
    sw = win._swarm_window
    eng = sw.thread.engine
    pump(2)
    bridge = Bridge([5762, 5772], UDP)
    bridge.start()
    sw.add_link(f"udpin:0.0.0.0:{UDP}")
    V = lambda s: sw._vehicle(s) or {}
    log = lambda: sw.log.toPlainText()

    # 1 -----------------------------------------------------------------
    ok = wait_for(lambda: V(1).get("link_state") == "conflict", 40)
    check("1. two drones on ID 1: ID CONFLICT", ok and list(sw.cards) == [1], sorted(sw.cards))
    pump(1)
    sw._select_all(False)
    sw.cards[1].check.setChecked(True)
    sw.set_system_id()
    pump(4)
    refused = False
    try:
        eng.set_system_id(1, 2)
    except ValueError as e:
        refused = "duplicate" in str(e)
    check("1. Set ID refused while two drones share the ID (window and engine)",
          asked and "Two flight controllers" in asked[-1] and refused, asked[-1:])
    check("1. neither drone changed ID", ref[0].sysid == 1 and ref[1].sysid == 1,
          (ref[0].sysid, ref[1].sysid))

    # 2 -----------------------------------------------------------------
    power_off(1)
    sw._remove_link(sw.snap["links"][0]["id"])
    pump(3)
    sw.add_link(f"udpin:0.0.0.0:{UDP}")
    ok = wait_for(lambda: V(1).get("link_state") == "ok" and V(1).get("hb_count", 0) >= 6, 30)
    pump(3)
    check("2. drone B off, link re-added: drone 1 alone, no conflict",
          ok and V(1).get("link_state") == "ok", V(1).get("link_state"))
    n0 = len(log().splitlines())
    sw._select_all(False)
    sw.cards[1].check.setChecked(True)
    sw.set_system_id()
    ok = wait_for(lambda: 2 in sw.cards and 1 not in sw.cards, 30)
    pump(3)
    tail = "\n".join(log().splitlines()[n0:])
    check("2. Set ID 1 -> 2 accepted; card 1 replaced by card 2",
          ok and "Set system ID 1 -> 2 accepted" in tail and sorted(sw.cards) == [2],
          [l for l in tail.splitlines() if "ID" in l][-3:])
    check("2. the flight controller itself now sends as ID 2", ref[0].sysid == 2, ref[0].sysid)
    check("2. no conflict, no restart warning, drone 2 LIVE",
          V(2).get("link_state") == "ok" and "TWO flight" not in tail and "RESTARTED" not in tail,
          V(2).get("link_state"))

    # 3 -----------------------------------------------------------------
    power_on(1)
    ok = wait_for(lambda: V(1).get("link_state") == "ok" and V(2).get("link_state") == "ok", 40)
    pump(5)
    check("3. drone B back on: two cards, 1 and 2, no conflict",
          ok and sorted(sw.cards) == [1, 2] and V(1).get("link_state") == "ok", sorted(sw.cards))
    wait_for(lambda: V(1).get("ekf_ok") and (V(1).get("gps_fix") or 0) >= 3, 90)
    pump(5)
    sw._select_all(False)
    sw.cards[1].check.setChecked(True)
    ok = False
    for _ in range(4):                       # GPS/EKF may still be settling
        sw.group("arm")
        if wait_for(lambda: V(1).get("armed"), 10):
            ok = True
            break
        pump(5)
    check("3. Arm with only drone 1 ticked arms drone B, NOT drone A",
          ok and ref[1].armed_ever and not ref[0].armed_ever,
          {"B armed": ref[1].armed_ever, "A armed": ref[0].armed_ever})
    sw.group("disarm")
    wait_for(lambda: not V(1).get("armed"), 15)

    # 4 -----------------------------------------------------------------
    pump(5)
    n0 = len(log().splitlines())
    power_off(0)
    pump(2)
    power_on(0)
    ok = wait_for(lambda: "drone 2: its flight controller RESTARTED".lower() in log().lower(), 40)
    tail = "\n".join(log().splitlines()[n0:])
    line = [l for l in tail.splitlines() if "RESTARTED" in l]
    check("4. drone A switched off and on: restart warning for drone 2, 'did not ask'",
          ok and line and "did not ask" in line[0] and "Drone 2" in line[0], line[:1])
    check("4. the new ID survived the restart (still drone 2, no conflict)",
          ref[0].sysid == 2 and V(2).get("link_state") in ("ok", "stale")
          and "TWO flight" not in tail, (ref[0].sysid, V(2).get("link_state")))
    pump(8)
    power_off(0)
    pump(2)
    power_on(0)
    ok = wait_for(lambda: any(a for a in sw._alarm_keys if a[0] == "restart"), 40)
    tail = "\n".join(log().splitlines()[n0:])
    check("4. second restart: alarm 'restarted 2 times'",
          ok and "restarted 2 times" in sw.alarm_banner.text(), sw.alarm_banner.text()[:120])
    check("4. drone 1 got no restart warning",
          "Drone 1: its flight controller RESTARTED" not in tail)
    pump(3)
    check("4. drone 2 telemetry resumes after the restart (position updates)",
          wait_for(lambda: V(2).get("lat") is not None and V(2).get("hb_age", 9) < 3, 20))

    # 5 -----------------------------------------------------------------
    n0 = len(log().splitlines())
    eng._check_fault_text(1, "WDG: T-3 SL0 FL0 FT0 FA0 FTP0 FLR0 FICSR0 MM0 MC0 IE0 IEC0 TN:")
    eng._check_fault_text(1, "WDG: T-3 SL0 FL0 FT0 FA0 FTP0 FLR0 FICSR0 MM0 MC0 IE0 IEC0 TN:")
    pump(1.5)
    tail = "\n".join(log().splitlines()[n0:])
    check("5. a watchdog message is reported once as a software fault",
          tail.count("software fault") == 1, tail[-160:])

    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(log())
    sw._force_close = True
    bridge.running = False
    win.close()
    print(f"\nswarm set-id check: {sum(RESULTS)}/{len(RESULTS)} checks passed", flush=True)
    return len(RESULTS) - sum(RESULTS)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for i in list(PROCS):
            power_off(i)
    os._exit(rc)
