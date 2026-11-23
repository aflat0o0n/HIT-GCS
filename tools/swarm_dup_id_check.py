#!/usr/bin/env python
"""Two drones left on the same system ID, on ONE link: caught, never commanded.

Reproduces a real-hardware report: two drones on one ESP32 ground station,
both still on the default system ID 1. The Swarm window showed ONE card, and
'Arm drone 1' armed BOTH. Two ArduCopter SITL drones, both --sysid 1, joined
onto one UDP link (like the ESP32 ground station). A referee link per drone
(SERIAL1) checks what each really does.

  1. the Swarm window flags drone 1 ID CONFLICT within ~15 s and says why
     (two flight controllers, interleaved message counters, fix MAV_SYSID);
  2. Arm is refused (duplicate system ID); neither drone arms;
  3. removing the link clears the conflict flag (so the link can be re-added
     once the IDs are fixed);
  4. no false alarm: ONE drone alone on a link losing 10 % of its messages
     for 60 s is never flagged.

    QT_QPA_PLATFORM=offscreen python tools/swarm_dup_id_check.py
"""
import os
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
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_dup_id_check"))
os.makedirs(WORK, exist_ok=True)

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402
from swarm_ack_check import frames                              # noqa: E402

RESULTS, PROCS = [], []
T0 = time.time()


def note(m):
    print(f"[{time.time() - T0:6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


class Merge(threading.Thread):
    """Several SITL SERIAL2 ports onto one UDP stream, optional random loss."""
    daemon = True

    def __init__(self, tcp_ports, udp_port, loss=0.0):
        super().__init__()
        self.rng = random.Random(9)
        self.loss = loss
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
        self.running = True

    def run(self):
        while self.running:
            r, _, _ = select.select(self.tcp + [self.udp], [], [], 0.3)
            if not self.running:
                break
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        for t in self.tcp:
                            t.sendall(data)
                    else:
                        data = s.recv(65535)
                        if not data:
                            continue
                        fs, self.buf[s] = frames(self.buf[s] + data)
                        keep = b"".join(f for f in fs if self.rng.random() >= self.loss)
                        if keep:
                            self.udp.sendto(keep, self.gcs)
                except (BlockingIOError, ConnectionRefusedError, OSError):
                    pass
        for t in self.tcp:          # free the SITL port (it serves one client at a time)
            t.close()
        self.udp.close()


class Referee(threading.Thread):
    daemon = True

    def __init__(self, port):
        super().__init__()
        self.port, self.armed_ever = port, False

    def run(self):
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=200)
        m.wait_heartbeat(timeout=60)
        while True:
            x = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if x is not None and x.get_srcComponent() == 1 and x.type != 6 and x.base_mode & 128:
                self.armed_ever = True


def start(inst, home):
    d = os.path.join(WORK, f"sitl{inst}")
    os.makedirs(d, exist_ok=True)
    PROCS.append(subprocess.Popen(
        [SITL, "-w", f"-I{inst}", "--sysid", "1", "--model", "quad", "--home", home,
         "--defaults", PARM, "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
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
    start(0, "33.675,72.95,520,0")
    start(1, "33.675,72.95016,520,0")
    time.sleep(7)
    refs = [Referee(5761), Referee(5771)]
    for r in refs:
        r.start()
    app = QApplication(sys.argv)
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    QMessageBox.exec = lambda box: 0
    win = g.GroundControlStation()
    win.show()
    pump(2)
    win._switch_tab(4)
    sw = win._swarm_window
    pump(2)
    merge = Merge([5762, 5772], 14596)
    merge.start()
    sw.add_link("udpin:0.0.0.0:14596")
    V = lambda: sw._vehicle(1) or {}
    wait_for(lambda: V(), 30)
    t0 = time.time()
    ok = wait_for(lambda: V().get("link_state") == "conflict", 30)
    took = round(time.time() - t0, 1)
    log = sw.log.toPlainText()
    check("1. two FCs on system ID 1, one link: drone 1 flagged ID CONFLICT",
          ok and len(sw.snap["vehicles"]) == 1, f"after {took} s; cards {sorted(sw.cards)}")
    check("1. the log says two flight controllers share the ID, and how to fix it",
          "TWO flight controllers" in log and "MAV_SYSID" in log,
          [l for l in log.splitlines() if "TWO flight" in l][:1])
    pump(2)
    check("1. the card shows ID CONFLICT", sw.cards[1].state.text() == "ID CONFLICT", sw.cards[1].state.text())

    n = len(sw.log.toPlainText().splitlines())
    sw._select_all(True)
    sw.cards[1].check.setChecked(True)
    sw.group("arm")
    pump(8)
    tail = "\n".join(sw.log.toPlainText().splitlines()[n:])
    check("2. Arm is refused for the duplicate ID", "duplicate system ID" in tail, tail[-160:])
    check("2. neither drone armed", not refs[0].armed_ever and not refs[1].armed_ever,
          [r.armed_ever for r in refs])

    lid = sw.snap["links"][0]["id"]
    sw._remove_link(lid)
    merge.running = False
    pump(3)
    check("3. removing the link clears the conflict flag (re-add after fixing the IDs)",
          V().get("conflict") is False and V().get("link_state") != "conflict", V().get("link_state"))

    PROCS[1].terminate()
    pump(1)
    single = Merge([5762], 14597, loss=0.10)
    single.start()
    sw.add_link("udpin:0.0.0.0:14597")
    wait_for(lambda: V().get("link_state") == "ok", 30)
    pump(60)
    log = sw.log.toPlainText()
    check("4. one drone alone, 10 % loss, 60 s: never flagged",
          V().get("link_state") in ("ok", "stale") and log.count("TWO flight controllers") == 1,
          (V().get("link_state"), log.count("TWO flight controllers")))
    sw._force_close = True
    win.close()
    print(f"\nswarm dup-id check: {sum(RESULTS)}/{len(RESULTS)} checks passed", flush=True)
    return len(RESULTS) - sum(RESULTS)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for p in PROCS:
            p.terminate()
    os._exit(rc)
