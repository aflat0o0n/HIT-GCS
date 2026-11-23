#!/usr/bin/env python
"""Flight controller silent vs radio link lost: does the Swarm window tell?

Reproduces a real-hardware report: an ESP32 bridge on COM3 (ground ESP32
announcing itself as system 254 / component 68, air ESP32 as system 1 /
component 68). Drone 1 went LOST while the link still carried ~3 msg/s - the
two radios' heartbeats - so the flight controller had gone quiet, not the
radio link.

One ArduCopter SITL behind a relay that also injects those two radio
heartbeats (1 Hz each). Checks:
  1. the drone joins; the event log warns that a device uses system ID 254,
     the same as this GCS;
  2. Apply fail-safe is logged when sent, is accepted, and the drone stays
     LIVE for 15 s afterwards (it does not cause a link loss);
  3. the relay drops the flight controller's traffic but keeps the radio
     heartbeats: LOST, the alarm says the radio is still heard, the card
     says 'FC silent ... its radio heard';
  4. everything dropped: LOST, and no 'radio still heard' claim;
  5. a serial port nobody reads cannot block the GCS: writes time out.

    QT_QPA_PLATFORM=offscreen python tools/swarm_radio_diag_check.py
"""
import os
import pty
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
sys.path.insert(0, HERE)
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
SITL = os.environ.get("SITL", "/tmp/claude-0/sitl/arducopter")
PARM = os.environ.get("PARM", "/tmp/claude-0/sitl/copter.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_radio_diag_check"))
os.makedirs(WORK, exist_ok=True)
UDP = 14594

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402
from swarm_ack_check import frames                              # noqa: E402

RESULTS = []
T0 = time.time()


def note(m):
    print(f"[{time.time() - T0:6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


class BridgeRelay(threading.Thread):
    """SITL SERIAL2 <-> UDP, plus two ESP32-like radio heartbeats."""
    daemon = True

    def __init__(self, tcp_port, udp_port):
        super().__init__()
        self.tcp = socket.create_connection(("127.0.0.1", tcp_port), timeout=10)
        self.tcp.setblocking(False)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.udp.setblocking(False)
        self.gcs = ("127.0.0.1", udp_port)
        self.buf = b""
        self.drop_fc = False          # flight controller silent
        self.drop_all = False         # whole link gone
        self.radios = [mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=68),
                       mavutil.mavlink.MAVLink(None, srcSystem=254, srcComponent=68)]
        self.last_radio = 0

    def run(self):
        while True:
            now = time.time()
            if now - self.last_radio >= 1.0:
                self.last_radio = now
                if not self.drop_all:
                    for r in self.radios:
                        m = r.heartbeat_encode(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                               mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 4)
                        self.udp.sendto(m.pack(r), self.gcs)
            rd, _, _ = select.select([self.tcp, self.udp], [], [], 0.2)
            for s in rd:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        if not self.drop_all:
                            self.tcp.sendall(data)
                    else:
                        data = s.recv(65535)
                        if not data:
                            continue
                        fs, self.buf = frames(self.buf + data)
                        if self.drop_all or self.drop_fc:
                            continue
                        self.udp.sendto(b"".join(fs), self.gcs)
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
    d = os.path.join(WORK, "sitl")
    os.makedirs(d, exist_ok=True)
    proc = subprocess.Popen(
        [SITL, "-w", "-I0", "--sysid", "1", "--model", "quad", "--home", "33.675,72.95,520,0",
         "--defaults", PARM, "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT)
    try:
        time.sleep(5)
        app = QApplication(sys.argv)
        QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
        win = g.GroundControlStation()
        win.show()
        pump(2)
        win._switch_tab(4)
        sw = win._swarm_window
        pump(2)
        relay = BridgeRelay(5762, UDP)
        relay.start()
        sw.add_link(f"udpin:0.0.0.0:{UDP}")
        V = lambda: sw._vehicle(1) or {}
        ok = wait_for(lambda: V().get("link_state") == "ok", 40)
        wait_for(lambda: V().get("ekf_ok"), 60)
        log = sw.log.toPlainText()
        check("1. drone 1 joins (radios are listed, not taken for drones)",
              ok and [v["sysid"] for v in sw.snap["vehicles"]] == [1], [v["sysid"] for v in sw.snap["vehicles"]])
        check("1. warning: a device uses system ID 254, the same as this GCS",
              "uses system ID 254, the same as this GCS" in log)

        sw.apply_failsafe()
        okf = wait_for(lambda: "Fail-safe accepted" in sw.log.toPlainText(), 40)
        log = sw.log.toPlainText()
        check("2. Apply fail-safe is logged when sent, and accepted",
              "Apply fail-safe sent to drone 1" in log and okf,
              [l for l in log.splitlines() if "ail-safe" in l][-2:])
        pump(15)
        check("2. drone 1 stays LIVE for 15 s after Apply fail-safe",
              V().get("link_state") == "ok" and "LINK LOST" not in sw.log.toPlainText(), V().get("link_state"))

        relay.drop_fc = True
        lost = wait_for(lambda: V().get("link_state") == "lost", 15)
        pump(1.5)
        card = sw.cards[1].hbtext.text()
        alarm = [l for l in sw.log.toPlainText().splitlines() if "LINK LOST" in l]
        check("3. FC silent, radio heard: LOST with 'its radio is still heard' in the alarm",
              lost and alarm and "radio is still heard" in alarm[-1], alarm[-1:] if alarm else None)
        check("3. the card says the FC is silent and its radio is heard",
              card.startswith("FC silent") and "radio heard" in card, card)

        relay.drop_fc = False
        wait_for(lambda: V().get("link_state") == "ok", 15)
        pump(4)
        relay.drop_all = True
        lost = wait_for(lambda: V().get("link_state") == "lost", 15)
        pump(4)
        card = sw.cards[1].hbtext.text()
        banner = sw.alarm_banner.text()
        check("4. whole link gone: LOST, without claiming the radio is heard",
              lost and "radio is still heard" not in banner and card.startswith("heartbeat"), (banner, card))

        # 5. a serial port nobody reads must not block the GCS forever
        master_fd, slave_fd = pty.openpty()
        tty.setraw(slave_fd)
        eng = sw.thread.engine
        lid = eng.add_link(os.ttyname(slave_fd), 115200)
        lk = eng.links[lid]
        wt = getattr(lk.master.port, "write_timeout", None)
        # Fill the port until the OS buffer is full (nobody reads the other end).
        lk.master.port.write_timeout = 0.2
        try:
            while True:
                lk.master.port.write(b"x" * 4096)
        except Exception:
            pass
        lk.master.port.write_timeout = 1.0
        res = {}

        def one_send():
            t = time.time()
            try:
                lk.send(lambda mav: mav.heartbeat_send(6, 8, 0, 0, 4))
                res["r"] = "returned as if sent"
            except OSError as e:
                res["r"] = str(e)[:70]
            res["t"] = round(time.time() - t, 2)
        th = threading.Thread(target=one_send, daemon=True)
        th.start()
        th.join(10)
        check("5. a serial port nobody reads: a send fails within ~1 s instead of blocking",
              wt == 1.0 and not th.is_alive() and res.get("t", 99) < 2 and "not accepting data" in res.get("r", ""),
              {"write_timeout": wt, **res})
        sw._force_close = True
        win.close()
    finally:
        proc.terminate()
    print(f"\nswarm radio diag check: {sum(RESULTS)}/{len(RESULTS)} checks passed", flush=True)
    return len(RESULTS) - sum(RESULTS)


if __name__ == "__main__":
    rc = main()
    os._exit(rc)
