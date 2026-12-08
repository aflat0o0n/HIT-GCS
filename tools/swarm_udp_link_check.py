#!/usr/bin/env python
"""Swarm window: UDP links with an IP address typed in (mesh / bridge).

  1. udp_connection(): listen / send link strings, and refusals with a reason
     (bad IP, 0.0.0.0 as a destination, port out of range);
  2. the link bar: "UDP listen" shows Listen IP 0.0.0.0 and port 14550,
     "UDP send to IP" shows 192.168.2.1 : 14550, each with its default in
     view; the "default ..." button puts the default back; a bad address is
     refused in the event log and opens nothing;
  3. end to end, no SITL: a simulated mesh node relaying two drones.
       send to IP 127.0.0.1:<port>  -> the GCS heartbeat reaches the node,
                                       the node answers, both drones appear;
       listen on 127.0.0.1:<port>   -> a node sending to this PC's address,
                                       its drone appears;
  4. a screenshot of the link bar at 1280 x 680 (the operator's window size).

    QT_QPA_PLATFORM=offscreen python tools/swarm_udp_link_check.py
"""
import os
import socket
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
OUT = os.path.abspath(os.environ.get("OUT_DIR", "swarm_udp_link_check"))
os.makedirs(OUT, exist_ok=True)
os.environ.setdefault("GCS_LOG_DIR", os.path.join(OUT, "logs"))

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QEventLoop, QTimer                     # noqa: E402
from PyQt6.QtWidgets import QApplication                        # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402
from swarm_window import udp_connection                         # noqa: E402

MAV = mavutil.mavlink
RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}", flush=True)


def pump(s):
    loop = QEventLoop()
    QTimer.singleShot(int(s * 1000), loop.quit)
    loop.exec()


def wait_for(cond, t):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        pump(0.2)
    return bool(cond())


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class MeshNode(threading.Thread):
    """A mesh node / bridge relaying copters. mode 'answer': waits on its
    port and answers whoever sends to it (the GCS in 'send to IP' mode).
    mode 'push': sends to a fixed address (the GCS in 'listen' mode)."""
    daemon = True

    def __init__(self, sysids, mode, port=None, dest=None):
        super().__init__()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port or 0))
        self.sock.settimeout(0.2)
        self.mode, self.dest = mode, dest
        self.gcs_heard = 0
        self.fcs = []
        for sid in sysids:
            buf = bytearray()
            mav = MAV.MAVLink(None, srcSystem=sid, srcComponent=1)
            mav.file = type("F", (), {"write": lambda _s, b, buf=buf: buf.extend(b)})()
            self.fcs.append((mav, buf))
        self.running = True

    def run(self):
        last = 0.0
        while self.running:
            try:
                data, addr = self.sock.recvfrom(2048)
                if data:
                    self.gcs_heard += 1
                    if self.mode == "answer":
                        self.dest = addr
            except socket.timeout:
                pass
            if self.dest and time.time() - last > 0.5:
                last = time.time()
                for mav, buf in self.fcs:
                    buf.clear()
                    mav.heartbeat_send(MAV.MAV_TYPE_QUADROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                       81, 0, MAV.MAV_STATE_STANDBY)
                    self.sock.sendto(bytes(buf), self.dest)

    def stop(self):
        self.running = False


def main():
    # 1. the link strings
    ok = [udp_connection("listen", "0.0.0.0", "14550") == "udpin:0.0.0.0:14550",
          udp_connection("listen", " 10.0.0.5 ", 14551) == "udpin:10.0.0.5:14551",
          udp_connection("send", "192.168.2.1", "14550") == "udpout:192.168.2.1:14550",
          udp_connection("send", "mesh-node.local", "14555") == "udpout:mesh-node.local:14555"]
    check("listen / send link strings", all(ok), ok)
    bad = {}
    for mode, host, port in (("listen", "192.168.1", "14550"), ("listen", "pc.local", "14550"),
                             ("send", "0.0.0.0", "14550"), ("send", "10.0.0.1:14550", "14550"),
                             ("send", "", "14550"), ("send", "10.0.0.1", "70000"),
                             ("send", "10.0.0.1", "abc"), ("send", "::1", "14550")):
        try:
            udp_connection(mode, host, port)
            bad[(mode, host, port)] = "accepted"
        except ValueError as e:
            bad[(mode, host, port)] = str(e)
    check("bad addresses and ports refused, each with a reason",
          all(v != "accepted" and v for v in bad.values()),
          "; ".join(f"{k[1] or '(empty)'}:{k[2]} -> {v[:50]}" for k, v in bad.items()))

    # 2. the link bar
    app = QApplication(sys.argv)
    w = g.GroundControlStation()
    w.show()
    w._switch_tab(4)
    sw = w._swarm_window
    sw.resize(1280, 680)
    pump(2.0)
    logged = []
    real_log = sw._log

    def spy(text, kind="info"):
        logged.append((kind, text))
        real_log(text, kind)
    sw._log = spy
    items = [sw.link_type.itemText(i) for i in range(sw.link_type.count())]
    check("link types: UDP listen, UDP send to IP, DDL radios, TCP, Serial",
          len(items) == 5 and items[0].startswith("UDP listen") and items[1].startswith("UDP send to IP")
          and items[2].startswith("DDL radios"), items)
    sw.link_type.setCurrentIndex(0)
    pump(0.2)
    p0, p1, p2 = sw._udp_pages
    check("UDP listen shows Listen IP 0.0.0.0, port 14550, and its default",
          (sw.udp_listen_ip.text(), sw.udp_port.text()) == ("0.0.0.0", "14550")
          and p0.default_btn.text() == "default 0.0.0.0 : 14550",
          (sw.udp_listen_ip.text(), sw.udp_port.text(), p0.default_btn.text()))
    check("UDP send to IP shows 192.168.2.1 : 14550 and its default",
          (sw.udp_dest_ip.text(), sw.udp_dest_port.text()) == ("192.168.2.1", "14550")
          and p1.default_btn.text() == "default 192.168.2.1 : 14550",
          p1.default_btn.text())
    sw.link_type.setCurrentIndex(1)
    sw.udp_dest_ip.setText("10.1.2.3")
    sw.udp_dest_port.setText("15000")
    p1.default_btn.click()
    check("'default' button puts the default address back",
          (sw.udp_dest_ip.text(), sw.udp_dest_port.text()) == ("192.168.2.1", "14550"))
    sw.udp_dest_ip.setText("0.0.0.0")
    n_links = len(sw.thread.engine.links)
    sw.add_link_from_fields()
    pump(0.5)
    err = [t for k, t in logged if k == "error"]
    check("sending to 0.0.0.0 refused in the log, nothing opened",
          err and "Link not added" in err[-1] and len(sw.thread.engine.links) == n_links,
          err[-1:] if err else "no log line")

    sw.link_type.setCurrentIndex(2)
    pump(0.2)
    check("DDL radios shows group 224.0.0.1:1024, PC IP 192.168.1.6, air radios empty ('all radios')",
          (sw.mc_group.text(), sw.mc_iface.text(), sw.mc_radios.text(), sw.mc_radios.placeholderText())
          == ("224.0.0.1:1024", "192.168.1.6", "", "all radios"),
          (sw.mc_group.text(), sw.mc_iface.text(), sw.mc_radios.text()))
    sw.mc_group.setText("192.168.1.5:1024")
    sw.mc_radios.setText("10.0.0.9")
    n_links = len(sw.thread.engine.links)
    sw.add_link_from_fields()
    pump(0.3)
    err = [t for k, t in logged if k == "error"]
    check("a group that is not multicast is refused in the log",
          err and "not a multicast group" in err[-1] and len(sw.thread.engine.links) == n_links,
          err[-1:])
    p2.default_btn.click()
    check("DDL radios 'default' button puts all three back",
          (sw.mc_group.text(), sw.mc_radios.text()) == ("224.0.0.1:1024", ""))
    pump(0.3)
    sw.grab().save(os.path.join(OUT, "swarm_mcast_page.png"))
    mc_ok = all(ed.visibleRegion().boundingRect().width() == ed.width()
                for ed in (sw.mc_group, sw.mc_iface, sw.mc_radios)) and sw.width() <= 1280
    check("at 1280 x 680 the multicast fields are fully visible", mc_ok, sw.width())

    # 4. screenshot of the bar (UDP send page shown)
    sw.link_type.setCurrentIndex(1)
    sw.udp_dest_ip.setText("192.168.2.1")
    pump(0.3)
    sw.grab().save(os.path.join(OUT, "swarm_udp_send_page.png"))
    sw.link_type.setCurrentIndex(0)
    pump(0.3)
    sw.grab().save(os.path.join(OUT, "swarm_udp_listen_page.png"))
    bar_ok = all(ed.visibleRegion().boundingRect().width() == ed.width()
                 for ed in (sw.udp_listen_ip, sw.udp_port))
    check("at 1280 x 680 the listen fields are fully visible", bar_ok)

    # 3. end to end
    eng = sw.thread.engine
    node = MeshNode([11, 12], "answer", port=free_port())
    node.start()
    sw.link_type.setCurrentIndex(1)
    sw.udp_dest_ip.setText("127.0.0.1")
    sw.udp_dest_port.setText(str(node.sock.getsockname()[1]))
    sw.add_link_from_fields()
    got = wait_for(lambda: {11, 12} <= set(eng.vehicles), 15)
    conns = [lk.connection for lk in eng.links.values()]
    check("send to IP: the GCS heartbeat reaches the node, and both relayed drones appear",
          got and node.gcs_heard > 0, f"links {conns}, drones {sorted(eng.vehicles)}, "
                                      f"node heard the GCS {node.gcs_heard} times")
    listen_port = free_port()
    sw.link_type.setCurrentIndex(0)
    sw.udp_listen_ip.setText("127.0.0.1")
    sw.udp_port.setText(str(listen_port))
    sw.add_link_from_fields()
    pump(1.0)
    push = MeshNode([13], "push", dest=("127.0.0.1", listen_port))
    push.start()
    got = wait_for(lambda: 13 in eng.vehicles, 15)
    check("listen on 127.0.0.1: a node sending to this address is heard, its drone appears",
          got, f"links {[lk.connection for lk in eng.links.values()]}, drones {sorted(eng.vehicles)}")
    wait_for(lambda: len(sw.snap["links"]) >= 2, 5)
    pump(1.0)
    sw.grab().save(os.path.join(OUT, "swarm_udp_two_links.png"))
    node.stop()
    push.stop()

    ok = sum(RESULTS)
    print(f"\n{ok}/{len(RESULTS)} passed  (screenshots in {OUT})")
    os._exit(0 if ok == len(RESULTS) else 1)


if __name__ == "__main__":
    main()
