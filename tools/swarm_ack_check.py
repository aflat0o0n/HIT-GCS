#!/usr/bin/env python
"""Check how the Swarm engine handles lost commands and lost replies.

One ArduCopter SITL drone behind a relay that can drop chosen MAVLink
messages: COMMAND_LONG on the way to the drone, COMMAND_ACK on the way back.
This is what a weak radio (ESP-NOW near the edge of range) does at random;
here it is done on purpose so every case is tested.

  A. normal command               -> accepted, sent once
  B. first reply lost             -> sent again, accepted (sent twice)
  C. every reply lost (mode)      -> CONFIRMED from the drone's heartbeat
  D. first command lost           -> sent again, accepted
  E. drone refuses (arm in RTL)   -> refused, with the drone's own reason
  F. every reply lost (takeoff)   -> CONFIRMED because the drone climbs
  G. every command lost           -> FAILED, because the drone's state shows
                                     the command did not happen
  H. RTL, every command lost       -> keeps trying (8 tries, ~12 s), then FAILED
  I. RTL, first 3 commands lost    -> keeps trying, accepted on the 4th: an
                                     emergency RTL / RTL ALL is not given up
                                     after two tries

    SITL=/path/to/arducopter PARM=/path/to/copter.parm python tools/swarm_ack_check.py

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
sys.path.insert(0, os.path.join(ROOT, "GCS"))
SITL = os.environ.get("SITL", "/tmp/claude-0/sitl/arducopter")
PARM = os.environ.get("PARM", "/tmp/claude-0/sitl/copter.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_ack_check"))
os.makedirs(WORK, exist_ok=True)
UDP_PORT = 14571
COMMAND_LONG, COMMAND_ACK = 76, 77

from swarm_engine import SwarmEngine                          # noqa: E402

RESULTS = []
T0 = time.time()


def note(m):
    print(f"[{time.time() - T0:6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


def frames(buf):
    """Split whole MAVLink frames off the front of buf; returns (frames, rest)."""
    out = []
    while True:
        i = 0
        while i < len(buf) and buf[i] not in (0xFD, 0xFE):
            i += 1
        buf = buf[i:]
        if len(buf) < 3:
            return out, buf
        total = buf[1] + 8 if buf[0] == 0xFE else buf[1] + 12 + (13 if buf[2] & 1 else 0)
        if len(buf) < total:
            return out, buf
        out.append(bytes(buf[:total]))
        buf = buf[total:]


def msgid(f):
    return f[5] if f[0] == 0xFE else f[7] | (f[8] << 8) | (f[9] << 16)


class DropRelay(threading.Thread):
    """SITL SERIAL2 (TCP) <-> engine (UDP), dropping chosen messages.
    drop_up[id] / drop_down[id] = how many of that message to drop next."""
    daemon = True

    def __init__(self, tcp_port, udp_port):
        super().__init__()
        self.tcp = socket.create_connection(("127.0.0.1", tcp_port), timeout=10)
        self.tcp.setblocking(False)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.udp.setblocking(False)
        self.gcs = ("127.0.0.1", udp_port)
        self.drop_up, self.drop_down = {}, {}
        self.dropped = {"up": 0, "down": 0}
        self.buf = b""

    def _keep(self, f, rules, way):
        n = rules.get(msgid(f), 0)
        if n > 0:
            rules[msgid(f)] = n - 1
            self.dropped[way] += 1
            return False
        return True

    def run(self):
        while True:
            r, _, _ = select.select([self.tcp, self.udp], [], [], 0.5)
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        fs, _ = frames(data)
                        keep = b"".join(f for f in fs if self._keep(f, self.drop_down, "down"))
                        if keep:
                            self.tcp.sendall(keep)
                    else:
                        data = s.recv(65535)
                        if not data:
                            continue
                        fs, self.buf = frames(self.buf + data)
                        keep = b"".join(f for f in fs if self._keep(f, self.drop_up, "up"))
                        if keep:
                            self.udp.sendto(keep, self.gcs)
                except (BlockingIOError, ConnectionRefusedError):
                    pass


def wait(cond, t, step=0.2):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return bool(cond())


def main():
    proc = subprocess.Popen(
        [SITL, "-w", "-I0", "--sysid", "1", "--model", "quad",
         "--home", "33.675,72.95,520,0", "--defaults", PARM,
         "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
        cwd=WORK, stdout=open(os.path.join(WORK, "sitl.log"), "w"), stderr=subprocess.STDOUT)
    try:
        time.sleep(4)
        eng = SwarmEngine()
        eng.add_link(f"udpin:127.0.0.1:{UDP_PORT}")
        relay = DropRelay(5762, UDP_PORT)
        relay.start()
        if not wait(lambda: 1 in eng.vehicles, 30):
            check("drone joins", False)
            return 1

        def st():
            return eng._state(1)

        wait(lambda: (st().get("sats") or 0) > 6 and st().get("ekf_ok"), 60)
        time.sleep(8)
        # E: ask it to arm in a mode it cannot arm in (RTL / LAND / BRAKE):
        # the drone refuses and sends its reason as a STATUSTEXT.
        refusal = None
        for m in ("RTL", "LAND", "BRAKE"):
            if not eng.set_mode(1, m)["accepted"]:
                continue
            r = eng.arm(1, True)
            if not r["accepted"]:
                refusal = dict(r, mode=m)
                break
            eng.arm(1, False)
        check("E. a refusal carries the drone's own reason",
              refusal is not None and refusal["result"] in ("FAILED", "DENIED", "TEMPORARILY_REJECTED")
              and refusal.get("reason"), refusal)

        r = eng.set_mode(1, "STABILIZE")
        check("A. normal command: accepted, sent once",
              r["accepted"] and r["result"] == "ACCEPTED" and r["sends"] == 1, r)

        relay.drop_up[COMMAND_ACK] = 1
        r = eng.set_mode(1, "GUIDED")
        check("B. first reply lost: sent again and accepted",
              r["accepted"] and r["result"] == "ACCEPTED" and r["sends"] == 2, r)

        relay.drop_up[COMMAND_ACK] = 99
        r = eng.set_mode(1, "STABILIZE")
        relay.drop_up[COMMAND_ACK] = 0
        check("C. every reply lost: confirmed from the drone's heartbeat (not FAILED)",
              r["accepted"] and r.get("confirmed") and st().get("mode") == "STABILIZE", r)

        relay.drop_down[COMMAND_LONG] = 1
        r = eng.set_mode(1, "GUIDED")
        check("D. first command lost: sent again and accepted",
              r["accepted"] and r["sends"] == 2 and st().get("mode") == "GUIDED", r)

        armed = None
        for _ in range(10):
            r = eng.arm(1, True)
            if r["accepted"]:
                armed = r
                break
            time.sleep(2)
        wait(lambda: st().get("armed"), 5)
        relay.drop_up[COMMAND_ACK] = 99
        r = eng.takeoff(1, 15)
        relay.drop_up[COMMAND_ACK] = 0
        check("F. takeoff with every reply lost: confirmed because the drone climbs",
              armed and r["accepted"] and r.get("confirmed"), r)
        wait(lambda: (st().get("alt_rel") or 0) > 12, 30)

        relay.drop_down[COMMAND_LONG] = 99
        r = eng.set_mode(1, "BRAKE")
        relay.drop_down[COMMAND_LONG] = 0
        check("G. every command lost: FAILED, and the drone really did not change mode",
              not r["accepted"] and r["result"] == "TIMEOUT_NO_ACK" and r["sends"] == 2
              and st().get("mode") == "GUIDED", r)

        relay.drop_down[COMMAND_LONG] = 99
        t = time.time()
        r = eng.action(1, "rtl")
        took = round(time.time() - t, 1)
        relay.drop_down[COMMAND_LONG] = 0
        check("H. RTL with every command lost: tried 8 times (~12 s), then FAILED; the drone did not move",
              not r["accepted"] and r["sends"] == 8 and st().get("mode") == "GUIDED" and took < 20,
              (r, f"{took} s"))
        relay.drop_down[COMMAND_LONG] = 3
        r = eng.action(1, "rtl")
        relay.drop_down[COMMAND_LONG] = 0
        wait(lambda: st().get("mode") == "RTL", 5)
        check("I. RTL with the first 3 commands lost: kept trying, accepted on the 4th, drone in RTL",
              r["accepted"] and r["sends"] == 4 and st().get("mode") == "RTL", r)

        r = eng.set_mode(1, "LAND")
        wait(lambda: st().get("armed") is False, 60)
        check("landed and disarmed", r["accepted"] and st().get("armed") is False, r)
        note(f"relay dropped {relay.dropped}")
        eng.shutdown()
    finally:
        proc.terminate()
    failed = [n for n, ok in RESULTS if not ok]
    print(f"\nswarm ack check: {len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed", flush=True)
    return len(failed)


if __name__ == "__main__":
    sys.exit(main())
