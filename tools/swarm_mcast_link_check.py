#!/usr/bin/env python
"""Swarm link over multicast radios (DDL), no relay script.

Set-up: each AIR radio multicasts its drone's MAVLink to a group (the team's
224.0.0.1:1024); the GCS answers each radio by unicast to its own IP. The
team used mavlink_mcast_relay_multi.py between the radios and Mission
Planner; GCS/mcast_link.py now does that inside the Swarm window.

No SITL, no GUI:
  1. link strings: mcast_connection() checks group / port / PC IP / radio IPs;
  2. two radios that split every MAVLink message over two UDP packets,
     interleaved: one parser per radio gives every message intact (one
     shared parser - what a plain UDP link does - garbles them);
  3. a half message left after a gap is dropped, not glued to new data;
  4. with a radio list, data from any other address (the ground radio
     echoing) is ignored, and said so once;
  5. sending: a command for drone 2 goes ONLY to drone 2's radio; the GCS
     heartbeat goes to every radio; with no list, to every radio heard;
  6. end to end on real sockets (multicast on the loopback adapter): two
     simulated air radios + an echoing ground radio, SwarmEngine joins the
     group, both drones appear on ONE link, no ID conflict, telemetry
     arrives, and Arm for drone 2 is ACCEPTED - received only by radio 2;
  7. the bench as configured (2026-12-08): the air units send UNICAST to
     the PC's own IP, radio list empty: both drones appear, each radio is
     named in the log, Arm goes only to its own radio;
  8. the port already held by another program: the link refuses to open
     and says to close Mission Planner / the relay.

    python tools/swarm_mcast_link_check.py
"""
import os
import random
import socket
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS"))
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_mcast_link_check"))
os.environ.setdefault("GCS_LOG_DIR", os.path.join(WORK, "logs"))

from pymavlink import mavutil                                   # noqa: E402

from mcast_link import MulticastLink, mcast_connection, parse_mcast   # noqa: E402

MAV = mavutil.mavlink
RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}", flush=True)


class Sink:
    def __init__(self):
        self.data = bytearray()

    def write(self, b):
        self.data.extend(b)


def fc(sysid):
    s = Sink()
    return MAV.MAVLink(s, srcSystem=sysid, srcComponent=1), s


def frames_of(sysid, n, seed):
    """n packed messages from one flight controller."""
    mav, sink = fc(sysid)
    rng = random.Random(seed)
    out = []
    for k in range(n):
        sink.data.clear()
        if k % 5 == 0:
            mav.heartbeat_send(MAV.MAV_TYPE_QUADROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, 81, 0, 3)
        else:
            mav.global_position_int_send(1000 * k, 336750000 + sysid, 729500000, 520000,
                                         rng.randint(0, 9999), 0, 0, 0, 9000)
        out.append(bytes(sink.data))
    return out


class FakeSock:
    def __init__(self):
        self.sent = []

    def sendto(self, data, addr):
        self.sent.append((addr[0], bytes(data)))

    def close(self):
        pass


def decode(data):
    p = MAV.MAVLink(None)
    return p.parse_buffer(data) or []


# --------------------------------------------------------- simulated radios
class AirRadio(threading.Thread):
    """An air DDL: multicasts its FC's MAVLink (every message split over two
    packets) from its own IP, and hands the FC whatever is unicast to it.
    The FC answers COMMAND_LONG with COMMAND_ACK ACCEPTED."""
    daemon = True

    def __init__(self, ip, sysid, group, port, iface, dest=None):
        super().__init__()
        self.ip, self.sysid, self.group, self.port = ip, sysid, group, port
        self.dest = dest or group           # the group, or the PC's own IP (unicast)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((ip, port))
        self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface))
        self.sock.settimeout(0.05)
        self.mav, self.sink = fc(sysid)
        self.parser = MAV.MAVLink(None)
        self.got = []                       # message types received from the GCS
        self.running = True
        self.armed = False

    def emit(self, fn):
        self.sink.data.clear()
        fn(self.mav)
        b = bytes(self.sink.data)
        cut = max(1, len(b) // 2)
        for part in (b[:cut], b[cut:]):
            self.sock.sendto(part, (self.dest, self.port))

    def run(self):
        t_hb = t_pos = 0.0
        while self.running:
            now = time.time()
            if now - t_hb >= 1.0:
                t_hb = now
                base = 81 | (MAV.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
                self.emit(lambda m: m.heartbeat_send(MAV.MAV_TYPE_QUADROTOR,
                                                     MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, base, 4, 3))
            if now - t_pos >= 0.25:
                t_pos = now
                ms = int(now * 1000) & 0x7FFFFFFF
                self.emit(lambda m: m.global_position_int_send(ms, 336750000 + self.sysid * 300,
                                                               729500000, 520000, 0, 0, 0, 0, 9000))
                self.emit(lambda m: m.sys_status_send(0, 0, 0, 500, 16000, 100, 80, 0, 0, 0, 0, 0, 0))
            try:
                data, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            for msg in self.parser.parse_buffer(data) or []:
                self.got.append(msg.get_type())
                if msg.get_type() == "COMMAND_LONG" and msg.target_system == self.sysid:
                    if msg.command == MAV.MAV_CMD_COMPONENT_ARM_DISARM:
                        self.armed = msg.param1 == 1
                    self.emit(lambda m, c=msg.command: m.command_ack_send(c, MAV.MAV_RESULT_ACCEPTED))

    def stop(self):
        self.running = False


class GroundEcho(threading.Thread):
    """A ground radio that also multicasts what it hears: data the GCS must
    ignore when the air radios are listed."""
    daemon = True

    def __init__(self, ip, group, port, iface):
        super().__init__()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((ip, port))
        self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface))
        self.group, self.port = group, port
        self.running = True

    def run(self):
        mav, sink = fc(1)
        while self.running:
            sink.data.clear()
            mav.heartbeat_send(MAV.MAV_TYPE_HEXAROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, 81, 0, 3)
            self.sock.sendto(bytes(sink.data), (self.group, self.port))
            time.sleep(0.5)


def main():
    # 1. link strings
    c = mcast_connection("224.0.0.1:1024", "192.168.1.6", "192.168.1.12, 192.168.1.13")
    ok = (c == "mcast:224.0.0.1:1024?iface=192.168.1.6&radios=192.168.1.12,192.168.1.13"
          and parse_mcast(c) == ("224.0.0.1", 1024, "192.168.1.6", ["192.168.1.12", "192.168.1.13"])
          and parse_mcast(mcast_connection("239.1.2.3:5000", "0.0.0.0", ""))[3] == [])
    check("multicast link string built and read back", ok, c)
    bad = {}
    for args in (("192.168.1.5:1024", "0.0.0.0", ""), ("224.0.0.1", "0.0.0.0", ""),
                 ("224.0.0.1:99999", "0.0.0.0", ""), ("224.0.0.1:1024", "192.168.1", ""),
                 ("224.0.0.1:1024", "0.0.0.0", "192.168.1.12, x"),
                 ("224.0.0.1:1024", "224.0.0.2", "")):
        try:
            mcast_connection(*args)
            bad[args] = "accepted"
        except ValueError as e:
            bad[args] = str(e)
    check("bad group / port / PC IP / radio refused, each with a reason",
          all(v != "accepted" for v in bad.values()), "; ".join(v[:45] for v in bad.values()))

    # 2. split messages, two radios interleaved
    conn = mcast_connection("224.0.0.1:1024", "0.0.0.0", "10.0.0.12,10.0.0.13")
    link = MulticastLink(conn, source_system=254, sock=FakeSock())
    fa, fb = frames_of(1, 40, 1), frames_of(2, 40, 2)
    stream = []
    for a, b in zip(fa, fb):
        ca, cb = len(a) // 2, len(b) // 2
        stream += [("10.0.0.12", a[:ca]), ("10.0.0.13", b[:cb]), ("10.0.0.12", a[ca:]),
                   ("10.0.0.13", b[cb:])]
    t = 1000.0
    for ip, d in stream:
        link.on_datagram(d, ip, now=t)
        t += 0.002
    got = []
    while link._pending:
        got.append(link._pending.popleft())
    by = {1: [m for m in got if m.get_srcSystem() == 1], 2: [m for m in got if m.get_srcSystem() == 2]}
    check("2 radios, every message split in two and interleaved: all 80 arrive intact",
          len(by[1]) == 40 and len(by[2]) == 40, f"drone 1: {len(by[1])}, drone 2: {len(by[2])}")
    shared = MAV.MAVLink(None)
    shared.robust_parsing = True
    good = 0
    for _, d in stream:
        good += sum(1 for m in shared.parse_buffer(d) or [] if m.get_type() != "BAD_DATA")
    check("... where one shared parser (a plain UDP link) loses them", good < 40, f"{good} of 80 survive")
    check("each drone's radio is known", link.sys_radio == {1: "10.0.0.12", 2: "10.0.0.13"}, link.sys_radio)

    # 3. stale half message
    m3 = frames_of(1, 3, 3)
    link.on_datagram(m3[1][:7], "10.0.0.12", now=t)          # half a message, then silence
    link.on_datagram(m3[2], "10.0.0.12", now=t + 2.0)
    got = []
    while link._pending:
        got.append(link._pending.popleft())
    check("a half message left by a 2 s gap is dropped; the next message is intact",
          len(got) == 1 and got[0].get_seq() == 2, [m.get_type() for m in got])

    # 4. not a listed radio
    notes = []
    link.note = notes.append
    for _ in range(3):
        link.on_datagram(fa[0], "10.0.0.1", now=t + 3)
    check("data from an unlisted address (ground radio) ignored, noted once",
          not link._pending and len(notes) == 1 and "10.0.0.1" in notes[0], notes)

    # 5. sending
    link.port.sent.clear()
    link.mav.command_long_send(2, 1, MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    to_cmd = [ip for ip, _ in link.port.sent]
    link.port.sent.clear()
    link.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 4)
    to_hb = sorted(ip for ip, _ in link.port.sent)
    check("a command for drone 2 goes only to drone 2's radio", to_cmd == ["10.0.0.13"], to_cmd)
    check("the GCS heartbeat goes to every radio", to_hb == ["10.0.0.12", "10.0.0.13"], to_hb)
    open_link = MulticastLink(mcast_connection("224.0.0.1:1024", "0.0.0.0", ""), sock=FakeSock())
    open_link.on_datagram(fa[0], "10.0.0.21", now=1.0)
    open_link.on_datagram(fb[0], "10.0.0.22", now=1.0)
    open_link.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 4)
    check("no radio list: every radio heard gets the heartbeat",
          sorted(ip for ip, _ in open_link.port.sent) == ["10.0.0.21", "10.0.0.22"], open_link.learned)

    # 6. end to end
    import swarm_engine
    group, iface = "239.255.42.7", "127.0.0.1"
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    # The radios first: on the loopback adapter a GCS packet to a radio
    # address nobody has bound yet would land on the GCS's own socket.
    radios = [AirRadio("127.0.0.2", 1, group, port, iface), AirRadio("127.0.0.3", 2, group, port, iface)]
    echo = GroundEcho("127.0.0.4", group, port, iface)
    for r in radios + [echo]:
        r.start()
    eng = swarm_engine.SwarmEngine()
    conn = mcast_connection(f"{group}:{port}", iface, "127.0.0.2, 127.0.0.3")
    lid = eng.add_link(conn)
    end = time.time() + 15
    while time.time() < end and not ({1, 2} <= set(eng.vehicles)
                                     and all(eng.vehicles[k].get("lat") for k in (1, 2))):
        time.sleep(0.2)
    vs = eng.vehicles
    check("both drones appear on ONE multicast link, with position",
          sorted(vs) == [1, 2] and all(vs[k]["link_id"] == lid and vs[k].get("lat") for k in (1, 2)),
          {k: (v["link_id"], v.get("lat")) for k, v in vs.items()})
    time.sleep(4)
    check("no ID conflict (the ground radio's echo is ignored)",
          not any(v["conflict"] for v in eng.vehicles.values()),
          [e["text"][:90] for e in eng.events if e["severity"] == "error"])
    hb_seen = ["HEARTBEAT" in r.got for r in radios]
    for r in radios:
        r.got.clear()
    res = eng.arm(2, True)
    time.sleep(0.5)
    r1 = [x for x in radios[0].got if x == "COMMAND_LONG"]
    r2 = [x for x in radios[1].got if x == "COMMAND_LONG"]
    check("Arm drone 2: ACCEPTED, and only radio 2 received the command",
          str(res.get("result", res)).upper().find("ACCEPT") >= 0 or res.get("ok"),
          f"result {res}, commands at radio 1: {len(r1)}, at radio 2: {len(r2)}")
    check("... radio 1 got no command; both radios get the GCS heartbeat",
          not r1 and r2 and all(hb_seen), f"heartbeat at radios: {hb_seen}")
    notes = [e["text"] for e in eng.events if "multicast link" in e["text"]]
    check("event log says which radio carries each drone, and that the echo is ignored",
          any("system ID 1 comes from radio 127.0.0.2" in n for n in notes)
          and any("ignoring data from 127.0.0.4" in n for n in notes)
          and not any("127.0.0.1" in n for n in notes), notes)
    tlog = eng.links[lid].tlog
    eng.shutdown()
    for r in radios + [echo]:
        r.running = False
    check("the link is recorded to a .tlog", tlog is not None and tlog.stat().st_size > 0,
          tlog.name if tlog else None)

    # 7. the bench as it really is: air units send straight to the PC's IP
    #    (unicast), the radio list left empty
    s2 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s2.bind(("127.0.0.1", 0))
    port2 = s2.getsockname()[1]
    s2.close()
    radios2 = [AirRadio("127.0.0.22", 4, group, port2, iface, dest=iface),
               AirRadio("127.0.0.23", 5, group, port2, iface, dest=iface)]
    for r in radios2:
        r.start()
    eng2 = swarm_engine.SwarmEngine()
    lid2 = eng2.add_link(mcast_connection(f"{group}:{port2}", iface, ""))
    end = time.time() + 15
    while time.time() < end and not ({4, 5} <= set(eng2.vehicles)
                                     and all(eng2.vehicles[k].get("lat") for k in (4, 5))):
        time.sleep(0.2)
    check("air units sending straight to the PC (unicast), no radio list: both drones appear",
          sorted(eng2.vehicles) == [4, 5] and all(eng2.vehicles[k]["link_id"] == lid2 for k in (4, 5)),
          sorted(eng2.vehicles))
    notes2 = [e["text"] for e in eng2.events if "multicast link" in e["text"]]
    check("... the log names each radio it found",
          any("radio 127.0.0.22 is sending" in n for n in notes2)
          and any("system ID 5 comes from radio 127.0.0.23" in n for n in notes2), notes2)
    for r in radios2:
        r.got.clear()
    res2 = eng2.arm(5, True)
    time.sleep(0.5)
    check("... Arm drone 5 ACCEPTED, sent only to its own radio",
          res2.get("result") == "ACCEPTED" and "COMMAND_LONG" not in radios2[0].got
          and "COMMAND_LONG" in radios2[1].got, res2)
    eng2.shutdown()
    for r in radios2:
        r.running = False

    # 8. the port already taken by another program (Mission Planner, the relay)
    blocker = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    blocker.bind(("", 0))                    # like Mission Planner holding the port
    port3 = blocker.getsockname()[1]
    try:
        MulticastLink(mcast_connection(f"{group}:{port3}", iface, ""))
        msg = "opened"
    except OSError as e:
        msg = str(e)
    blocker.close()
    check("port already in use: the link refuses to open and says to close Mission Planner / relay",
          "already in use" in msg and "Mission Planner" in msg, msg[:120])

    ok = sum(RESULTS)
    print(f"\n{ok}/{len(RESULTS)} passed")
    return 0 if ok == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
