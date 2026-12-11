"""
mcast_link.py - a swarm link over multicast radios (DDL), without a relay.

Set-up this was written for (the team's mavlink_mcast_relay_multi.py did the
same job outside the GCS): each AIR radio (DDL) multicasts its flight
controller's MAVLink to a group, e.g. 224.0.0.1:1024, on the laptop's
Ethernet. The uplink goes back to each air radio by unicast, to its own IP
and the same port.

The team's bench (corrected 2026-12-08): the air units' destination is set
to the PC's own static Ethernet address, 192.168.1.6, port 1024 - they send
UNICAST straight to the PC (which is why Mission Planner's UDPCI on 1024
works), not to the group. Both arrive on this link: its socket is bound to
port 1024 on every adapter, so packets sent to the PC's IP come in as well
as packets sent to the group. The radios may still split a MAVLink message
over two UDP packets either way, so the per-radio parsers below matter for
both.

What this link does, in the GCS itself:
  * joins the multicast group on the chosen PC adapter (Mission Planner and
    plain UDP links cannot);
  * keeps a SEPARATE MAVLink parser for each radio (by source IP). A radio
    may split one MAVLink message over two UDP packets; with one shared
    parser, a packet from another drone landing in between would cut the
    message and garble both;
  * remembers which radio each system ID comes from, and sends a command
    addressed to one drone ONLY to that drone's radio. Anything with no
    target (the GCS heartbeat) goes to every radio;
  * "radios" may list the air radios' IPs. Data from any other address
    (the ground radio echoing, another network device) is then ignored.
    With no list, every address that sends MAVLink to the group counts.

It looks like a pymavlink connection to SwarmLink: .mav, .recv_match(),
.close(), .port, .portdead.

Connection string:  mcast:GROUP:PORT?iface=PC_IP&radios=IP1,IP2
"""

import collections
import ipaddress
import select
import socket
import struct
import time
import urllib.parse

from pymavlink import mavutil

MAV = mavutil.mavlink

MCAST_DEFAULT_GROUP = "224.0.0.1"
MCAST_DEFAULT_PORT = 1024
MCAST_DEFAULT_IFACE = "192.168.1.6"
# Empty: every radio that sends counts, and the log names each one's IP. (The
# relay script's 192.168.1.12 / .13 were not the bench's addresses.)
MCAST_DEFAULT_RADIOS = ()

# A message split over two packets arrives within milliseconds; after a gap
# this long, a half message left in a radio's parser is stale.
PARSER_STALE_S = 1.0


def _ipv4(text, what):
    try:
        return str(ipaddress.IPv4Address(text.strip()))
    except ValueError:
        raise ValueError(f"{what} '{text.strip()}' is not an IPv4 address") from None


def mcast_connection(group_port, iface, radios):
    """Check the operator's fields and build the link string.

    group_port: '224.0.0.1:1024'; iface: this PC's IP on the radio network
    (0.0.0.0 = the default adapter); radios: air radio IPs, comma or space
    separated, may be empty. Raises ValueError with a reason."""
    gp = (group_port or "").strip()
    if ":" not in gp:
        raise ValueError("enter the group as address:port, e.g. 224.0.0.1:1024")
    g, p = gp.rsplit(":", 1)
    group = _ipv4(g, "group")
    if not ipaddress.IPv4Address(group).is_multicast:
        raise ValueError(f"{group} is not a multicast group (224.0.0.0 - 239.255.255.255)")
    try:
        port = int(p)
    except ValueError:
        raise ValueError("the port must be a number") from None
    if not 1 <= port <= 65535:
        raise ValueError("the port must be between 1 and 65535")
    ifc = _ipv4(iface or "0.0.0.0", "PC IP")
    if ipaddress.IPv4Address(ifc).is_multicast:
        raise ValueError("PC IP must be this PC's own address, not a multicast group")
    rl = []
    for r in (radios or "").replace(";", ",").replace(" ", ",").split(","):
        if r.strip():
            ip = _ipv4(r, "air radio")
            if ipaddress.IPv4Address(ip).is_multicast or ip == "0.0.0.0":
                raise ValueError(f"air radio {ip}: enter the radio's own IP")
            if ip not in rl:
                rl.append(ip)
    q = urllib.parse.urlencode({"iface": ifc, "radios": ",".join(rl)}, safe=",")
    return f"mcast:{group}:{port}?{q}"


def parse_mcast(conn):
    """'mcast:G:P?iface=I&radios=a,b' -> (group, port, iface, [radios])."""
    body = conn[len("mcast:"):]
    addr, _, query = body.partition("?")
    group, port = addr.rsplit(":", 1)
    q = urllib.parse.parse_qs(query)
    iface = (q.get("iface") or ["0.0.0.0"])[0]
    radios = [r for r in (q.get("radios") or [""])[0].split(",") if r]
    return group, int(port), iface, radios


class MulticastLink:
    """A pymavlink-like connection over a multicast group (see module doc)."""

    def __init__(self, conn, source_system=255, note=None, sock=None):
        self.connection = conn
        self.group, self.port_no, self.iface, radios = parse_mcast(conn)
        self.radios = list(radios)              # fixed list, may be empty
        self.note = note or (lambda text: None)
        self.portdead = False
        if sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            # Windows lets two programs share a UDP port and then hands each
            # unicast packet to only ONE of them: with Mission Planner (UDPCI)
            # or the relay script still on port 1024 this link opened, joined
            # and received nothing. Take the port exclusively there, so that
            # case fails at once and says why.
            excl = getattr(socket, "SO_EXCLUSIVEADDRUSE", None)
            if excl is not None:
                sock.setsockopt(socket.SOL_SOCKET, excl, 1)
            else:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(("", self.port_no))
            except OSError as e:
                sock.close()
                raise OSError(f"UDP port {self.port_no} is already in use on this PC ({e}). Close "
                              f"Mission Planner (or disconnect its UDPCI link) and the relay script, "
                              f"then add the link again.") from None
            try:
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                                struct.pack("4s4s", socket.inet_aton(self.group),
                                            socket.inet_aton(self.iface)))
                self._join_error = None
            except OSError as e:
                # Not fatal: radios sending straight to this PC still arrive.
                self._join_error = (f"could not join multicast group {self.group} on {self.iface} "
                                    f"({e}); radios sending straight to this PC's IP are still "
                                    "received. Is PC IP this PC's address on the radio network?")
        else:
            self._join_error = None
        self.port = sock                         # SwarmLink / _harden_udp look here
        self.mav = MAV.MAVLink(self, srcSystem=source_system)
        self.mav.robust_parsing = True
        send = self.mav.send

        def send_noting_target(m, force_mavlink1=False):
            self._target = getattr(m, "target_system", 0) or 0
            send(m, force_mavlink1=force_mavlink1)
        self.mav.send = send_noting_target
        self._target = 0
        self._parsers = {}                       # radio ip -> (parser, last packet time)
        self._pending = collections.deque()
        self.learned = []                        # radios heard (when no fixed list)
        self.sys_radio = {}                      # system id -> radio ip
        self.radio_sids = {}                     # radio ip -> every system id ever heard from it
        self._ignored = set()
        self.bytes_in = self.bytes_out = 0
        if self._join_error:
            self.note(self._join_error)

    # --------------------------------------------------------------- send
    def peers(self):
        return list(self.radios) if self.radios else list(self.learned)

    def write(self, buf):
        """Called by pymavlink with one packed message."""
        ip = self.sys_radio.get(self._target) if self._target else None
        dests = [ip] if ip else self.peers()
        for d in dests:
            try:
                self.port.sendto(bytes(buf), (d, self.port_no))
                self.bytes_out += len(buf)
            except OSError:
                self.portdead = True

    # ------------------------------------------------------------ receive
    def on_datagram(self, data, ip, now=None):
        """One UDP packet from `ip`: parse it with that radio's own parser."""
        now = time.time() if now is None else now
        if ip == self.iface:
            return                              # this PC's own packet, looped back
        if self.radios and ip not in self.radios:
            if ip not in self._ignored:
                self._ignored.add(ip)
                self.note(f"multicast link: ignoring data from {ip} - not one of the air "
                          f"radios listed ({', '.join(self.radios)})")
            return
        parser, last = self._parsers.get(ip, (None, 0.0))
        if parser is None or now - last > PARSER_STALE_S:
            parser = MAV.MAVLink(None)
            parser.robust_parsing = True
        self._parsers[ip] = (parser, now)
        self.bytes_in += len(data)
        for m in parser.parse_buffer(bytes(data)) or []:
            if m.get_type() == "BAD_DATA":
                continue
            sid = m.get_srcSystem()
            if not self.radios and ip not in self.learned:
                self.learned.append(ip)
                self.note(f"multicast link: radio {ip} is sending MAVLink")
            self.radio_sids.setdefault(ip, set()).add(sid)
            old = self.sys_radio.get(sid)
            if old is None:
                self.note(f"multicast link: system ID {sid} comes from radio {ip}")
                self.sys_radio[sid] = ip
            elif old != ip and m.get_type() == "HEARTBEAT":
                # Commands follow the radio its heartbeat last came from.
                self.note(f"multicast link: system ID {sid} now heard from radio {ip} "
                          f"(was {old}). If both keep sending it, two drones share ID {sid}.")
                self.sys_radio[sid] = ip
            self._pending.append(m)

    def recv_match(self, blocking=True, timeout=None, **_):
        end = time.time() + (timeout or 0.0)
        while True:
            if self._pending:
                return self._pending.popleft()
            wait = max(0.0, end - time.time()) if blocking else 0.0
            r, _, _ = select.select([self.port], [], [], wait)
            if not r:
                return None
            data, addr = self.port.recvfrom(65535)
            self.on_datagram(data, addr[0])

    def close(self):
        try:
            self.port.close()
        except OSError:
            pass
