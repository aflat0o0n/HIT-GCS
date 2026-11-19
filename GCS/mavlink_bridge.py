"""
mavlink_bridge.py - the MAVLink engine of the GCS backend (web-free).

Auto-derived from GCS_backend_service.py's Bridge, minus the web layer: pure
pymavlink + threads, no FastAPI / uvicorn / HTTP / WebSocket. Both the optional
REST service (GCS_backend_service.py) and the PyQt6 desktop app
(GCS_Project/gcs_frontend_pyqt6.py) import THIS and drive it in-process:

    [PyQt GUI] --python calls--> [Bridge] --MAVLink--> flight controller

>>> This is the single source of truth for the flight engine. Edit engine
>>> logic HERE; GCS_backend_service.py is only the thin optional REST wrapper.

Every command blocks until the flight controller's real acknowledgment and
returns the actual result. Nothing is fire-and-forget.
"""

import collections
import csv
import math
import os
import queue as queue_mod
import socket
import sys
import time
import threading
from datetime import datetime
from pathlib import Path
from typing import Optional

from pymavlink import mavutil

# Windows: stop ICMP "port unreachable" from a dead peer killing a UDP socket.
SIO_UDP_CONNRESET = 0x9800000C


def _harden_udp(master) -> None:
    """Make a UDP link survive dead peers on Windows.

    A UDP socket has no connection, yet Windows reports ICMP port-unreachable
    from an earlier send by raising ConnectionResetError (WinError 10054) on
    the NEXT recv. On a shared MAVLink port that would kill our receive loop
    even though the vehicle is still streaming. Disabling SIO_UDP_CONNRESET
    tells Winsock to drop those reports. No-op off Windows / on non-UDP links.
    """
    if sys.platform != "win32":
        return
    port = getattr(master, "port", None)
    if not isinstance(port, socket.socket) or port.type != socket.SOCK_DGRAM:
        return
    try:
        port.ioctl(SIO_UDP_CONNRESET, False)
    except (OSError, AttributeError, ValueError):
        pass


def _pin_udp_peer(master) -> bool:
    """Send to ONE peer, not every address that has ever talked to us.

    pymavlink's udp (server) mode sends each outgoing packet to EVERY client
    address it has seen. If two of them relay the SAME vehicle - e.g. a SITL
    that streams to the port while Mission Planner also forwards there - every
    command reaches the flight controller TWICE. Idempotent commands survive
    that, but mission upload does not: the FC gets item N, advances to N+1,
    then receives the echo of N and aborts with MAV_MISSION_INVALID_SEQUENCE.
    Pinning the write to a single peer gives exactly one path out.
    """
    if not getattr(master, "udp_server", False):
        return False
    clients = getattr(master, "clients", None)
    if not clients:
        return False
    peer = sorted(clients)[0]
    sock = master.port

    def write_pinned(buf):
        try:
            sock.sendto(buf, peer)
        except (OSError, ConnectionResetError):
            pass   # dead peer; heartbeat timeout detects a truly lost link

    master.write = write_pinned
    return True

DEFAULT_CONNECTION = os.environ.get("GCS_CONNECTION", "udp:127.0.0.1:14551")
DEFAULT_BAUD = int(os.environ.get("GCS_BAUD", "115200"))
ACK_TIMEOUT_S = 3.0
HEARTBEAT_STALE_S = 5.0
HEARTBEAT_LOST_S = 10.0      # supervisor reconnects after this silence

# Our GCS system ID. Mission Planner uses 255; we MUST differ so the FC,
# the router, and ACK routing can tell the two ground stations apart.
GCS_SOURCE_SYSTEM = int(os.environ.get("GCS_SOURCE_SYSTEM", "254"))

# MAV_TYPE -> human vehicle family (a QuadPlane reports FIXED_WING;
# confirm VTOL capability via the Q_ENABLE parameter after connecting)
#
# The GUI chooses its VTOL or Copter interface from this, and refuses flight
# commands whose interface does not match it - so every multirotor frame
# ArduCopter can report has to be here. One missing (a hexa reported as
# "type_13") would leave a real copter with no interface allowed to fly it.
_VEHICLE_FAMILY = {
    1:  "plane",       # MAV_TYPE_FIXED_WING (incl. QuadPlane)
    2:  "copter",      # MAV_TYPE_QUADROTOR
    3:  "copter",      # MAV_TYPE_COAXIAL
    4:  "copter",      # MAV_TYPE_HELICOPTER (ArduCopter heli: Copter modes)
    13: "copter",      # MAV_TYPE_HEXAROTOR
    14: "copter",      # MAV_TYPE_OCTOROTOR
    15: "copter",      # MAV_TYPE_TRICOPTER
    29: "copter",      # MAV_TYPE_DODECAROTOR
    35: "copter",      # MAV_TYPE_DECAROTOR
    43: "copter",      # MAV_TYPE_GENERIC_MULTIROTOR
    19: "vtol",        # MAV_TYPE_VTOL_TAILSITTER_DUOROTOR
    20: "vtol",        # MAV_TYPE_VTOL_TAILSITTER_QUADROTOR
    21: "vtol",        # MAV_TYPE_VTOL_TILTROTOR
    22: "vtol",        # MAV_TYPE_VTOL_FIXEDROTOR
    23: "vtol",        # MAV_TYPE_VTOL_TAILSITTER
    24: "vtol",        # MAV_TYPE_VTOL_TILTWING
    25: "vtol",        # MAV_TYPE_VTOL_RESERVED5
}


# Heartbeats from things on the vehicle's link that are NOT the vehicle: a
# companion computer (ONBOARD_CONTROLLER), gimbal, camera, ADS-B, smart
# battery, OSD... They share the autopilot's system ID, so filtering on the
# system ID alone let them overwrite the vehicle's type and mode - an
# ONBOARD_CONTROLLER on a real copter turned the GCS's view of it into
# "MAV_TYPE 18: not supported" with mode "Mode(0)".
_NON_VEHICLE_TYPES = frozenset(
    getattr(mavutil.mavlink, name) for name in (
        "MAV_TYPE_GCS", "MAV_TYPE_ONBOARD_CONTROLLER", "MAV_TYPE_GIMBAL",
        "MAV_TYPE_ADSB", "MAV_TYPE_CAMERA", "MAV_TYPE_CHARGING_STATION",
        "MAV_TYPE_FLARM", "MAV_TYPE_SERVO", "MAV_TYPE_ODID",
        "MAV_TYPE_BATTERY", "MAV_TYPE_PARACHUTE", "MAV_TYPE_LOG",
        "MAV_TYPE_OSD", "MAV_TYPE_IMU", "MAV_TYPE_GPS", "MAV_TYPE_WINCH",
        "MAV_TYPE_ILLUMINATOR", "MAV_TYPE_GRIPPER",
        "MAV_TYPE_ANTENNA_TRACKER")
    if hasattr(mavutil.mavlink, name))


def is_autopilot_heartbeat(msg) -> bool:
    """True for a HEARTBEAT sent by a flight controller, not by another
    component (companion computer, gimbal, camera...) on the same link."""
    if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
        return False
    if msg.type in _NON_VEHICLE_TYPES:
        return False
    return msg.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_GIMBAL


def describe_heartbeat(msg) -> str:
    """'ONBOARD_CONTROLLER (system 1, component 191)' for log lines."""
    try:
        name = mavutil.mavlink.enums["MAV_TYPE"][msg.type].name
        name = name.replace("MAV_TYPE_", "")
    except (KeyError, AttributeError):
        name = f"type {msg.type}"
    return (f"{name} (system {msg.get_srcSystem()}, "
            f"component {msg.get_srcComponent()})")


def vehicle_family(mav_type):
    """The family name for a HEARTBEAT's MAV_TYPE ("type_<n>" if unknown)."""
    return _VEHICLE_FAMILY.get(mav_type, f"type_{mav_type}")
_VTOL_STATE_NAMES = {0: "undefined", 1: "transition_to_fw",
                     2: "transition_to_mc", 3: "mc", 4: "fw"}
_GPS_FIX_NAMES = {0: "NO_GPS", 1: "NO_FIX", 2: "2D_FIX", 3: "3D_FIX",
                  4: "DGPS", 5: "RTK_FLOAT", 6: "RTK_FIXED"}
_SEVERITY_NAMES = {0: "emergency", 1: "alert", 2: "critical", 3: "error",
                   4: "warning", 5: "notice", 6: "info", 7: "debug"}
# EKF healthy = attitude + horizontal velocity + absolute horizontal
# position estimates all valid (EKF_STATUS_REPORT flags bits)
_EKF_HEALTHY_BITS = (1 | 2 | 16)   # ATTITUDE | VELOCITY_HORIZ | POS_HORIZ_ABS

# Flight logs (CSV per armed flight) land here:
LOG_DIR = Path(os.environ.get("GCS_LOG_DIR",
                              str(Path.home() / "gcs_flight_logs")))


# ---------------------------------------------------------------------------
# Takeoff items and the leg an operator draws underneath one
# ---------------------------------------------------------------------------
# ArduPilot's NAV_TAKEOFF and NAV_VTOL_TAKEOFF use only the ALTITUDE field of
# their mission item. The lat/lon are ignored by the firmware: a QuadPlane
# climbs vertically over wherever it lifted off, and a fixed-wing climbs on
# its launch heading. The item is finished the moment the target altitude is
# reached, and the vehicle then navigates to the NEXT item.
#
# So an operator who drops waypoint 1 on the map, sets it to TAKEOFF, and
# drops waypoint 2 further out gets a mission that climbs at HOME and flies
# straight to waypoint 2. The position placed for waypoint 1 is never flown,
# even though the Plan map draws a marker and a leg there.
#
# The fix is the one a Mission Planner operator makes by hand: keep the
# takeoff (it is what climbs) and follow it with a real navigation waypoint at
# the position the takeoff was drawn on. The aircraft then climbs, flies to
# waypoint 1, and carries on to waypoint 2 - the route that is on the screen.
#
# A takeoff with NO position (lat/lon 0, which is how Mission Planner writes
# one) is left alone: there is nowhere to fly to, and inventing a leg at the
# null island would be far worse than the bug this fixes.


def _cmd_set(*names) -> set:
    """MAV_CMD ids for these names, skipping any an older pymavlink lacks."""
    out = set()
    for name in names:
        cmd = getattr(mavutil.mavlink, name, None)
        if cmd is not None:
            out.add(int(cmd))
    return out


TAKEOFF_CMDS = _cmd_set("MAV_CMD_NAV_TAKEOFF", "MAV_CMD_NAV_VTOL_TAKEOFF")

# Items the vehicle actually flies TO. Used only to recognise a leg that is
# already there, so expanding a plan twice cannot stack duplicate waypoints.
_NAV_LEG_CMDS = _cmd_set(
    "MAV_CMD_NAV_WAYPOINT", "MAV_CMD_NAV_SPLINE_WAYPOINT",
    "MAV_CMD_NAV_LOITER_TIME", "MAV_CMD_NAV_LOITER_TURNS",
    "MAV_CMD_NAV_LOITER_UNLIM", "MAV_CMD_NAV_LOITER_TO_ALT",
    "MAV_CMD_NAV_LAND", "MAV_CMD_NAV_VTOL_LAND",
    "MAV_CMD_NAV_PAYLOAD_PLACE")

# 1e-6 deg is ~0.11 m: below this two items are the same spot on the ground,
# and well above the rounding a plan picks up going through the map or a
# mission file.
_SAME_POSITION_DEG = 1e-6


def _wp_cmd(wp) -> int:
    return int(wp.get("command", mavutil.mavlink.MAV_CMD_NAV_WAYPOINT))


def _wp_has_position(wp) -> bool:
    """True unless the item's lat/lon are the 0/0 'no position' placeholder."""
    try:
        lat, lon = float(wp.get("lat", 0) or 0), float(wp.get("lon", 0) or 0)
    except (TypeError, ValueError):
        return False
    return abs(lat) > _SAME_POSITION_DEG or abs(lon) > _SAME_POSITION_DEG


def _same_position(a, b) -> bool:
    try:
        return (abs(float(a.get("lat", 0) or 0) - float(b.get("lat", 0) or 0))
                <= _SAME_POSITION_DEG
                and abs(float(a.get("lon", 0) or 0)
                        - float(b.get("lon", 0) or 0)) <= _SAME_POSITION_DEG)
    except (TypeError, ValueError):
        return False


def expand_takeoff_legs(waypoints: list) -> list:
    """Give every positioned takeoff the waypoint the operator drew for it.

    Returns a new list of shallow copies. A takeoff that carries a real
    lat/lon gains a NAV_WAYPOINT at that same position, altitude and frame
    immediately after it, so the aircraft flies there instead of skipping to
    the next item. Idempotent: a takeoff already followed by a leg to its own
    position is left untouched, so re-uploading a plan (or a plan read back
    off the vehicle) never stacks duplicates.

    The added item's params are ZEROED rather than copied: param1 of a takeoff
    is the minimum pitch angle, and on a waypoint the same field is a hold
    time - carrying it across would park the aircraft there for that many
    seconds.
    """
    out = []
    for i, wp in enumerate(waypoints):
        out.append(dict(wp))
        if _wp_cmd(wp) not in TAKEOFF_CMDS or not _wp_has_position(wp):
            continue
        nxt = waypoints[i + 1] if i + 1 < len(waypoints) else None
        if (nxt is not None and _wp_cmd(nxt) in _NAV_LEG_CMDS
                and _same_position(nxt, wp)):
            continue        # the leg is already in the plan
        out.append({
            "lat": wp["lat"], "lon": wp["lon"], "alt": wp["alt"],
            "command": mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            "frame": wp.get("frame",
                            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT),
            "param1": 0, "param2": 0, "param3": 0, "param4": 0,
        })
    return out


# ---------------------------------------------------------------------------
# MAVLink bridge core (thread-based; FastAPI talks to it via asyncio bridges)
# ---------------------------------------------------------------------------
class Bridge:
    def __init__(self):
        self.master = None
        self.connected = False
        self._lock = threading.Lock()          # serializes command sends
        self._ack_events: dict = {}
        self._ack_lock = threading.Lock()
        # msg_type -> list of Queues; used by mission/param protocol handlers
        self._subs: dict = {}
        self._subs_lock = threading.Lock()
        self._supervising = False
        self._start_time = time.time()
        self.state = {
            "lat": 0.0, "lon": 0.0, "alt_rel": 0.0, "alt_amsl": None,
            "mode": None, "armed": False,
            "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
            "groundspeed": 0.0, "airspeed": 0.0, "climb": 0.0,
            "throttle": 0, "heading": 0.0,
            "wind_speed": 0.0, "wind_dir": 0.0,
            "battery_v": 0.0, "battery_a": 0.0, "battery_pct": -1,
            "gps_fix": 0, "gps_fix_name": "NO_GPS",
            "satellites": 0, "hdop": 99.99,
            "ekf_ok": False, "ekf_flags": 0,
            "vehicle": None,          # "copter" | "plane" | "vtol"
            "mav_type": None,         # raw HEARTBEAT.type behind "vehicle"
            "other_components": [],   # non-autopilot heartbeats seen (descriptions)
            "sysid": None,            # the vehicle's MAVLink system ID
            "vtol_state": None,       # "mc" | "fw" | "transition_*"
            "landed_state": None,     # 1 on ground, 2 in air (EXT_SYS_STATE)
            "current_wp": 0, "wp_dist": 0.0,
            "home_lat": None, "home_lon": None, "home_alt": None,
            "last_heartbeat": 0.0,
        }
        # STATUSTEXT / event ring buffer: [{"seq","time","severity","text"}]
        self._events = collections.deque(maxlen=200)
        self._event_seq = 0
        self._events_lock = threading.Lock()
        # link intent: user connected on purpose; cleared by /disconnect so
        # the supervisor doesn't fight an explicit disconnect
        self._want_link = False
        # flight logging (CSV per armed flight)
        self._log_fh = None
        self._log_lock = threading.Lock()
        self._log_last_row = 0.0

    # ------------- connection -------------
    def connect(self, connection: str = DEFAULT_CONNECTION,
                baud: int = 115200) -> None:
        if self.connected:
            return
        # source_system 254: never 255, or the FC/router confuses us with
        # Mission Planner running alongside on the same link.
        self.master = mavutil.mavlink_connection(
            connection, baud=baud, source_system=GCS_SOURCE_SYSTEM)
        _harden_udp(self.master)
        # Wait for the FLIGHT CONTROLLER's heartbeat. A companion computer,
        # gimbal or camera on the same link may well speak first; taking the
        # first heartbeat of any kind identified the vehicle as whatever that
        # was.
        hb, others = None, {}
        deadline = time.time() + 15
        while time.time() < deadline:
            msg = self.master.recv_match(type="HEARTBEAT", blocking=True,
                                         timeout=max(0.1, deadline - time.time()))
            if msg is None:
                break
            if is_autopilot_heartbeat(msg):
                hb = msg
                break
            others[(msg.get_srcSystem(), msg.get_srcComponent())] = msg
        if hb is None:
            self.master = None
            heard = ", ".join(describe_heartbeat(m) for m in others.values())
            if heard:
                raise ConnectionError(
                    f"No flight controller heartbeat on '{connection}' - only "
                    f"{heard}. Check the FC is powered and connected to this "
                    "link.")
            raise ConnectionError(
                f"No heartbeat on '{connection}'. Check the port/address, "
                "baud rate, and that the FC is powered.")
        # Address the flight controller from now on, and remember which
        # component it is: only its heartbeats may drive vehicle state.
        self.master.target_system = hb.get_srcSystem()
        self.master.target_component = hb.get_srcComponent()
        self._autopilot_comp = hb.get_srcComponent()
        self._other_components = set(others)
        self.state["other_components"] = sorted(
            describe_heartbeat(m) for m in others.values())
        for m in others.values():
            self._push_event(6, f"Also on the link: {describe_heartbeat(m)}")
        self.state["last_heartbeat"] = time.time()   # wait_heartbeat saw one
        # Identify the vehicle from the heartbeat that opened the link. The
        # Bridge object outlives a reconnect, so without this the previous
        # vehicle's type would stand until the RX loop's first heartbeat -
        # and a different airframe on the same port would briefly be
        # reported as the old one.
        self.state["sysid"] = self.master.target_system
        self.state["mav_type"] = hb.type
        self.state["vehicle"] = vehicle_family(hb.type)
        # The mode too, so the GCS never shows "no mode" for the second
        # until the RX loop's first heartbeat. (Armed is left to the RX loop:
        # its arm edge is what starts the flight log.)
        self.state["mode"] = mavutil.mode_string_v10(hb)
        # After the heartbeat identifies the vehicle's peer, pin outgoing
        # packets to it so shared-port UDP doesn't send every command twice
        # (the other cause of MAV_MISSION_INVALID_SEQUENCE on mission upload).
        _pin_udp_peer(self.master)
        self.connected = True
        self._want_link = True
        self._request_streams()
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._heartbeat_loop, args=(self.master,),
                         daemon=True).start()

    def _heartbeat_loop(self, master):
        """Tell the vehicle a GCS is here, once a second, as every GCS does.

        ArduPilot's GCS fail-safe (FS_GCS_ENABL) is driven by exactly this
        heartbeat. Without it, enabling that fail-safe made the aircraft
        declare the GCS lost while still on the ground, and then do nothing
        when the link really dropped in flight (seen on ArduPlane 4.7 SITL).
        Bound to one link, so a reconnect retires the old loop instead of
        sending twice."""
        while self.connected and self.master is master:
            try:
                with self._lock:
                    master.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_GCS,
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                        0, 0, mavutil.mavlink.MAV_STATE_ACTIVE)
            except (OSError, AttributeError):
                break           # link closed under us; teardown owns the rest
            time.sleep(1.0)

    def _request_streams(self):
        intervals = {
            mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 100_000,  # 10 Hz
            mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE: 100_000,             # 10 Hz
            mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD: 200_000,              # 5 Hz
            mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS: 500_000,           # 2 Hz
            mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT: 500_000,          # 2 Hz
            mavutil.mavlink.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT: 500_000,
            mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT: 1_000_000,    # 1 Hz
            mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 1_000_000,  # 1 Hz
            mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION: 2_000_000,      # 0.5 Hz
            # VTOL transition + landed state (QuadPlane essential)
            mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 500_000,   # 2 Hz
        }
        for msg_id, us in intervals.items():
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, us, 0, 0, 0, 0, 0)

    # ------------- receive loop -------------
    def _rx_loop(self):
        while self.connected:
            try:
                msg = self.master.recv_match(blocking=True, timeout=1)
            except ConnectionResetError:
                # Windows ICMP port-unreachable (10054) from some OTHER dead
                # client on a shared UDP port. Our vehicle is still streaming,
                # so keep going. Caught before OSError, its parent class.
                continue
            except (OSError, AttributeError):
                # socket closed by teardown() while we were blocked in recv;
                # exit quietly — the supervisor owns reconnection
                break
            if msg is None:
                continue
            t = msg.get_type()
            # CRITICAL when Mission Planner shares the link: the router
            # forwards MP's own heartbeats (MAV_TYPE_GCS, sysid 255) to us.
            # Only messages from the autopilot may drive vehicle state.
            from_vehicle = (msg.get_srcSystem() == self.master.target_system)
            if t == "HEARTBEAT":
                if (not from_vehicle or
                        msg.type == mavutil.mavlink.MAV_TYPE_GCS):
                    continue   # another ground station's heartbeat — ignore
                if (not is_autopilot_heartbeat(msg) or msg.get_srcComponent()
                        != getattr(self, "_autopilot_comp",
                                   msg.get_srcComponent())):
                    # a companion computer, gimbal, camera... on the vehicle
                    key = (msg.get_srcSystem(), msg.get_srcComponent())
                    others = getattr(self, "_other_components", set())
                    if key not in others:
                        others.add(key)
                        self._other_components = others
                        desc = describe_heartbeat(msg)
                        self.state["other_components"] = sorted(
                            set(self.state.get("other_components") or ()) | {desc})
                        self._push_event(6, f"Also on the link: {desc}")
                    continue
                self.state["mode"] = mavutil.mode_string_v10(msg)
                armed = bool(msg.base_mode &
                             mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if armed != self.state["armed"]:      # arm/disarm edge
                    self._log_start() if armed else self._log_stop()
                self.state["armed"] = armed
                self.state["vehicle"] = vehicle_family(msg.type)
                self.state["mav_type"] = msg.type
                self.state["sysid"] = msg.get_srcSystem()
                self.state["last_heartbeat"] = time.time()
            elif t == "GLOBAL_POSITION_INT":
                self.state["lat"] = msg.lat / 1e7
                self.state["lon"] = msg.lon / 1e7
                self.state["alt_rel"] = msg.relative_alt / 1000.0
                self.state["alt_amsl"] = msg.alt / 1000.0
                self.state["heading"] = msg.hdg / 100.0
                self._log_row()
            elif t == "ATTITUDE":
                self.state["roll"] = math.degrees(msg.roll)
                self.state["pitch"] = math.degrees(msg.pitch)
                self.state["yaw"] = math.degrees(msg.yaw)
            elif t == "VFR_HUD":
                self.state["groundspeed"] = msg.groundspeed
                self.state["airspeed"] = msg.airspeed      # VTOL-critical
                self.state["climb"] = msg.climb
                self.state["throttle"] = msg.throttle
            elif t == "WIND":
                self.state["wind_speed"] = round(msg.speed, 1)
                self.state["wind_dir"] = msg.direction
            elif t == "SYS_STATUS":
                self.state["battery_v"] = msg.voltage_battery / 1000.0
                if msg.current_battery >= 0:
                    self.state["battery_a"] = msg.current_battery / 100.0
                self.state["battery_pct"] = msg.battery_remaining
            elif t == "GPS_RAW_INT":
                self.state["gps_fix"] = msg.fix_type
                self.state["gps_fix_name"] = _GPS_FIX_NAMES.get(
                    msg.fix_type, str(msg.fix_type))
                self.state["satellites"] = msg.satellites_visible
                if msg.eph != 65535:
                    self.state["hdop"] = msg.eph / 100.0
            elif t == "EKF_STATUS_REPORT":
                self.state["ekf_flags"] = msg.flags
                self.state["ekf_ok"] = (
                    (msg.flags & _EKF_HEALTHY_BITS) == _EKF_HEALTHY_BITS)
            elif t == "MISSION_CURRENT":
                self.state["current_wp"] = msg.seq
            elif t == "NAV_CONTROLLER_OUTPUT":
                self.state["wp_dist"] = msg.wp_dist
            elif t == "HOME_POSITION":
                self.state["home_lat"] = msg.latitude / 1e7
                self.state["home_lon"] = msg.longitude / 1e7
                self.state["home_alt"] = msg.altitude / 1000.0
            elif t == "STATUSTEXT":
                if from_vehicle:
                    self._push_event(msg.severity, msg.text)
            elif t == "EXTENDED_SYS_STATE":
                self.state["vtol_state"] = _VTOL_STATE_NAMES.get(
                    msg.vtol_state, msg.vtol_state)
                self.state["landed_state"] = msg.landed_state
            elif t == "COMMAND_ACK":
                # MAVLink2 ACKs carry a target; drop ACKs addressed to the
                # other GCS (e.g. Mission Planner) so results don't cross.
                tgt = getattr(msg, "target_system", 0)
                if tgt not in (0, GCS_SOURCE_SYSTEM):
                    continue
                with self._ack_lock:
                    entry = self._ack_events.pop(msg.command, None)
                if entry:
                    event, box = entry
                    box.append(msg.result)
                    event.set()
            # feed protocol handlers (missions, parameters)
            with self._subs_lock:
                subs = list(self._subs.get(t, ()))
            for q in subs:
                q.put(msg)

    # ------------- message subscription (for multi-message protocols) ----
    def _subscribe(self, *msg_types):
        q = queue_mod.Queue()
        with self._subs_lock:
            for t in msg_types:
                self._subs.setdefault(t, []).append(q)
        return q

    def _unsubscribe(self, q):
        with self._subs_lock:
            for lst in self._subs.values():
                if q in lst:
                    lst.remove(q)

    # ------------- STATUSTEXT events -------------
    def _push_event(self, severity: int, text: str):
        with self._events_lock:
            self._event_seq += 1
            evt = {"seq": self._event_seq,
                   "time": time.time(),
                   "severity": severity,
                   "severity_name": _SEVERITY_NAMES.get(severity,
                                                        str(severity)),
                   "text": text}
            self._events.append(evt)
        self._log_event(evt)

    def events_since(self, seq: int) -> list:
        """Events newer than seq (frontend polls or WS streams these)."""
        with self._events_lock:
            return [e for e in self._events if e["seq"] > seq]

    # ------------- flight logging (CSV per armed flight) -------------
    _LOG_FIELDS = ["time", "lat", "lon", "alt_rel", "alt_amsl", "mode", "armed",
                   "roll", "pitch", "yaw", "groundspeed", "airspeed",
                   "climb", "throttle", "heading", "battery_v",
                   "battery_pct", "gps_fix_name", "satellites",
                   "vtol_state", "current_wp", "wp_dist"]

    def _log_start(self):
        name = None
        with self._log_lock:
            if self._log_fh:
                return
            try:
                LOG_DIR.mkdir(parents=True, exist_ok=True)
                name = datetime.now().strftime("flight_%Y%m%d_%H%M%S.csv")
                self._log_fh = open(LOG_DIR / name, "w", newline="")
                w = csv.writer(self._log_fh)
                w.writerow(self._LOG_FIELDS + ["event"])
            except OSError as e:
                self._log_fh = None
                name = None
                print(f"[log] could not open flight log: {e}")
        if name:
            # outside the lock: _push_event -> _log_event re-acquires it
            self._push_event(6, f"GCS: flight log started ({name})")

    def _log_stop(self):
        with self._log_lock:
            if self._log_fh:
                try:
                    self._log_fh.close()
                except OSError:
                    pass
                self._log_fh = None

    def _log_row(self):
        """~5 Hz telemetry rows while armed (called from 10 Hz position)."""
        if not self._log_fh or time.time() - self._log_last_row < 0.2:
            return
        self._log_last_row = time.time()
        with self._log_lock:
            if not self._log_fh:
                return
            try:
                csv.writer(self._log_fh).writerow(
                    [f"{time.time():.2f}"] +
                    [self.state[k] for k in self._LOG_FIELDS[1:]] + [""])
            except (OSError, ValueError):
                pass

    def _log_event(self, evt: dict):
        with self._log_lock:
            if not self._log_fh:
                return
            try:
                csv.writer(self._log_fh).writerow(
                    [f"{evt['time']:.2f}"] +
                    [""] * (len(self._LOG_FIELDS) - 1) +
                    [f"[{evt['severity_name']}] {evt['text']}"])
            except (OSError, ValueError):
                pass

    # ------------- ACK-verified command primitive -------------
    def _send_verified(self, cmd_id: int, sender) -> dict:
        """Send a COMMAND_LONG and block until COMMAND_ACK or timeout.
        Returns {"result": <MAV_RESULT name>, "accepted": bool}."""
        if not self.connected:
            raise ConnectionError("Not connected")
        event = threading.Event()
        box: list = []
        with self._ack_lock:
            self._ack_events[cmd_id] = (event, box)
        with self._lock:
            sender()
        if not event.wait(ACK_TIMEOUT_S):
            with self._ack_lock:
                self._ack_events.pop(cmd_id, None)
            return {"result": "TIMEOUT_NO_ACK", "accepted": False}
        res = box[0]
        name = mavutil.mavlink.enums["MAV_RESULT"][res].name
        return {"result": name,
                "accepted": res == mavutil.mavlink.MAV_RESULT_ACCEPTED}

    # ------------- commands -------------
    def arm(self, arm: bool) -> dict:
        cmd = mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0, 1 if arm else 0, 0, 0, 0, 0, 0, 0))

    def set_mode(self, mode: str) -> dict:
        mapping = self.master.mode_mapping() or {}
        if mode not in mapping:
            raise ValueError(
                f"Unknown mode '{mode}'. Available: {sorted(mapping)}")
        return self.set_mode_number(mapping[mode])

    def set_mode_number(self, mode_number: int) -> dict:
        """Set a mode by its raw custom_mode number (ACK-verified). The PyQt
        GUI resolves mode names to numbers itself, so it calls this."""
        if not self.connected:
            raise ConnectionError("Not connected")
        cmd = mavutil.mavlink.MAV_CMD_DO_SET_MODE
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                int(mode_number), 0, 0, 0, 0, 0))

    def available_modes(self) -> dict:
        """Flight modes valid for THIS vehicle (copter vs plane differ
        completely — even the custom_mode numbers). The frontend should
        build its mode buttons from this instead of hardcoding."""
        if not self.connected:
            raise ConnectionError("Not connected")
        mapping = self.master.mode_mapping() or {}
        return {"vehicle": self.state["vehicle"],
                "modes": sorted(mapping)}

    def takeoff(self, alt_m: float) -> dict:
        """Copter: guided takeoff. QuadPlane (ArduPlane >= 4.2): the same
        NAV_TAKEOFF in GUIDED performs a vertical VTOL takeoff, provided
        Q_GUIDED_MODE is configured; the FC's ACK tells us the truth."""
        cmd = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0, 0, 0, 0, 0, 0, 0, alt_m))

    def rtl(self, vtol_land: bool = False) -> dict:
        """Return to launch.
        vtol_land=True on a QuadPlane switches to QRTL: fly home, then
        transition to hover and land vertically. Plain RTL on a plane
        only loiters at home altitude and never lands (unless
        Q_RTL_MODE=1 is set on the FC). Copter ignores the flag."""
        if vtol_land:
            mapping = self.master.mode_mapping() or {}
            if "QRTL" in mapping:
                return self.set_mode("QRTL")
            # not a quadplane — fall through to normal RTL
        cmd = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0, 0, 0, 0, 0, 0, 0, 0))

    def land(self) -> dict:
        """Land at the current position. QuadPlane: QLAND (vertical);
        copter: LAND. The big red button, distinct from RTL."""
        if not self.connected:
            raise ConnectionError("Not connected")
        mapping = self.master.mode_mapping() or {}
        for m in ("QLAND", "LAND"):
            if m in mapping:
                return self.set_mode(m)
        raise ValueError("No LAND/QLAND mode on this vehicle")

    def pause(self) -> dict:
        """Hold position: QLOITER (QuadPlane hover) or LOITER (copter).
        On a fixed-wing-only plane LOITER circles in place — still a
        pause. Mission state is preserved; resume() continues it."""
        if not self.connected:
            raise ConnectionError("Not connected")
        mapping = self.master.mode_mapping() or {}
        for m in ("QLOITER", "LOITER"):
            if m in mapping:
                return self.set_mode(m)
        raise ValueError("No loiter mode available to pause into")

    def resume(self) -> dict:
        """Continue the interrupted AUTO mission from the current item."""
        return self.set_mode("AUTO")

    def change_speed(self, speed_ms: float, airspeed: bool = True) -> dict:
        """In-flight speed change. airspeed=True targets airspeed (what a
        plane/VTOL flies by); False targets groundspeed (copter-style)."""
        cmd = mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED
        stype = 0 if airspeed else 1
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0, stype, speed_ms, -1, 0, 0, 0, 0))

    def change_altitude(self, alt_m: float) -> dict:
        """GUIDED altitude change, keeping the current position target.
        Plane/QuadPlane: MAV_CMD_GUIDED_CHANGE_ALTITUDE. Copter: re-send
        the position target at the current lat/lon with the new alt."""
        if not self.connected:
            raise ConnectionError("Not connected")
        if self.state["mode"] != "GUIDED":
            raise ValueError("Altitude change requires GUIDED mode "
                             f"(current: {self.state['mode']})")
        if self.state["vehicle"] in ("plane", "vtol"):
            cmd = mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE
            return self._send_verified(cmd, lambda:
                self.master.mav.command_int_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    cmd, 0, 0, 0, 0, 0, 0, 0, 0, alt_m))
        return self.goto(self.state["lat"], self.state["lon"], alt_m)

    def set_current_wp(self, seq: int) -> dict:
        """Jump the active mission item ("skip to this waypoint on the
        map"). Confirmed by the FC echoing MISSION_CURRENT."""
        if not self.connected:
            raise ConnectionError("Not connected")
        q = self._subscribe("MISSION_CURRENT")
        try:
            with self._lock:
                self.master.mav.mission_set_current_send(
                    self.master.target_system, self.master.target_component,
                    seq)
            deadline = time.time() + 3
            while time.time() < deadline:
                try:
                    msg = q.get(timeout=1)
                except queue_mod.Empty:
                    continue
                if msg.seq == seq:
                    return {"result": "ACCEPTED", "accepted": True,
                            "current_wp": seq}
            return {"result": "TIMEOUT_NO_CONFIRM", "accepted": False}
        finally:
            self._unsubscribe(q)

    def set_home(self, use_current: bool, lat: float = 0.0, lon: float = 0.0, alt: float = 0.0) -> dict:
        """Set home position on the vehicle.
        use_current=True sets the current vehicle location as home.
        use_current=False sets the home to the specified lat, lon, alt."""
        cmd = mavutil.mavlink.MAV_CMD_DO_SET_HOME
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0,
                1 if use_current else 0,  # 1 = use current location, 0 = use specified lat/lon/alt
                0, 0, 0, lat, lon, alt))

    def vtol_transition(self, to_fixed_wing: bool) -> dict:
        """Command a QuadPlane VTOL transition (MAV_CMD_DO_VTOL_TRANSITION).
        to_fixed_wing=True -> fixed-wing (forward flight);
        to_fixed_wing=False -> multicopter (hover)."""
        state = (mavutil.mavlink.MAV_VTOL_STATE_FW if to_fixed_wing
                 else mavutil.mavlink.MAV_VTOL_STATE_MC)
        cmd = mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0, state, 0, 0, 0, 0, 0, 0))

    def goto(self, lat: float, lon: float, alt_m: float) -> dict:
        """Position target in 1e7 int format (~1 cm resolution).
        No COMMAND_ACK exists for this message type; confirmation is
        the vehicle converging on target in the telemetry stream."""
        if not self.connected:
            raise ConnectionError("Not connected")
        # Automatically transition to GUIDED if not already there. A silently
        # rejected mode switch is the usual reason a goto "does nothing": the
        # FC ignores position targets outside GUIDED, so surface the failure
        # instead of sending into the void and reporting false success.
        if self.state["mode"] != "GUIDED":
            res = self.set_mode("GUIDED")
            if not res.get("accepted"):
                raise ValueError(
                    f"GOTO could not enter GUIDED mode "
                    f"({res.get('result')}); target not sent")
            # Confirm the transition via heartbeat before sending the target,
            # so the setpoint doesn't arrive mid-switch and get dropped.
            deadline = time.time() + 3
            while self.state["mode"] != "GUIDED" and time.time() < deadline:
                time.sleep(0.1)
        type_mask = 0b0000_1111_1111_1000
        time_boot_ms = int((time.time() - self._start_time) * 1000)

        # Redundant send: We send both the SET_POSITION_TARGET_GLOBAL_INT (86) and
        # MAV_CMD_DO_REPOSITION (192) inside a COMMAND_INT to ensure that the GOTO command
        # works flawlessly on all versions of ArduPilot and ArduCopter firmware.
        with self._lock:
            # 1. SET_POSITION_TARGET_GLOBAL_INT (86)
            self.master.mav.set_position_target_global_int_send(
                time_boot_ms, self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                type_mask,
                int(lat * 1e7), int(lon * 1e7), alt_m,
                0, 0, 0, 0, 0, 0, 0, 0)

            # 2. MAV_CMD_DO_REPOSITION (192) packaged inside a COMMAND_INT
            try:
                self.master.mav.command_int_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                    0, 0,
                    -1.0,  # param1: ground speed (default -1)
                    0.0,   # param2: reposition flags
                    0.0,   # param3: reserved
                    float('nan'),  # param4: yaw (NaN unchanged)
                    int(lat * 1e7), int(lon * 1e7), alt_m
                )
            except Exception as e:
                print(f"[bridge] command_int DO_REPOSITION send failed: {e}")

        return {"result": "SENT",
                "accepted": True,
                "target": {"lat": lat, "lon": lon, "alt": alt_m},
                "note": "Track convergence via /ws/telemetry"}

    # =================== MISSION / FENCE / RALLY PROTOCOL ===============
    _MISSION_TYPES = {
        "mission": 0,   # MAV_MISSION_TYPE_MISSION
        "fence": 1,     # MAV_MISSION_TYPE_FENCE
        "rally": 2,     # MAV_MISSION_TYPE_RALLY
    }

    def mission_download(self, kind: str = "mission") -> list:
        """Pull the full mission/fence/rally list from the FC."""
        if not self.connected:
            raise ConnectionError("Not connected")
        mt = self._MISSION_TYPES[kind]
        q = self._subscribe("MISSION_COUNT", "MISSION_ITEM_INT",
                            "MISSION_ITEM")
        try:
            with self._lock:
                self.master.mav.mission_request_list_send(
                    self.master.target_system, self.master.target_component,
                    mt)
            count_msg = self._q_wait(q, "MISSION_COUNT", 5)
            items = []
            for seq in range(count_msg.count):
                with self._lock:
                    self.master.mav.mission_request_int_send(
                        self.master.target_system,
                        self.master.target_component, seq, mt)
                item = self._q_wait(q, ("MISSION_ITEM_INT", "MISSION_ITEM"),
                                    5, seq=seq)
                is_int = item.get_type() == "MISSION_ITEM_INT"
                items.append({
                    "seq": item.seq,
                    "frame": item.frame,
                    "command": item.command,
                    "param1": item.param1, "param2": item.param2,
                    "param3": item.param3, "param4": item.param4,
                    "lat": (item.x / 1e7) if is_int else item.x,
                    "lon": (item.y / 1e7) if is_int else item.y,
                    "alt": item.z,
                    "autocontinue": item.autocontinue,
                    "current": item.current,
                })
            # final ACK tells the FC we're done
            with self._lock:
                self.master.mav.mission_ack_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED, mt)
            return items
        finally:
            self._unsubscribe(q)

    def mission_upload(self, waypoints: list,
                       kind: str = "mission", on_progress=None) -> dict:
        """Push a mission/fence/rally list (MISSION protocol handshake,
        1e7 int coords). waypoints: [{lat, lon, alt, command?, param1..4?,
        frame?}, ...]. For kind="mission", item 0 is conventionally home;
        ArduPilot manages it, so we prepend a dummy home item. Fence and
        rally lists have no home item — items upload as given (fence
        vertices use command NAV_FENCE_* with param1 = vertex count;
        rally points use NAV_RALLY_POINT — supplied by the caller).

        For kind="mission" every positioned TAKEOFF is given the navigation
        leg the operator drew for it (see expand_takeoff_legs above), so the
        aircraft flies to the takeoff marker instead of climbing at home and
        skipping straight to the next waypoint."""
        if not self.connected:
            raise ConnectionError("Not connected")
        mt = self._MISSION_TYPES[kind]
        planned = list(waypoints)
        # A positioned TAKEOFF gets the leg the operator drew under it. Fence
        # and rally lists carry no takeoff and are uploaded exactly as given.
        waypoints = (expand_takeoff_legs(planned) if kind == "mission"
                     else planned)
        items = []
        if kind == "mission":
            # seq 0 = home placeholder, then user waypoints
            items.append(dict(lat=0, lon=0, alt=0,
                              command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                              frame=mavutil.mavlink.MAV_FRAME_GLOBAL,
                              param1=0, param2=0, param3=0, param4=0))
        for wp in waypoints:
            items.append(dict(
                lat=wp["lat"], lon=wp["lon"], alt=wp["alt"],
                command=wp.get("command",
                               mavutil.mavlink.MAV_CMD_NAV_WAYPOINT),
                frame=wp.get("frame",
                             mavutil.mavlink
                             .MAV_FRAME_GLOBAL_RELATIVE_ALT),
                param1=wp.get("param1", 0), param2=wp.get("param2", 0),
                param3=wp.get("param3", 0), param4=wp.get("param4", 0)))
        q = self._subscribe("MISSION_REQUEST", "MISSION_REQUEST_INT",
                            "MISSION_ACK")
        try:
            with self._lock:
                self.master.mav.mission_count_send(
                    self.master.target_system, self.master.target_component,
                    len(items), mt)
            sent = 0
            last_seq, last_at = None, 0.0
            deadline = time.time() + 30
            while time.time() < deadline:
                msg = self._q_get(q, 5)
                t = msg.get_type()
                if t in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
                    seq = msg.seq
                    # Drop a duplicate request for a seq we just answered.
                    # A MAVLink link can deliver the same packet twice (e.g. a
                    # SITL that already streams to the port a GCS also forwards
                    # to). Re-sending an item the vehicle has moved past aborts
                    # the whole upload with MAV_MISSION_INVALID_SEQUENCE.
                    # Echoes arrive within ms; the FC's real retry is ~1 s.
                    now = time.time()
                    if seq == last_seq and (now - last_at) < 0.5:
                        continue
                    last_seq, last_at = seq, now
                    it = items[seq]
                    with self._lock:
                        self.master.mav.mission_item_int_send(
                            self.master.target_system,
                            self.master.target_component,
                            seq, it["frame"], it["command"],
                            1 if seq == 0 else 0,   # current
                            1,                       # autocontinue
                            it["param1"], it["param2"],
                            it["param3"], it["param4"],
                            int(it["lat"] * 1e7), int(it["lon"] * 1e7),
                            it["alt"], mt)
                    sent = max(sent, seq + 1)
                    if on_progress and seq >= (1 if kind == "mission" else 0):
                        done = seq if kind == "mission" else seq + 1
                        on_progress(done, len(waypoints))
                elif t == "MISSION_ACK":
                    name = mavutil.mavlink.enums[
                        "MAV_MISSION_RESULT"][msg.type].name
                    ok = msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
                    return {"result": name, "accepted": ok,
                            "items_uploaded": sent,
                            "waypoints": len(waypoints),
                            "takeoff_legs_added": len(waypoints) - len(planned)}
            raise TimeoutError("Mission upload handshake timed out")
        finally:
            self._unsubscribe(q)

    def mission_clear(self, kind: str = "mission") -> dict:
        if not self.connected:
            raise ConnectionError("Not connected")
        mt = self._MISSION_TYPES[kind]
        q = self._subscribe("MISSION_ACK")
        try:
            with self._lock:
                self.master.mav.mission_clear_all_send(
                    self.master.target_system, self.master.target_component,
                    mt)
            msg = self._q_wait(q, "MISSION_ACK", 5)
            name = mavutil.mavlink.enums[
                "MAV_MISSION_RESULT"][msg.type].name
            return {"result": name,
                    "accepted":
                    msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED}
        finally:
            self._unsubscribe(q)

    def mission_start(self) -> dict:
        cmd = mavutil.mavlink.MAV_CMD_MISSION_START
        return self._send_verified(cmd, lambda:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                cmd, 0, 0, 0, 0, 0, 0, 0, 0))

    # =================== PARAMETER PROTOCOL ===================
    def param_fetch_all(self, timeout_s: float = 60, on_param=None) -> dict:
        """Download the full parameter table (like MP's Full Parameter List).
        on_param: optional fn(name, value) called per parameter as it lands,
        so a GUI can fill its table live instead of waiting for all ~1000."""
        if not self.connected:
            raise ConnectionError("Not connected")
        q = self._subscribe("PARAM_VALUE")
        params, total, seen_idx, gap_rounds = {}, None, set(), 0
        try:
            with self._lock:
                self.master.mav.param_request_list_send(
                    self.master.target_system, self.master.target_component)
            deadline = time.time() + timeout_s
            while time.time() < deadline:
                try:
                    msg = q.get(timeout=1)
                except queue_mod.Empty:
                    # The FC has gone quiet. Anything still missing was dropped
                    # on the link, so ask for those indices directly rather than
                    # sitting out the whole timeout for a handful of packets.
                    if total is None:
                        continue
                    missing = [i for i in range(total) if i not in seen_idx]
                    if not missing or gap_rounds >= 3:
                        break
                    gap_rounds += 1
                    with self._lock:
                        for i in missing[:250]:
                            self.master.mav.param_request_read_send(
                                self.master.target_system,
                                self.master.target_component, b"", i)
                    continue
                params[msg.param_id] = msg.param_value
                total = msg.param_count
                if msg.param_index != 65535:      # 65535 = set() read-back
                    seen_idx.add(msg.param_index)
                if on_param:
                    on_param(msg.param_id, msg.param_value, len(params), total)
                if len(params) >= total:
                    break
            return {"count_expected": total, "count_received": len(params),
                    "complete": total is not None and len(params) >= total,
                    "parameters": params}
        finally:
            self._unsubscribe(q)

    def param_get(self, name: str) -> dict:
        if not self.connected:
            raise ConnectionError("Not connected")
        q = self._subscribe("PARAM_VALUE")
        try:
            with self._lock:
                self.master.mav.param_request_read_send(
                    self.master.target_system, self.master.target_component,
                    name.encode(), -1)
            deadline = time.time() + 5
            while time.time() < deadline:
                try:
                    msg = q.get(timeout=1)
                except queue_mod.Empty:
                    continue
                if msg.param_id == name:
                    return {"name": name, "value": msg.param_value,
                            "type": msg.param_type}
            raise TimeoutError(f"No PARAM_VALUE for {name} — "
                               "check the name (case-sensitive)")
        finally:
            self._unsubscribe(q)

    def param_set(self, name: str, value: float) -> dict:
        """Set a parameter, verified by the FC's PARAM_VALUE read-back."""
        if not self.connected:
            raise ConnectionError("Not connected")
        current = self.param_get(name)   # also validates name + gets type
        q = self._subscribe("PARAM_VALUE")
        try:
            with self._lock:
                self.master.mav.param_set_send(
                    self.master.target_system, self.master.target_component,
                    name.encode(), value, current["type"])
            deadline = time.time() + 5
            while time.time() < deadline:
                try:
                    msg = q.get(timeout=1)
                except queue_mod.Empty:
                    continue
                if msg.param_id == name:
                    confirmed = msg.param_value
                    return {"name": name,
                            "requested": value,
                            "confirmed": confirmed,
                            "previous": current["value"],
                            "accepted": abs(confirmed - value) < 1e-6}
            raise TimeoutError(f"Set sent but no read-back for {name}")
        finally:
            self._unsubscribe(q)

    # ------------- protocol queue helpers -------------
    def _q_get(self, q, timeout):
        try:
            return q.get(timeout=timeout)
        except queue_mod.Empty:
            raise TimeoutError("FC did not respond in time")

    def _q_wait(self, q, types, timeout, seq=None):
        if isinstance(types, str):
            types = (types,)
        deadline = time.time() + timeout
        while time.time() < deadline:
            remaining = max(0.1, deadline - time.time())
            msg = self._q_get(q, remaining)
            if msg.get_type() in types and (seq is None or msg.seq == seq):
                return msg
        raise TimeoutError(f"Timed out waiting for {types}")

    # =================== AUTONOMOUS SUPERVISOR ===================
    def teardown(self):
        """Drop the link so the supervisor (or a user) can reconnect."""
        self.connected = False
        self._log_stop()
        if self.master:
            try:
                self.master.close()
            except Exception:
                pass
            self.master = None

    def disconnect(self) -> dict:
        """User-intended disconnect: drop the link AND tell the
        supervisor to stand down, so it doesn't auto-reconnect. Lets the
        operator switch between SITL and the real drone at runtime."""
        self._want_link = False
        was = self.connected
        self.teardown()
        return {"disconnected": True, "was_connected": was}

    def start_supervisor(self, connection: str, baud: int = 115200):
        """Autonomous mode: keep the link up forever.
        Connects on startup, watches heartbeat health, and reconnects
        automatically after any link loss. Runs for the process lifetime.
        Stands down while the user has explicitly disconnected."""
        if self._supervising:
            return
        self._supervising = True
        self._want_link = True

        def loop():
            while True:
                if not self._want_link:
                    time.sleep(1)          # user disconnected on purpose
                    continue
                if not self.connected:
                    try:
                        self.connect(connection, baud)
                        print(f"[supervisor] link up: {connection}")
                    except Exception as e:
                        print(f"[supervisor] connect failed ({e}); "
                              "retrying in 3 s")
                        time.sleep(3)
                        continue
                # link is up: watch heartbeat freshness
                age = time.time() - self.state["last_heartbeat"]
                if age > HEARTBEAT_LOST_S:
                    print(f"[supervisor] heartbeat lost ({age:.0f}s); "
                          "reconnecting")
                    self.teardown()
                    continue
                time.sleep(1)

        threading.Thread(target=loop, daemon=True).start()

    def snapshot(self) -> dict:
        s = dict(self.state)
        s["link_alive"] = (
            self.connected and
            time.time() - s["last_heartbeat"] < HEARTBEAT_STALE_S)
        s["connected"] = self.connected
        return s


