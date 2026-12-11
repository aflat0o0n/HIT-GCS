"""
swarm_engine.py - several vehicles over one or more MAVLink links.

The single-vehicle Bridge (mavlink_bridge.py) owns one link and one aircraft.
A swarm needs the opposite: any number of links (a radio per drone, or one
shared Wi-Fi / mesh link carrying many), with every message sorted into a
per-vehicle state by its MAVLink system ID, and every command addressed to
exactly one system ID. Pure pymavlink + threads; no Qt, so it can be tested
and reused on its own.

Rules carried over from the Bridge, deliberately:
  * Only a FLIGHT CONTROLLER's heartbeat creates or updates a vehicle
    (mavlink_bridge.is_autopilot_heartbeat). Companion computers, gimbals and
    other ground stations on the link are noted, never flown.
  * Commands are acknowledgement-verified per vehicle; nothing is
    fire-and-forget, and a timeout is reported as such.
  * The GCS is MAVLink system 254, never 255 (Mission Planner).
  * A flight command never goes to "all systems" (target 0): group commands
    are sent one vehicle at a time, each addressed to its own system ID.
  * Mode numbers come from the vehicle's own firmware table (Copter and
    Plane numbers overlap with different meanings).

New to the swarm:
  * Two flight controllers reporting the same system ID (two drones left on
    the default SYSID 1) are detected and the vehicle is marked CONFLICT;
    every command to it is refused until it is resolved.
  * fleet_alarms() - separation between every pair, link loss, low battery.
  * stagger() - per-vehicle altitudes so the fleet never converges on one
    height over home.
"""

import collections
import math
import queue
import re
import struct
import threading
import time

from pymavlink import mavutil

import mavlink_bridge
from mcast_link import MulticastLink
import swarm_formation as formation_geo
import swarm_spacing as spacing_geo
from mavlink_bridge import (ACK_TIMEOUT_S, GCS_SOURCE_SYSTEM, _harden_udp,
                            describe_heartbeat, expand_takeoff_legs,
                            is_autopilot_heartbeat, vehicle_family)

MAV = mavutil.mavlink

# The Swarm is for COPTERS ONLY. A VTOL / plane (or anything else) heard on
# a swarm link is shown for awareness - card, map, separation alarms - but
# has no swarm interface, so _target() refuses every command, parameter
# write and mission transfer to it. Fly VTOLs from the main screen.
INTERFACE_FOR_FAMILY = {"copter": "copter"}
INTERFACE_NAMES = {"copter": "Copter"}
FAMILY_NAMES = {"vtol": "VTOL", "plane": "VTOL / plane", "copter": "Copter"}   # a QuadPlane reports fixed-wing
COPTERS_ONLY = "the Swarm is for copters only"


def not_in_swarm(family):
    """Why a drone of this family is not commanded by the Swarm."""
    return f"{FAMILY_NAMES.get(family, family or 'unknown type')} - {COPTERS_ONLY}"

# Mode tables straight from pymavlink, per firmware.
_MODES = {
    "copter": {name: num for num, name in mavutil.mode_mapping_acm.items()},
}
# What each swarm action means on each airframe.
ACTIONS = {
    "copter": {"guided": "GUIDED", "hold": "BRAKE", "auto": "AUTO",
               "rtl": "RTL", "land": "LAND"},
}
ACTION_LABELS = {"guided": "Guided", "hold": "Hold", "auto": "Auto",
                 "rtl": "RTL", "land": "Land"}

# Parameters the swarm readiness check reads, per interface. The first name
# that exists on the vehicle wins (ArduPilot 4.7 renamed several).
#   (key, candidate names, scale to SI units)
READINESS_PARAMS = {
    "copter": [
        ("sysid", ("MAV_SYSID", "SYSID_THISMAV"), 1.0),
        ("gcs_lo", ("MAV_GCS_SYSID", "SYSID_MYGCS"), 1.0),
        ("gcs_hi", ("MAV_GCS_SYSID_HI",), 1.0),
        ("fs_gcs", ("FS_GCS_ENABLE",), 1.0),
        ("rtl_alt", ("RTL_ALT_M", "RTL_ALT"), None),   # RTL_ALT is in cm
        ("batt_fs", ("BATT_FS_LOW_ACT",), 1.0),
        ("batt_low_v", ("BATT_LOW_VOLT",), 1.0),
        ("batt_low_mah", ("BATT_LOW_MAH",), 1.0),
        ("batt_crt_act", ("BATT_FS_CRT_ACT",), 1.0),
        ("batt_crt_v", ("BATT_CRT_VOLT",), 1.0),
    ],
}

# Telemetry rates per vehicle. Lower than the single-vehicle Bridge: on a
# shared radio every drone's telemetry shares one channel.
STREAM_INTERVALS_US = {
    MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 250_000,     # 4 Hz
    MAV.MAVLINK_MSG_ID_VFR_HUD: 500_000,                 # 2 Hz
    MAV.MAVLINK_MSG_ID_SYS_STATUS: 1_000_000,            # 1 Hz
    MAV.MAVLINK_MSG_ID_GPS_RAW_INT: 1_000_000,
    MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 1_000_000,
    MAV.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 1_000_000,
    MAV.MAVLINK_MSG_ID_HOME_POSITION: 2_000_000,
}

LINK_STALE_S = 2.5          # no heartbeat for this long: STALE
_EKF_HEALTHY_BITS = (1 | 2 | 16)
_FIX_NAMES = {0: "No GPS", 1: "No Fix", 2: "2D", 3: "3D", 4: "DGPS",
              5: "RTK Float", 6: "RTK Fixed"}
BATTERY_PRESENT_MIN_V = 2.0
BATTERY_NOT_MEASURED_V = 65.0
CELL_CRITICAL_BELOW_V = 0.2     # critical this far under the low limit
# A LiPo cell is at most ~4.2 V (4.35 V for LiHV). The cell count is taken
# from the highest pack voltage seen, which is close to the resting voltage.
CELL_MAX_V = 4.25
# Drones whose take-off points are this close took off from the same field:
# compare their heights above take-off, not their GPS sea-level heights.
SAME_FIELD_M = 50.0

# Pre-arm thresholds, the same as the single-vehicle GCS.
MIN_SATS = 6
MAX_HDOP = 2.0
MIN_BATTERY = 20


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin(math.radians(lat2 - lat1) / 2) ** 2 + math.cos(p1)
         * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 2 * r * math.asin(math.sqrt(min(1.0, a)))


def stagger(sysids, base, step):
    """{sysid: altitude}: base for the lowest ID, +step for each next one."""
    return {sid: round(base + i * step, 1) for i, sid in enumerate(sorted(sysids))}


def link_state(v, now, lost_after):
    """'ok' / 'stale' / 'lost' / 'conflict' for one vehicle snapshot."""
    if v.get("conflict"):
        return "conflict"
    age = now - v["last_hb"]
    if age > lost_after:
        return "lost"
    if age > LINK_STALE_S:
        return "stale"
    return "ok"


def prearm_warnings(v):
    """The GCS-side pre-arm checks for one vehicle snapshot."""
    w = []
    if v.get("sats") is None:
        w.append("no GPS data yet")
    elif v["sats"] < MIN_SATS:
        w.append(f"{v['sats']} satellites (need {MIN_SATS})")
    if v.get("hdop") is None or v["hdop"] >= 99:
        w.append("no HDOP yet")
    elif v["hdop"] > MAX_HDOP:
        w.append(f"HDOP {v['hdop']:.1f} (max {MAX_HDOP})")
    if (v.get("gps_fix") or 0) < 3:
        w.append(f"GPS {_FIX_NAMES.get(v.get('gps_fix') or 0, '?')} (need 3D)")
    if not v.get("batt_present"):
        w.append("no flight battery detected")
    elif v.get("batt_pct") is not None and 0 <= v["batt_pct"] < MIN_BATTERY:
        w.append(f"battery {v['batt_pct']}% (min {MIN_BATTERY}%)")
    if v.get("ekf_ok") is False:
        w.append("EKF not healthy")
    elif v.get("ekf_ok") is None:
        w.append("no EKF status yet")
    return w


def height_gap(a, b, same_field_m=SAME_FIELD_M):
    """Vertical gap between two drones: (metres, basis).

    Sea-level height (GLOBAL_POSITION_INT.alt) starts from each drone's own
    GPS height at power-up, which can be 5-10 m off - and differently off on
    every drone. Seen on the first real three-drone flight: cards at 8.9 /
    14.8 / 19.7 m above take-off, but the alarm said 0.6 / 0.4 / 0.2 m apart
    in height, because the drones' GPS sea-level start points were about 5 m
    and 10 m apart. Drones that took off from the same field start from the
    same ground, and their barometric height above take-off is accurate to
    well under a metre, so that is compared instead. Drones launched far
    apart (different ground heights) still use sea level."""
    ha, hb = a.get("home"), b.get("home")
    ra, rb = a.get("alt_rel"), b.get("alt_rel")
    if (ha and hb and ra is not None and rb is not None
            and haversine_m(ha[0], ha[1], hb[0], hb[1]) <= same_field_m):
        return abs(ra - rb), "above take-off"
    return abs((a.get("alt_amsl") or 0) - (b.get("alt_amsl") or 0)), "GPS sea level"


def cell_count(v, override=0):
    """Number of cells in the pack: the operator's setting, else worked out
    from the highest voltage seen (None when there is no battery)."""
    if override:
        return int(override)
    vmax = v.get("batt_v_max")
    if not v.get("batt_present") or not vmax:
        return None
    return max(1, math.ceil(vmax / CELL_MAX_V))


def cell_volts(v, override=0):
    """(volts per cell, cells), averaged over a few seconds, or (None, None)."""
    n = cell_count(v, override)
    avg = v.get("batt_v_avg")
    if n is None or avg is None:
        return None, None
    return avg / n, n


# Battery fail-safe set by Apply fail-safe, per cell: return home (RTL) at
# 3.5 V, land where it is at 3.3 V. ArduPilot acts after BATT_LOW_TIMER
# (10 s) below the limit, so a sag on a climb does not trigger it.
BATT_LOW_CELL_V = 3.5
BATT_CRT_CELL_V = 3.3
BATT_ACT_RTL, BATT_ACT_LAND = 2, 1


def battery_failsafe_plan(cells, cur):
    """Parameter writes that give one drone a working battery fail-safe.

    cur: readiness values {"batt_fs", "batt_low_v", "batt_low_mah",
    "batt_crt_act", "batt_crt_v"} (None = not read). Returns [(name,
    value), ...] - empty when it is already right - or None when it cannot
    be planned (no battery parameters, or the cell count is unknown).

    Seen on the first three-drone flight: every drone had BATT_FS_LOW_ACT
    = 0, so a drone would have flown its pack flat. Only what is off or
    wrong is changed: a limit the operator set that fits the pack (3.0-3.9
    V per cell for low, a mAh limit) is kept. A voltage made for a smaller
    pack (10.5 V, the 3S default, on 6S) never triggers, so it is replaced.
    The low limit is written before its action, so the action never runs
    against an old, wrong voltage."""
    if cur.get("batt_fs") is None or not cells:
        return None
    n = int(cells)
    out = []
    lv, mah = cur.get("batt_low_v") or 0, cur.get("batt_low_mah") or 0
    low = lv if lv and 3.0 <= lv / n <= 3.9 else None
    if low is None and not (lv == 0 and mah > 0):
        low = round(BATT_LOW_CELL_V * n, 1)
        out.append(("BATT_LOW_VOLT", low))
    if cur["batt_fs"] == 0:
        out.append(("BATT_FS_LOW_ACT", BATT_ACT_RTL))
    ref = low or round(BATT_LOW_CELL_V * n, 1)
    cv = cur.get("batt_crt_v") or 0
    if not (cv and cv / n >= 2.9 and cv < ref):
        out.append(("BATT_CRT_VOLT", round(min(BATT_CRT_CELL_V * n, ref - 0.1 * n), 1)))
    if cur.get("batt_crt_act") == 0:
        out.append(("BATT_FS_CRT_ACT", BATT_ACT_LAND))
    return out


def fleet_alarms(vehicles, cfg, now=None):
    """Safety supervisor. vehicles: snapshot dicts. cfg: min_h_m, min_v_m,
    lost_after_s, low_batt_pct. Returns [{kind, sysids, text}] - the same
    input always gives the same output, so it is testable on its own."""
    now = time.time() if now is None else now
    alarms = []
    live = [v for v in vehicles if v.get("lat") is not None
            and abs(v["lat"]) > 1e-6 and link_state(v, now, cfg["lost_after_s"]) != "lost"]
    airborne = [v for v in live if v.get("armed") and (v.get("alt_rel") or 0) > 1.0]
    for i, a in enumerate(airborne):
        for b in airborne[i + 1:]:
            dh = haversine_m(a["lat"], a["lon"], b["lat"], b["lon"])
            dv, basis = height_gap(a, b)
            if dh < cfg["min_h_m"] and dv < cfg["min_v_m"]:
                alarms.append({
                    "kind": "separation", "sysids": (a["sysid"], b["sysid"]),
                    "text": f"Drones {a['sysid']} and {b['sysid']} too close: "
                            f"{dh:.0f} m apart, {dv:.1f} m in height ({basis})"})
    for v in vehicles:
        st = link_state(v, now, cfg["lost_after_s"])
        if st == "lost":
            radio = v.get("radio_age")
            why = ("" if radio is None or radio > LINK_STALE_S else
                   " - its radio is still heard, so the flight controller is not reaching "
                   "it: check the FC-radio wiring, baud rate and power")
            alarms.append({"kind": "link", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: LINK LOST "
                                   f"({now - v['last_hb']:.0f} s silent){why}"})
        elif st == "conflict":
            alarms.append({"kind": "conflict", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: two aircraft report "
                                   "this system ID - commands blocked"})
        restarts = [t for t in v.get("restart_times", ()) if now - t < 300]
        if len(restarts) > 1:
            alarms.append({"kind": "restart", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: flight controller restarted "
                                   f"{len(restarts)} times in 5 min - check its power"})
        if (v.get("batt_present") and v.get("batt_pct") is not None
                and 0 <= v["batt_pct"] < cfg["low_batt_pct"]):
            alarms.append({"kind": "battery", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: battery {v['batt_pct']}%"})
        # The % is ArduPilot's estimate from current drawn since power-up
        # (it assumes a full pack and a correct BATT_CAPACITY); the voltage
        # is measured. Seen in flight: 90 % shown at 3.4 V per cell.
        low = cfg.get("low_cell_v", 0)
        cell, n = cell_volts(v, cfg.get("cells", 0))
        if low and cell is not None and cell < low:
            crit = cell < low - CELL_CRITICAL_BELOW_V
            alarms.append({"kind": "cell_volts", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: battery {cell:.2f} V per cell "
                                   f"({n}S, {v.get('batt_v_avg') or 0:.1f} V)"
                                   + (" - CRITICAL, land it now" if crit else " - low")})
    return alarms


class _StagedFailed(Exception):
    def __init__(self, sysid, why):
        super().__init__(f"drone {sysid}: {why}")
        self.sysid, self.why = sysid, why


class SwarmLink:
    """One MAVLink connection that may carry any number of vehicles."""

    def __init__(self, engine, link_id, connection, baud):
        self.engine = engine
        self.id = link_id
        self.connection = connection
        self.baud = baud
        self.master = None
        self.running = False
        self.error = None
        self.lock = threading.Lock()
        self.rx_count = 0
        self.last_rx = 0.0
        self._rate_mark = (time.time(), 0)
        self.rate = 0.0
        self.tlog = None             # where everything received is recorded
        self._tlog_fh = None
        self.heard = set()           # every flight controller ever heard on this link

    def open(self):
        if self.connection.startswith("mcast:"):
            # Multicast radios (DDL): joins the group, one parser per radio,
            # commands only to the drone's own radio. See mcast_link.py.
            self.master = MulticastLink(
                self.connection, source_system=GCS_SOURCE_SYSTEM,
                note=lambda text: self.engine._event(None, "info", f"Link {self.id}: {text}"))
        else:
            self.master = mavutil.mavlink_connection(
                self.connection, baud=self.baud, source_system=GCS_SOURCE_SYSTEM)
        _harden_udp(self.master)
        # Record every message received, time-stamped (a .tlog that Mission
        # Planner and MAVExplorer open), from the moment the link opens. A
        # radio problem seen on the bench can then be checked packet by
        # packet afterwards, instead of guessed at from the event log.
        try:
            d = mavlink_bridge.LOG_DIR
            d.mkdir(parents=True, exist_ok=True)
            name = re.sub(r"[^A-Za-z0-9]+", "-", self.connection.split("?")[0]).strip("-")[:40]
            path = d / f"swarm_{time.strftime('%Y%m%d_%H%M%S')}_link{self.id}_{name}.tlog"
            self._tlog_fh = open(path, "wb")
            self.tlog = path
        except Exception:
            self.tlog = self._tlog_fh = None
        # A serial radio that stops reading (USB buffer full, bridge busy)
        # would block a write forever, and with it the GCS heartbeat and
        # every command on this link. Time out instead; the send fails and
        # is reported.
        port = getattr(self.master, "port", None)
        if port is not None and hasattr(port, "write_timeout"):
            try:
                port.write_timeout = 1.0
            except Exception:
                pass
        self.running = True
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._hb_loop, daemon=True).start()

    def close(self):
        self.running = False
        try:
            self.master.close()
        except Exception:
            pass
        fh, self._tlog_fh = self._tlog_fh, None
        if fh is not None:
            try:
                fh.close()
            except Exception:
                pass

    def _record(self, msg):
        fh = self._tlog_fh
        if fh is None:
            return
        try:
            fh.write(struct.pack(">Q", int(time.time() * 1e6) & ~3) + msg.get_msgbuf())
        except (ValueError, OSError):    # closed under us, or the disk is full
            self._tlog_fh = None

    def send_raw(self, buf, target=0):
        """Pass an already-packed MAVLink message on (the formation relay
        forwards the leader's own position frames, its system ID intact).
        target: the drone it is for, so a DDL radios link sends it to that
        drone's radio only."""
        with self.lock:
            m = self.master
            if isinstance(m, MulticastLink):
                m._target = target
            m.write(bytes(buf))

    def send(self, fn):
        with self.lock:
            # pymavlink's serial write swallows a write error (printing
            # 'Device ... is dead') and carries on, so a radio that stopped
            # taking data would look like a successful send. Watch its flag.
            if hasattr(self.master, "portdead"):
                self.master.portdead = False
            fn(self.master.mav)
            if getattr(self.master, "portdead", False):
                raise OSError(f"{self.connection}: the port is not accepting data "
                              "(write timed out) - is the radio still reading?")

    def _hb_loop(self):
        while self.running:
            try:
                self.send(lambda mav: mav.heartbeat_send(
                    MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0,
                    MAV.MAV_STATE_ACTIVE))
            except (OSError, AttributeError, ValueError):
                pass
            time.sleep(1.0)

    # A link that opens but never receives anything (seen on the DDLmesh
    # bench, 2026-12-08: multicast link open, 0 msg/s, while Mission Planner
    # connected with UDPCI) gets one warning saying what to check for its
    # kind of link, instead of an empty fleet and no explanation.
    SILENT_WARN_S = 10.0

    def _silence_hint(self):
        c, s = self.connection, int(self.SILENT_WARN_S)
        if c.startswith("mcast:"):
            m = self.master
            if getattr(m, "bytes_in", 0) or getattr(m, "_ignored", None):
                return (f"Link {self.id}: data arrives on {m.group}:{m.port_no}, but none from the air "
                        f"radios listed ({', '.join(m.radios)}). Check their IPs, or leave Air radios "
                        "empty to take every radio.")
            if not m.radios and not m.learned:
                return (f"Link {self.id}: nothing received on port {m.port_no} in {s} s, and this link "
                        f"has not sent anything yet: Air radios is empty and no radio has been heard. "
                        f"Radios that wait to be contacted first (Mission Planner's UDPCI connects this "
                        f"way) need their IP in Air radios: enter the IP you type into Mission Planner's "
                        f"UDPCI, keep port {m.port_no}, close Mission Planner and add the link again. "
                        f"Also allow python.exe in the Windows firewall (Private AND Public).")
            return (f"Link {self.id}: nothing at all received on {m.group}:{m.port_no} in {s} s. "
                    f"Check: (1) Windows firewall - allow python.exe (Private AND Public networks); "
                    f"(2) the radios really multicast to this group - if Mission Planner connects with "
                    f"UDPCI, use 'UDP send to IP' with that IP and port instead; (3) PC IP {m.iface} is "
                    f"this PC's address on the radio network; (4) the radios send to this PC "
                    f"({m.iface}) on port {m.port_no} - that is received here too - and not to another "
                    f"address or port.")
        if c.startswith("udpout:"):
            return (f"Link {self.id}: no answer from {c[len('udpout:'):]} in {s} s, although this GCS "
                    f"sends to it every second. Check the IP and port (the same as in Mission Planner's "
                    f"UDPCI), disconnect Mission Planner, and allow python.exe in the Windows firewall.")
        if c.startswith("udpin:") or c.startswith("udp:"):
            port = c.rsplit(":", 1)[-1]
            return (f"Link {self.id}: nothing received on UDP port {port} in {s} s. Is the radio or "
                    f"bridge sending to this PC's IP, port {port}? Allow python.exe in the Windows "
                    f"firewall. If the radio waits to be contacted first (Mission Planner UDPCI), use "
                    f"'UDP send to IP'.")
        if c.startswith("tcp:"):
            return f"Link {self.id}: connected to {c[4:]}, but nothing received in {s} s."
        return (f"Link {self.id}: nothing received on {c} at {self.baud} baud in {s} s. Check the baud "
                f"rate (the radio's and the flight controller's SERIALn_BAUD), TX/RX wiring (TX to "
                f"RX), and that the radio is powered and joined (DDLmesh: LINK light green).")

    def _rx_loop(self):
        opened, warned = time.time(), False
        while self.running:
            if not warned and self.rx_count == 0 and time.time() - opened > self.SILENT_WARN_S:
                warned = True
                self.engine._event(None, "warning", self._silence_hint())
            try:
                msg = self.master.recv_match(blocking=True, timeout=1)
            except ConnectionResetError:
                continue
            except (OSError, AttributeError, ValueError):
                if self.running:
                    self.error = "link closed"
                break
            if msg is None or msg.get_type() == "BAD_DATA":
                continue
            self._record(msg)
            self.rx_count += 1
            self.last_rx = time.time()
            t0, n0 = self._rate_mark
            if self.last_rx - t0 >= 2.0:
                self.rate = (self.rx_count - n0) / (self.last_rx - t0)
                self._rate_mark = (self.last_rx, self.rx_count)
            try:
                self.engine._on_message(self, msg)
            except Exception as e:          # one bad message must not kill the link
                self.engine._event(None, "error", f"Message handling error: {e}")


class SwarmEngine:
    def __init__(self):
        self.links = {}
        self._next_link = 1
        self._llock = threading.Lock()
        self.vehicles = {}                   # sysid -> state dict
        self._vlock = threading.Lock()
        self._acks = {}                      # (sysid, cmd) -> (Event, box)
        self._params = {}                    # (sysid, name) -> (Event, box)
        self._wlock = threading.Lock()
        self.events = collections.deque(maxlen=500)
        self._eseq = 0
        self._others = set()                 # non-autopilot components noted
        # Last heartbeat from each non-autopilot device per system ID (a
        # telemetry radio such as an ESP32 bridge, a companion computer).
        # When a drone's flight controller goes silent but its own radio is
        # still heard, the fault is between the two, not on the radio link.
        self._radio_seen = {}                # sysid -> {comp: (time, text)}
        # Telemetry rates asked for, and when each message last arrived:
        # see _check_streams.
        self._stream_seen = {}               # sysid -> {msgid: time}
        self._stream_asked = {}              # sysid -> {msgid: (time, count)}
        # MAVLink packet sequence per (link, sysid, comp): see _check_seq.
        self._seqstat = {}
        self._warned_gcs_id = set()
        # Recent STATUSTEXT per drone, so a refused command can carry the
        # drone's own reason ("Arm: Need Position Estimate").
        self._texts = collections.defaultdict(lambda: collections.deque(maxlen=20))
        # Mission transfers: one at a time per drone, each with its own queue
        # of the mission messages that drone sends.
        self._mq = {}
        self._mlocks = collections.defaultdict(threading.Lock)
        # Flight-controller uptime per drone, to catch restarts: see
        # _check_uptime. And when this GCS itself asked for a reboot.
        self._uptime = {}
        self._reboot_asked = {}
        self._fault_warned = set()
        # A system ID just given up by Set ID: ignore stray heartbeats under
        # it for a moment, so the renumbered drone does not reappear twice.
        self._forgotten = {}
        # Heartbeats that disagree with a drone's own (component, type), and
        # IDs a garbled heartbeat was reported for: see _on_heartbeat.
        self._odd_hb = {}
        self._link_req_t = {}                # link id -> last paced stream request
        # Formation flight: None, or {"leader", "followers": {sysid: offset},
        # "shape", "spacing", "height_step", "relay", "relayed", "t0"}.
        self._formation = None
        self._malformed_warned = set()
        # Keeping the drones apart (swarm_spacing.py): drones the guard has
        # stopped or moved {sysid: {"set", "prev", "t", "clear", "other"}},
        # commands still running, the last command per drone, pairs it may
        # not move (warned once), take-off heights still being climbed to,
        # a staged take-off to stop (RTL / LAND / Disarm pressed).
        self._guard = {}
        self._guard_busy = set()
        self._guard_last = {}
        self._guard_warned = {}
        self._guard_t = 0.0
        self._guard_on = None
        self._climb_to = {}
        self._staged_stop = threading.Event()
        self._staged_running = False
        # ADS-B traffic for the drones' own avoidance: per link (and radio)
        # when it was last sent, and routes already warned about.
        self._traffic_t = {}
        self._traffic_warned = set()
        self._traffic_sent = 0
        self._packer = MAV.MAVLink(None, srcSystem=GCS_SOURCE_SYSTEM, srcComponent=0)
        self._pack_lock = threading.Lock()

    # ---------------------------------------------------------------- links
    def add_link(self, connection, baud=57600):
        """Open a link. Vehicles on it appear as their heartbeats arrive.

        Safe to call from several threads at once. The link gets its ID, and
        is registered, BEFORE its receive thread starts: links opened in
        parallel once shared an ID, so one overwrote the other and its
        drones were credited to the wrong link - commands to them would have
        gone out on the wrong radio. And a heartbeat arriving before
        registration found no link to request that drone's telemetry on."""
        with self._llock:
            lid = self._next_link
            self._next_link += 1
            lk = SwarmLink(self, lid, connection, baud)
            self.links[lid] = lk
        try:
            lk.open()                        # raises if the port cannot open
        except Exception:
            with self._llock:
                self.links.pop(lid, None)
            raise
        self._event(None, "info", f"Link {lid} opened: {connection}")
        if lk.tlog is not None:
            self._event(None, "info", f"Link {lid}: recording everything it receives to "
                                      f"{lk.tlog} (send this file with a fault report)")
        return lid

    def remove_link(self, link_id):
        lk = self.links.pop(link_id, None)
        if lk is not None:
            lk.close()
            self._event(None, "info", f"Link {link_id} closed: {lk.connection}")
        # Its drones stay on screen (LOST). Forget an ID conflict found on it,
        # so after the IDs are fixed the link can be added again and checked
        # afresh - a conflict that is still there is found again in seconds.
        with self._vlock:
            for v in self.vehicles.values():
                if v["link_id"] == link_id:
                    v["conflict"] = False
        for key in [k for k in self._seqstat if k[0] == link_id]:
            self._seqstat.pop(key, None)

    def shutdown(self):
        for lid in list(self.links):
            self.remove_link(lid)

    # ------------------------------------------------------------- snapshot
    def snapshot(self, lost_after=5.0):
        now = time.time()
        with self._vlock:
            vs = [dict(v) for v in self.vehicles.values()]
        for v in vs:
            v["hb_age"] = now - v["last_hb"]
            v["link_state"] = link_state(v, now, lost_after)
            seen = self._radio_seen.get(v["sysid"], {})
            v["radio_age"] = (now - max(t for t, _ in seen.values())) if seen else None
            lk = self.links.get(v["link_id"])
            v["link_name"] = lk.connection if lk else "closed"
        links = []
        for lk in self.links.values():
            n = sum(1 for v in vs if v["link_id"] == lk.id)
            links.append({"id": lk.id, "connection": lk.connection,
                          "vehicles": n, "rate": round(lk.rate, 1),
                          "rx_age": (now - lk.last_rx) if lk.last_rx else None,
                          "error": lk.error})
        return {"vehicles": sorted(vs, key=lambda v: v["sysid"]), "links": links,
                "formation": self._formation_status({v["sysid"]: v for v in vs}),
                "spacing": self.spacing_status()}

    def events_since(self, seq):
        return [e for e in list(self.events) if e["seq"] > seq]

    def _event(self, sysid, severity, text):
        self._eseq += 1
        self.events.append({"seq": self._eseq, "time": time.time(),
                            "sysid": sysid, "severity": severity, "text": text})

    # -------------------------------------------------------------- receive
    def _on_message(self, link, msg):
        t = msg.get_type()
        sid, comp = msg.get_srcSystem(), msg.get_srcComponent()
        if t == "HEARTBEAT":
            if msg.type == MAV.MAV_TYPE_GCS:
                return
            if not self._heartbeat_well_formed(msg):
                # A MAV_TYPE / autopilot no MAVLink device uses: a packet the
                # radio garbled that still passed the checksum (seen over
                # LoRa: "type 74" under drone 2's ID). Taken seriously it
                # blocked drone 2 as a duplicate ID, and under an unused ID
                # it would add a phantom drone.
                if sid not in self._malformed_warned:
                    self._malformed_warned.add(sid)
                    self._event(sid, "info",
                                f"Ignored a garbled heartbeat on link {link.id} "
                                f"({describe_heartbeat(msg)}, autopilot {msg.autopilot}) "
                                "- a damaged radio packet, not a vehicle")
                return
            if not is_autopilot_heartbeat(msg):
                self._radio_seen.setdefault(sid, {})[comp] = (time.time(), describe_heartbeat(msg))
                key = (link.id, sid, comp)
                if key not in self._others:
                    self._others.add(key)
                    self._event(sid, "info",
                                f"Also on link {link.id}: {describe_heartbeat(msg)} "
                                "- not a flight controller, ignored")
                    if sid == GCS_SOURCE_SYSTEM and sid not in self._warned_gcs_id:
                        self._warned_gcs_id.add(sid)
                        self._event(None, "warning",
                                    f"A device on link {link.id} ({describe_heartbeat(msg)}) uses "
                                    f"system ID {sid}, the same as this GCS. ArduPilot counts any "
                                    f"heartbeat from its GCS ID as the GCS, so after Apply fail-safe a "
                                    f"drone may keep hearing 'the GCS' from this device even if the "
                                    f"GCS itself stops. Give that device another system ID if its "
                                    f"firmware allows.")
                return
            if time.time() < self._forgotten.get(sid, 0):
                return
            # Every drone ever heard on this link can hear what is sent on
            # it: traffic about a drone is never sent where it can reach
            # that drone itself (see traffic_tick).
            heard = getattr(link, "heard", None)
            if heard is not None:
                heard.add(sid)
            self._on_heartbeat(link, msg, sid, comp)
            self._check_seq(link, msg, sid, comp)
            return
        with self._vlock:
            v = self.vehicles.get(sid)
        if v is not None and comp == v["comp"]:
            self._check_seq(link, msg, sid, comp)
        if v is None or comp != v["comp"]:
            if t in ("COMMAND_ACK", "PARAM_VALUE") or t in self._MISSION_MSGS:
                pass                       # still route answers below
            else:
                return
        if v is not None and comp == v["comp"]:
            self._stream_seen.setdefault(sid, {})[msg.get_msgId()] = time.time()
        boot_ms = getattr(msg, "time_boot_ms", None)
        if boot_ms is not None and v is not None and comp == v["comp"]:
            self._check_uptime(v, boot_ms)
        if t == "GLOBAL_POSITION_INT":
            v.update(lat=msg.lat / 1e7, lon=msg.lon / 1e7,
                     alt_rel=msg.relative_alt / 1000.0, alt_amsl=msg.alt / 1000.0,
                     vn=msg.vx / 100.0, ve=msg.vy / 100.0, pos_t=time.time(),
                     heading=msg.hdg / 100.0 if msg.hdg != 65535 else v.get("heading"))
            f = self._formation
            if f and f["relay"] and sid == f["leader"]:
                self._relay_leader(msg, f)
        elif t == "VFR_HUD":
            v.update(gs=msg.groundspeed, climb=msg.climb, throttle=msg.throttle,
                     airspeed=msg.airspeed)
        elif t == "SYS_STATUS":
            volts = msg.voltage_battery / 1000.0
            present = BATTERY_PRESENT_MIN_V <= volts < BATTERY_NOT_MEASURED_V
            if present:
                # Averaged over a few seconds, so a short sag on a punch-out
                # does not raise the per-cell alarm; the highest reading
                # (close to the resting voltage) gives the cell count.
                avg = v.get("batt_v_avg")
                v["batt_v_avg"] = volts if avg is None else avg + 0.35 * (volts - avg)
                v["batt_v_max"] = max(v.get("batt_v_max") or 0.0, volts)
            v.update(batt_present=present, batt_v=volts if present else None,
                     batt_pct=msg.battery_remaining if present else None,
                     batt_a=(msg.current_battery / 100.0
                             if present and msg.current_battery >= 0 else None))
        elif t == "GPS_RAW_INT":
            v.update(gps_fix=msg.fix_type, sats=msg.satellites_visible,
                     hdop=msg.eph / 100.0 if msg.eph != 65535 else None)
        elif t == "EKF_STATUS_REPORT":
            v["ekf_ok"] = (msg.flags & _EKF_HEALTHY_BITS) == _EKF_HEALTHY_BITS
        elif t == "EXTENDED_SYS_STATE":
            v.update(landed=msg.landed_state, vtol_state=msg.vtol_state)
        elif t == "HOME_POSITION":
            v["home"] = (msg.latitude / 1e7, msg.longitude / 1e7, msg.altitude / 1000.0)
        elif t == "STATUSTEXT":
            self._texts[sid].append((time.time(), msg.text))
            self._event(sid, "vehicle", msg.text)
            self._check_fault_text(sid, msg.text)
        elif t == "COMMAND_ACK":
            self._fulfil(self._acks, (sid, msg.command), msg.result)
        elif t == "PARAM_VALUE":
            self._fulfil(self._params, (sid, msg.param_id), msg.param_value)
        if t in self._MISSION_MSGS:
            q = self._mq.get(sid)
            if q is not None:
                q.put(msg)

    # Two flight controllers left on the same system ID (the default 1) and
    # on the same link look like ONE drone: same ID, same component, same
    # type, so the heartbeat checks cannot tell them apart. Seen on real
    # hardware: two drones on one ESP32 ground station, one card, and 'Arm
    # drone 1' armed both.
    #
    # Every sign has to hold up on a poor radio too. Seen on real hardware
    # (2026-12-02): three drones, each on its OWN ID, on one LoRa ground
    # module carrying ~3 messages a second in all. The old test - the packet
    # counter (0-255) stepping "backwards" in >= 10 % of packets - flagged
    # drones 1 and 3 and blocked them. Such a radio keeps short runs of
    # packets with seconds of dropped output between them and sends runs
    # back to back, so two packets arriving together can be 129-255 apart in
    # the drone's counter, which modulo 256 IS a backward step. So the
    # counter is now only compared between packets that the drone's own
    # uptime clock (time_boot_ms) puts less than SEQ_SAME_MS apart: no
    # flight controller sends 129 packets in half a second, however much the
    # radio lost. The signs, any one is enough:
    #   * two uptime clocks: time_boot_ms falls more than CLOCK_SPLIT_MS
    #     below the highest seen, then comes back up, again and again (one
    #     sender's clock only goes forward; a restart drops it once, and it
    #     stays down);
    #   * the counter repeats or steps back between two packets sent less
    #     than SEQ_SAME_MS apart by the clock, in >= SEQ_BACK_RATIO of them
    #     (two drones switched on together share a clock, but not a counter);
    #   * the same packet number and message with different contents, sent
    #     less than SEQ_SAME_MS apart and received less than CLASH_RX_S apart,
    #     in at least CLASH_RATIO of the time-stamped packets over
    #     CLASH_WINDOW_S (switched on together, counting in lockstep, twins
    #     clash on most packets). Seen on the LoRa bench (2026-12-03): three
    #     such clashes in a minute flagged drones 1 and 3. A drone that
    #     restarts sends the same numbers at the same uptimes again (hence
    #     the receive-time limit), and a radio that rebuilds frames can pass
    #     on a damaged copy with a fresh checksum (one clash now and then,
    #     never most packets);
    #   * more than 1.5 heartbeats a second over HB_WINDOW_S (ArduPilot
    #     sends one a second per link; a queue releasing held-back heartbeats
    #     cannot keep that up for 30 s).
    # A repeat (same number, message and field values, however it is framed:
    # MAVLink 1 or 2, trailing zeros) is a duplicating radio, not a second
    # aircraft, and is ignored.
    SEQ_SAME_MS = 500           # sent this close together by the drone's clock
    SEQ_WINDOW = 40             # clock-checked counter steps per verdict
    SEQ_BACK_RATIO = 0.10       # two interleaved senders give far more
    SEQ_BACK_MIN = 3
    CLASH_MIN = 5               # same number, different content ...
    CLASH_RATIO = 0.25          # ... in this share of time-stamped packets ...
    CLASH_WINDOW_S = 30.0       # ... over this time
    CLASH_RX_S = 2.0            # the two copies arrived this close together
    CLOCK_SPLIT_MS = 1000       # one clock this far below the other
    CLOCK_RETURNS = 6           # back up to the higher clock this often ...
    CLOCK_WINDOW_S = 60.0       # ... within this time
    CLOCK_SETTLE_S = 5.0        # only the lower clock for this long: a restart
    HB_WINDOW_S, HB_MAX = 30.0, 45   # > 1.5 heartbeats/s from one ID
    REPEAT_KEEP = 240           # packets remembered to spot exact repeats

    def _check_seq(self, link, msg, sid, comp):
        key = (link.id, sid, comp)
        st = self._seqstat.get(key)
        if st is None:
            st = self._seqstat[key] = {
                "n": 0, "back": 0, "seen": collections.OrderedDict(),
                "prev": None, "hb": collections.deque(),
                "hi": None, "low_since": None, "low_ms": None,
                "returns": collections.deque(),
                "stamped": collections.deque(), "clashes": collections.deque()}
        now = time.time()
        seq = msg.get_seq()
        tag = (seq, msg.get_msgId())
        content = self._content(msg)
        boot = getattr(msg, "time_boot_ms", None)
        if boot is not None and not isinstance(boot, int):
            boot = None
        old = st["seen"].get(tag)
        if old is not None and old[0] == content:
            return                          # a repeat: the radio, not a second aircraft
        # Another copy of a packet already seen - same number, same message,
        # sent at the same uptime - but not the same contents: a twin's, or
        # a damaged repeat. Counted as a clash below; it says nothing about
        # the counter or the clock (a late copy is not a second clock).
        copy = (boot is not None and old is not None and old[1] is not None
                and abs(boot - old[1]) < self.SEQ_SAME_MS)
        if boot is not None:
            st["stamped"].append(now)
            if copy and now - old[2] < self.CLASH_RX_S:
                st["clashes"].append((now, f"{msg.get_type()} #{seq} sent at uptime "
                                           f"{old[1] / 1000:.3f} s and {boot / 1000:.3f} s"))
        if not copy:
            st["seen"][tag] = (content, boot, now)
        st["seen"].move_to_end(tag)
        while len(st["seen"]) > self.REPEAT_KEEP:
            st["seen"].popitem(last=False)
        why = None
        if msg.get_type() == "HEARTBEAT":
            hb = st["hb"]
            hb.append(now)
            while hb and now - hb[0] > self.HB_WINDOW_S:
                hb.popleft()
            if len(hb) > self.HB_MAX:
                why = (f"{len(hb)} heartbeats in {self.HB_WINDOW_S:.0f} s, one aircraft "
                       f"sends {self.HB_WINDOW_S:.0f}")
        if boot is not None and not copy:
            prev = st["prev"]
            if (prev is not None and abs(boot - prev[1]) < self.SEQ_SAME_MS
                    and now - prev[2] < self.CLASH_RX_S):
                # Forward by 1..128 is one sender (with losses); the same
                # number again (a different message) or any step back is not.
                d = (seq - prev[0]) % 256
                st["n"] += 1
                if d == 0 or d >= 129:
                    st["back"] += 1
            st["prev"] = (seq, boot, now)
            if why is None:
                why = self._check_clock(st, boot, now)
        for q in (st["stamped"], st["clashes"]):
            while q and now - (q[0] if q is st["stamped"] else q[0][0]) > self.CLASH_WINDOW_S:
                q.popleft()
        nc, ns = len(st["clashes"]), len(st["stamped"])
        if why is None and nc >= self.CLASH_MIN and nc >= self.CLASH_RATIO * ns:
            why = (f"the same packet numbers arrive with different contents: {nc} of {ns} "
                   f"time-stamped packets in {self.CLASH_WINDOW_S:.0f} s, e.g. "
                   f"{st['clashes'][-1][1]}")
        if why is None and st["n"] >= self.SEQ_WINDOW:
            ratio = st["back"] / st["n"]
            if ratio >= self.SEQ_BACK_RATIO and st["back"] >= self.SEQ_BACK_MIN:
                why = (f"their packet counters interleave ({ratio:.0%} of packets sent "
                       f"within {self.SEQ_SAME_MS} ms of each other repeat or jump backwards)")
        if st["n"] >= self.SEQ_WINDOW:
            st["n"] = st["back"] = 0
        if why is None:
            return
        with self._vlock:
            v = self.vehicles.get(sid)
            if v is None or v["conflict"]:
                return
            v["conflict"] = True
        self._event(sid, "error",
                    f"Drone {sid}: TWO flight controllers are sending as system ID {sid} on "
                    f"link {link.id} ({why}). They show as one card and a command reaches "
                    f"both. Commands to {sid} are blocked. Give each drone its own ID: power "
                    f"only ONE of them, remove this link and add it again, tick that drone and "
                    f"press Set ID (SWARM READINESS). Or set MAV_SYSID (SYSID_THISMAV before "
                    f"ArduPilot 4.7) on each drone by itself and reboot it.")

    @staticmethod
    def _content(msg):
        """A message's field values, independent of how it was framed."""
        try:
            return repr([getattr(msg, f) for f in msg.get_fieldnames()])
        except Exception:
            try:
                return bytes(msg.get_payload() or b"")
            except Exception:
                return b""

    def _check_clock(self, st, boot, now):
        """Two uptime clocks under one ID: see _check_seq. Returns why, or None."""
        if st["hi"] is None or boot >= st["hi"] - self.CLOCK_SPLIT_MS:
            if st["low_since"] is not None:          # back on the higher clock
                st["returns"].append(now)
                st["low_since"] = None
            st["hi"] = boot if st["hi"] is None else max(st["hi"], boot)
        else:
            if st["low_since"] is None:
                st["low_since"] = now
            st["low_ms"] = boot
            if now - st["low_since"] > self.CLOCK_SETTLE_S:
                # Only the lower clock for a while: the drone restarted (or
                # the other sender went quiet). Follow the new clock.
                st["hi"], st["low_since"] = boot, None
        r = st["returns"]
        while r and now - r[0] > self.CLOCK_WINDOW_S:
            r.popleft()
        if len(r) >= self.CLOCK_RETURNS:
            return (f"two uptime clocks: messages switch back and forth between a flight "
                    f"controller running {st['hi'] / 1000:.0f} s and one running "
                    f"{(st['low_ms'] or 0) / 1000:.0f} s, {len(r)} times in "
                    f"{self.CLOCK_WINDOW_S:.0f} s")
        return None

    # Waiters: {key: [(Event, box), ...]}. A LIST per key, because two jobs
    # can wait for the same answer at once (two readiness checks reading the
    # same parameter of the same drone). With one slot per key the second
    # wait replaced the first, which then timed out: the readiness table
    # showed "not read" for parameters the drone had answered.
    # A flight controller that restarts by itself (a brown-out, a loose
    # power lead, a watchdog reset) keeps its system ID, so its card simply
    # carries on - and the restart went unnoticed. Seen on real hardware:
    # one drone of three rebooting every ~33 s on the bench. Every
    # time-stamped message carries the FC's uptime (time_boot_ms); it only
    # goes back to zero when the FC starts again. Confirmed only when the
    # uptime stays low for RESTART_CONFIRM messages over RESTART_HOLD_S, so
    # messages arriving out of order, or two FCs on one ID (two clocks),
    # are not taken for a restart.
    RESTART_DROP_MS = 3000
    RESTART_CONFIRM = 3
    RESTART_HOLD_S = 1.5
    RESTART_WINDOW_S = 300.0
    ASKED_REBOOT_S = 120.0

    def _check_uptime(self, v, boot_ms):
        sid = v["sysid"]
        now = time.time()
        st = self._uptime.get(sid)
        if st is None:
            st = self._uptime[sid] = {"hi": boot_ms, "pend": 0, "pend_t": 0.0,
                                      "armed": v.get("armed")}
            return
        if boot_ms >= st["hi"] - self.RESTART_DROP_MS:
            st["hi"] = max(st["hi"], boot_ms)
            st["pend"] = 0
            st["armed"] = v.get("armed")
            return
        if st["pend"] == 0:
            st["pend_t"] = now
        st["pend"] += 1
        if (st["pend"] < self.RESTART_CONFIRM or now - st["pend_t"] < self.RESTART_HOLD_S
                or v.get("conflict") or self._two_clocks_seen(sid, now)):
            return
        was_s, was_armed = st["hi"] / 1000.0, st["armed"]
        st.update(hi=boot_ms, pend=0, armed=v.get("armed"))
        self._on_restart(v, was_s, was_armed)

    def _two_clocks_seen(self, sid, now):
        """The uptime has lately gone back UP to an older clock under this ID:
        two flight controllers (being confirmed by _check_seq), not a restart."""
        for key, st in list(self._seqstat.items()):
            if key[1] == sid and st["returns"] and now - st["returns"][-1] < self.CLOCK_WINDOW_S:
                return True
        return False

    def _on_restart(self, v, was_s, was_armed):
        sid = v["sysid"]
        now = time.time()
        ran = f"{was_s / 60:.0f} min" if was_s >= 120 else f"{was_s:.0f} s"
        if now - self._reboot_asked.get(sid, 0) < self.ASKED_REBOOT_S:
            self._event(sid, "notice", f"Drone {sid} restarted, as asked (it had run {ran}).")
        else:
            times = [t for t in v.get("restart_times", ()) if now - t < self.RESTART_WINDOW_S]
            times.append(now)
            v["restart_times"] = tuple(times)
            again = (f" That is {len(times)} restarts in {self.RESTART_WINDOW_S / 60:.0f} min - "
                     "do not fly it." if len(times) > 1 else "")
            self._event(sid, "error" if was_armed or len(times) > 1 else "warning",
                        f"Drone {sid}: its flight controller RESTARTED after running {ran}"
                        + (" - it was ARMED" if was_armed else "")
                        + ". This GCS did not ask for it." + again
                        + " If nobody switched it off and on, check its power: battery, power "
                        "module or BEC, the FC's power lead, and anything powered from the FC "
                        "(an ESP32 on a TELEM 5 V pin can pull it down when it transmits). A "
                        "software fault shows as 'WDG' or 'Internal errors' in its messages.")
        # A restart forgets the telemetry rates this GCS asked for.
        self._request_streams(v)

    _FAULT_WORDS = ("wdg", "watchdog", "internal error", "crashdump", "crash dump")

    def _check_fault_text(self, sid, text):
        low = text.lower()
        if not any(w in low for w in self._FAULT_WORDS):
            return
        key = (sid, low.split(":")[0][:24])
        if key in self._fault_warned:
            return
        self._fault_warned.add(key)
        self._event(sid, "error",
                    f"Drone {sid} reports a flight-controller software fault ('{text}'): a "
                    "watchdog reset or an internal error. Do not fly it. Download its onboard "
                    "log (and crash_dump.bin, if there is one) and check the ArduPilot "
                    "'Independent Watchdog and Crash Dump' page.")

    # --------------------------------------------------------- system IDs
    # Drones on one shared radio must each have their own MAVLink system ID,
    # and a drone new from the box is always 1. Set ID renumbers ONE flight
    # controller from the Swarm window. It is refused while two FCs report
    # the same ID: a parameter written to an ID reaches every FC using it,
    # so with two on, both would change.
    SETID_MIN_HB = 5
    SETID_WAIT_S = 3.0
    SETID_HOLD_S = 8.0

    def set_system_id(self, sysid, new_id):
        v, lk = self._target(sysid)           # refused while ID CONFLICT
        new_id = int(new_id)
        if not 1 <= new_id <= 250:
            raise ValueError("a drone's system ID must be 1-250 (251-255 are for ground stations)")
        if new_id == sysid:
            raise ValueError(f"drone {sysid} already has system ID {sysid}")
        with self._vlock:
            taken = new_id in self.vehicles
        if taken:
            raise ValueError(f"system ID {new_id} is already used by drone {new_id} - pick a free one")
        if v["armed"]:
            raise ValueError("disarm it first")
        if v["hb_count"] < self.SETID_MIN_HB:
            raise ValueError("wait a few seconds after it appears, so the GCS can check "
                             "that only one flight controller uses this ID")
        name = next((n for n in ("MAV_SYSID", "SYSID_THISMAV")
                     if self.param_get(sysid, n) is not None), None)
        if name is None:
            return {"accepted": False,
                    "result": "could not read MAV_SYSID or SYSID_THISMAV - check the link, try again"}
        v, lk = self._target(sysid)           # a second FC may have appeared meanwhile
        # ArduPilot 4.7+ takes the new ID at once and answers under it;
        # older firmware answers under the old ID and needs a reboot.
        keys = [(sysid, name), (new_id, name)]
        waits = [self._wait_add(self._params, k) for k in keys]
        got = None
        try:
            for _ in range(2):
                lk.send(lambda mav: mav.param_set_send(
                    sysid, v["comp"], name.encode(), float(new_id), MAV.MAV_PARAM_TYPE_REAL32))
                end = time.time() + self.SETID_WAIT_S
                while got is None and time.time() < end:
                    for (s, _), (ev, box) in zip(keys, waits):
                        if ev.is_set():
                            got = (s, box[0])
                            break
                    with self._vlock:
                        if got is None and new_id in self.vehicles:
                            got = (new_id, float(new_id))      # its reply was lost
                    time.sleep(0.05)
                if got is not None:
                    break
        finally:
            for k, (ev, _) in zip(keys, waits):
                self._wait_drop(self._params, k, ev)
        if got is None:
            return {"accepted": False, "result": f"no reply to {name} = {new_id} - nothing confirmed, "
                                                 "check the drone and try again"}
        who, val = got
        if abs(val - new_id) > 0.5:
            return {"accepted": False, "result": f"the drone kept {name} = {val:g}"}
        if who == new_id:
            self._forget(sysid)
            self._event(new_id, "notice", f"Drone {sysid} is now drone {new_id} "
                                          f"({name} = {new_id}, saved on the drone).")
            return {"accepted": True, "result": f"{name} = {new_id}: it is now drone {new_id}"}
        now = time.time()
        self._reboot_asked[sysid] = self._reboot_asked[new_id] = now
        rb = self.command_long(sysid, MAV.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [1])
        if not rb["accepted"]:
            return {"accepted": False, "result": f"{name} = {new_id} saved, but the reboot was "
                                                 f"{rb['result']}: switch the drone off and on"}
        self._forget(sysid)
        self._event(new_id, "notice", f"Drone {sysid}: {name} = {new_id} saved, rebooting - it comes "
                                      f"back as drone {new_id} in about 15 s.")
        return {"accepted": True, "result": f"{name} = {new_id} saved; rebooting, it returns as "
                                            f"drone {new_id}"}

    def _forget(self, sysid):
        """Drop a drone that now answers under another system ID."""
        self._forgotten[sysid] = time.time() + self.SETID_HOLD_S
        with self._vlock:
            self.vehicles.pop(sysid, None)
        for key in [k for k in self._seqstat if k[1] == sysid]:
            self._seqstat.pop(key, None)
        self._uptime.pop(sysid, None)
        self._stream_seen.pop(sysid, None)
        self._stream_asked.pop(sysid, None)

    def _wait_add(self, table, key):
        ev, box = threading.Event(), []
        with self._wlock:
            table.setdefault(key, []).append((ev, box))
        return ev, box

    def _wait_drop(self, table, key, ev):
        with self._wlock:
            lst = [w for w in table.get(key, []) if w[0] is not ev]
            if lst:
                table[key] = lst
            else:
                table.pop(key, None)

    def _fulfil(self, table, key, value):
        with self._wlock:
            waiters = list(table.get(key, []))
        for ev, box in waiters:
            box.append(value)
            ev.set()

    ODD_HB_MIN, ODD_HB_WINDOW_S = 3, 60.0

    def _odd_heartbeat_repeats(self, sid, comp, mav_type, now):
        times = self._odd_hb.setdefault((sid, comp, mav_type), collections.deque())
        times.append(now)
        while times and now - times[0] > self.ODD_HB_WINDOW_S:
            times.popleft()
        return len(times) >= self.ODD_HB_MIN

    @staticmethod
    def _heartbeat_well_formed(msg):
        """False for a MAV_TYPE or autopilot number that MAVLink does not define."""
        for enum, value in (("MAV_TYPE", msg.type), ("MAV_AUTOPILOT", msg.autopilot)):
            entry = MAV.enums[enum].get(value)
            if entry is None or entry.name.endswith("_ENUM_END"):
                return False
        return True

    def _on_heartbeat(self, link, msg, sid, comp):
        now = time.time()
        with self._vlock:
            v = self.vehicles.get(sid)
            if v is None:
                fam = vehicle_family(msg.type)
                v = {"sysid": sid, "comp": comp, "link_id": link.id,
                     "mav_type": msg.type, "family": fam,
                     "interface": INTERFACE_FOR_FAMILY.get(fam),
                     "mode": None, "armed": False, "last_hb": now, "hb_count": 0,
                     "conflict": False, "lat": None, "lon": None,
                     "alt_rel": None, "alt_amsl": None, "heading": None,
                     "gs": None, "climb": None, "throttle": None, "airspeed": None,
                     "batt_present": None, "batt_v": None, "batt_pct": None,
                     "batt_a": None, "gps_fix": None, "sats": None, "hdop": None,
                     "ekf_ok": None, "landed": None, "vtol_state": None,
                     "home": None, "first_seen": now}
                self.vehicles[sid] = v
                new = True
            else:
                new = False
                other_link = link.id != v["link_id"]
                own_fresh = now - v["last_hb"] < LINK_STALE_S
                odd = comp != v["comp"] or msg.type != v["mav_type"]
                if odd or (other_link and own_fresh and v["hb_count"] > 1):
                    # A different component or airframe type under this ID
                    # must keep coming before it counts as a second flight
                    # controller (which sends one a second): a single
                    # garbled packet is not one.
                    if odd and not self._odd_heartbeat_repeats(sid, comp, msg.type, now):
                        return
                    if not v["conflict"]:
                        v["conflict"] = True
                        self._event(sid, "error",
                                    f"Drone {sid}: a second flight controller reports "
                                    f"system ID {sid} ({describe_heartbeat(msg)} on "
                                    f"link {link.id}). Commands to it are blocked - "
                                    "give each drone its own MAV_SYSID.")
                    return
                if other_link:          # its own link went quiet: fail over
                    self._event(sid, "warning",
                                f"Drone {sid}: now heard on link {link.id}")
                    v["link_id"] = link.id
        v.update(mode=mavutil.mode_string_v10(msg),
                 armed=bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED),
                 last_hb=now, hb_count=v["hb_count"] + 1)
        if not new and not v["conflict"]:
            self._check_streams(v, now)
        if new:
            iface = INTERFACE_NAMES.get(v["interface"])
            if iface is None:
                self._event(sid, "warning",
                            f"Drone {sid} on link {link.id} is a {not_in_swarm(v['family'])}: "
                            "shown on the map and in the alarms, but it gets no swarm commands "
                            "or missions. Fly it from the main screen.")
            else:
                self._event(sid, "notice", f"Drone {sid} joined on link {link.id}: "
                                           f"{iface} ({describe_heartbeat(msg)})")
            # Telemetry only (position, battery ...), so even a drone kept
            # out of the swarm shows on the map and in the separation alarm.
            self._request_streams(v)

    # The telemetry rates are asked for once at join, and nothing confirms
    # them. On a lossy shared radio one of those requests can be lost, and
    # that message then never comes: seen in 4 of 6 runs on a link losing 3 %
    # (like ESP-NOW without retries) - a drone without GPS_RAW_INT or
    # EKF_STATUS_REPORT never looks ready, so Arm is refused for good. A
    # flight controller that restarts forgets every rate in the same way.
    # So each requested message is watched: one that has not arrived for
    # STREAM_STALE_S (or three of its own intervals) is asked for again, on
    # its own, every STREAM_RETRY_S at first and then every STREAM_SLOW_S
    # (a message the drone cannot send - HOME_POSITION before it has a home
    # - costs one small request then).
    STREAM_STALE_S = 4.0
    STREAM_RETRY_S = 5.0
    STREAM_SLOW_S = 30.0
    STREAM_FAST_TRIES = 6
    # A slow radio is usually half-duplex (LoRa): while the ground module
    # sends, it hears nothing, and each request also costs a COMMAND_ACK on
    # the way down. Seen on the LoRa bench (2026-12-03, ~3 msg/s for three
    # drones): messages "missing" only because the link is slow were asked
    # for again ~30 times a minute, and every drone went LINK LOST together
    # every 12-14 s. On a link slower than SLOW_LINK_RATE, re-requests go one
    # at a time, at most one every SLOW_LINK_GAP_S.
    SLOW_LINK_RATE = 20.0       # messages a second, all drones on the link
    SLOW_LINK_GAP_S = 5.0

    def _request_streams(self, v):
        for msg_id, us in STREAM_INTERVALS_US.items():
            if not self._request_stream(v, msg_id, us):
                return

    def _request_stream(self, v, msg_id, us):
        asked = self._stream_asked.setdefault(v["sysid"], {})
        n = asked.get(msg_id, (0.0, 0))[1]
        asked[msg_id] = (time.time(), n + 1)
        lk = self.links.get(v["link_id"])
        if lk is None:
            return False
        try:
            lk.send(lambda mav: mav.command_long_send(
                v["sysid"], v["comp"], MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, us, 0, 0, 0, 0, 0))
            return True
        except (OSError, AttributeError, ValueError):
            return False

    def _check_streams(self, v, now):
        seen = self._stream_seen.get(v["sysid"], {})
        asked = self._stream_asked.get(v["sysid"], {})
        lk = self.links.get(v["link_id"])
        rate = getattr(lk, "rate", 0.0) or 0.0
        slow = lk is not None and 0 < rate < self.SLOW_LINK_RATE
        if slow and now - self._link_req_t.get(lk.id, 0.0) < self.SLOW_LINK_GAP_S:
            return
        for msg_id, us in STREAM_INTERVALS_US.items():
            last = seen.get(msg_id, v["first_seen"])
            if now - last <= max(self.STREAM_STALE_S, 3 * us / 1e6):
                if msg_id in seen and asked.get(msg_id, (0, 0))[1] > 1:
                    asked[msg_id] = (asked[msg_id][0], 1)      # flowing again: back to fast retries
                continue
            t, n = asked.get(msg_id, (0.0, 0))
            wait = self.STREAM_RETRY_S if n <= self.STREAM_FAST_TRIES else self.STREAM_SLOW_S
            if now - t > wait:
                self._request_stream(v, msg_id, us)
                if slow:
                    self._link_req_t[lk.id] = now
                    return

    # ------------------------------------------------------------- commands
    def _target(self, sysid):
        with self._vlock:
            v = self.vehicles.get(sysid)
            v = dict(v) if v else None
        if v is None:
            raise ValueError(f"Drone {sysid} is not in the fleet")
        if v["conflict"]:
            raise ValueError(f"Drone {sysid}: duplicate system ID - command refused")
        if v["interface"] is None:
            raise ValueError(f"Drone {sysid}: {not_in_swarm(v['family'])} - command refused")
        lk = self.links.get(v["link_id"])
        if lk is None:
            raise ValueError(f"Drone {sysid}: its link is closed")
        return v, lk

    # A radio link that drops packets (ESP-NOW near the edge of range, a
    # busy shared channel) loses replies as well as commands. Before this,
    # a lost COMMAND_ACK was reported as "FAILED (TIMEOUT_NO_ACK)" even when
    # the drone had obeyed - seen in the ESP-NOW flight test, where Auto
    # took effect but the log said FAILED. Now:
    #   * a command the drone can safely receive twice (mode change, arm,
    #     disarm) is sent again once when no reply comes, with the MAVLink
    #     confirmation field counting up, as the protocol intends;
    #   * if there is still no reply, the drone's own reported state decides:
    #     mode / armed state from its heartbeat, climbing for a takeoff.
    #     Only when that state shows the command did NOT happen is it FAILED.
    #   * a refusal carries the drone's own reason, from its STATUSTEXT.
    CONFIRM_WAIT_S = 2.5        # heartbeats come at 1 Hz; allow two to arrive
    REASON_WAIT_S = 0.8         # a refusal's STATUSTEXT can trail its ACK

    def command_long(self, sysid, cmd, params, timeout=ACK_TIMEOUT_S, resends=0):
        """COMMAND_LONG to one vehicle; blocks for its COMMAND_ACK.

        resends: extra copies to send if no reply comes (only for commands
        that are safe to receive twice). Returns {"accepted", "result",
        "sends"} and, on a refusal, "reason" (the drone's last message)."""
        v, lk = self._target(sysid)
        ev, box = self._wait_add(self._acks, (sysid, cmd))
        t_sent = time.time()
        try:
            p = list(params) + [0] * (7 - len(params))
            for n in range(resends + 1):
                # The 5th field of COMMAND_LONG is 'confirmation': 0 the first
                # time, then 1, 2 ... for each resend of the same command.
                lk.send(lambda mav, c=n: mav.command_long_send(sysid, v["comp"], cmd, c, *p))
                if ev.wait(timeout):
                    break
            else:
                return {"accepted": False, "result": "TIMEOUT_NO_ACK", "sends": resends + 1}
            res = box[0]
            entry = MAV.enums["MAV_RESULT"].get(res)
            name = entry.name.replace("MAV_RESULT_", "") if entry else f"result {res}"
            out = {"accepted": res == MAV.MAV_RESULT_ACCEPTED, "result": name, "sends": n + 1}
            if not out["accepted"]:
                # ArduPilot queues its STATUSTEXT but sends the ACK at once,
                # so on a shared link the reason often lands just after the
                # refusal. Give it a moment.
                why, end = None, time.time() + self.REASON_WAIT_S
                while True:
                    why = self._reason_since(sysid, t_sent - 0.5)
                    if why or time.time() >= end:
                        break
                    time.sleep(0.05)
                if why:
                    out["reason"] = why
            return out
        finally:
            self._wait_drop(self._acks, (sysid, cmd), ev)

    def _reason_since(self, sysid, t0):
        """The drone's latest message since t0 (its reason for a refusal)."""
        texts = [txt for t, txt in list(self._texts.get(sysid, ())) if t >= t0]
        return texts[-1] if texts else None

    def _state(self, sysid):
        with self._vlock:
            v = self.vehicles.get(sysid)
            return dict(v) if v else {}

    def _confirm(self, sysid, done, wait=None):
        """Poll the drone's reported state until done(state) or the wait ends."""
        end = time.time() + (self.CONFIRM_WAIT_S if wait is None else wait)
        while True:
            if done(self._state(sysid)):
                return True
            if time.time() >= end:
                return False
            time.sleep(0.2)

    @staticmethod
    def _confirmed(r):
        r = dict(r)
        r.update(accepted=True, result="CONFIRMED", confirmed=True)
        return r

    # RTL and LAND bring drones home or down: on a lossy shared radio two
    # tries were not enough. Seen in the full swarm mission test (3 % loss,
    # like ESP-NOW without retries): RTL ALL reached drones 2 and 3, but
    # both tries to drone 1 were lost, and it hovered at its last waypoint
    # until its battery ran low. These keep trying, with a shorter wait per
    # try, until the drone accepts or its heartbeat shows the new mode -
    # about 12 s at most. A mode change is safe to receive more than once.
    URGENT_TRIES = 8
    URGENT_TIMEOUT_S = 1.5

    def set_mode(self, sysid, name, urgent=False):
        v, _ = self._target(sysid)
        num = _MODES[v["interface"]].get(name)
        if num is None:
            raise ValueError(f"{name} is not a {INTERFACE_NAMES[v['interface']]} mode")
        if urgent:
            r = None
            for n in range(self.URGENT_TRIES):
                r = self.command_long(sysid, MAV.MAV_CMD_DO_SET_MODE,
                                      [MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num],
                                      timeout=self.URGENT_TIMEOUT_S)
                r["sends"] = n + 1
                if r["accepted"] or r["result"] != "TIMEOUT_NO_ACK":
                    return r                    # done, or refused by the drone (with its reason)
                if self._state(sysid).get("mode") == name:
                    return self._confirmed(r)   # obeyed; only the replies were lost
            if self._confirm(sysid, lambda st: st.get("mode") == name):
                return self._confirmed(r)
            return r
        r = self.command_long(sysid, MAV.MAV_CMD_DO_SET_MODE,
                              [MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num], resends=1)
        if r["result"] == "TIMEOUT_NO_ACK" and self._confirm(sysid, lambda st: st.get("mode") == name):
            return self._confirmed(r)
        return r

    def action(self, sysid, kind):
        """'guided' / 'hold' / 'auto' / 'rtl' / 'land' for this airframe."""
        if kind in ("rtl", "land"):
            self.staged_stop(f"{kind.upper()} sent")
            self._guard.pop(sysid, None)         # its own return/landing now, never resumed
        v, _ = self._target(sysid)
        if kind == "auto" and self._on_ground(v):
            if not v.get("armed"):
                # Armed state arrives in the 1 Hz heartbeat, which a lossy link
                # can drop: Auto pressed right after Arm once found a drone
                # 'disarmed' here, sent a plain mode change, and the drone sat
                # in AUTO on the ground until it disarmed itself. Wait for the
                # next heartbeat before choosing.
                self._confirm(sysid, lambda st: st.get("armed"), wait=2.0)
                v = self._state(sysid)
            if v.get("armed"):
                return self.mission_start(sysid)
        return self.set_mode(sysid, ACTIONS[v["interface"]][kind], urgent=kind in ("rtl", "land"))

    @staticmethod
    def _on_ground(v):
        if v.get("landed") is not None and v["landed"] != 0:
            return v["landed"] == MAV.MAV_LANDED_STATE_ON_GROUND
        return (v.get("alt_rel") or 0) < 1.0

    # ------------------------------------------------------------ formation
    # Followers fly in ArduCopter's FOLLOW mode, holding an offset from the
    # leader by themselves (swarm_formation.py). The leader's position has
    # to reach each follower's flight controller: over the DDLmesh drone to
    # drone if the air units pass each other's MAVLink on, and in any case
    # relayed by the GCS (relay=True), at FORMATION_LEADER_HZ.
    FORMATION_LEADER_HZ = 10
    FORMATION_MIN_ALT_M = 3.0          # everyone airborne before it starts
    FORMATION_JOIN_S = 4.0             # a follower not in FOLLOW after this has left

    def formation_active(self):
        return self._formation is not None

    def formation_start(self, leader, followers, shape, spacing, height_step,
                        relay=True, min_h=10.0, min_v=3.0, turns=True):
        """Set up and start a formation. Refuses (changing nothing) unless
        every drone is a commandable copter, armed and in the air, and the
        shape keeps the separation limits."""
        if self._formation is not None:
            raise ValueError("a formation is already flying - stop it first")
        followers = [int(f) for f in followers if int(f) != int(leader)]
        if not followers:
            raise ValueError("select at least one drone besides the leader")
        if shape not in formation_geo.SHAPE_NAMES:
            raise ValueError(f"unknown shape {shape}")
        offsets = formation_geo.slots(shape, len(followers), spacing, height_step)
        bad = formation_geo.slot_conflicts(offsets, min_h, min_v)
        if bad:
            i, j, h, vv = bad[0]
            name = lambda k: "the leader" if k == 0 else f"follower {k}"   # noqa: E731
            raise ValueError(f"this shape puts {name(i)} and {name(j)} {h} m apart and {vv} m in "
                             f"height - inside the {min_h:g} m / {min_v:g} m separation limits. "
                             "Use more spacing or a bigger height step.")
        for s in [leader] + followers:
            v, _ = self._target(s)
            if not v.get("armed") or (v.get("alt_rel") or 0.0) < self.FORMATION_MIN_ALT_M:
                raise ValueError(f"Drone {s} is not flying yet - take off every drone first "
                                 f"(at least {self.FORMATION_MIN_ALT_M:g} m)")
        slots = dict(zip(followers, offsets))
        # 1. every follower's FOLL_* parameters
        for f, off in slots.items():
            for name, value in formation_geo.follow_params(leader, off, turns):
                r = self.param_set(f, name, value)
                if not r["accepted"]:
                    raise ValueError(f"Drone {f}: could not set {name} = {value:g} ({r['result']}) "
                                     "- formation not started")
        # 2. the leader's position, often enough to follow, and the relay
        lv, _ = self._target(leader)
        self._request_stream(lv, MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                             int(1e6 / self.FORMATION_LEADER_HZ))
        self._formation = {"leader": int(leader), "followers": slots, "shape": shape,
                           "spacing": float(spacing), "height_step": float(height_step),
                           "relay": bool(relay), "relayed": 0, "t0": time.time(), "left": set(),
                           "turns": bool(turns)}
        # 3. followers into FOLLOW
        refused = []
        for f in followers:
            r = self.set_mode(f, formation_geo.COPTER_FOLLOW, urgent=True)
            if not r.get("accepted"):
                refused.append(f"drone {f}: {r.get('reason') or r.get('result')}")
        if refused:
            self.formation_stop("a follower refused FOLLOW")
            raise ValueError("FOLLOW refused (" + "; ".join(refused) + ") - formation stopped, "
                             "followers holding")
        desc = ", ".join(f"{f} ({self._slot_text(o)})" for f, o in slots.items())
        self._event(None, "notice", f"Formation {formation_geo.SHAPE_NAMES[shape]}: leader {leader}, "
                                    f"followers {desc}; the shape "
                                    f"{'turns with the leader' if turns else 'keeps its compass orientation (ahead = north)'}. "
                                    f"Leader's position relayed by the GCS: "
                                    f"{'yes' if relay else 'no (mesh only)'}.")
        return {"accepted": True, "result": f"formation {formation_geo.SHAPE_NAMES[shape]} flying"}

    @staticmethod
    def _slot_text(off):
        fw, rt, up = off
        bits = []
        if fw:
            bits.append(f"{abs(fw):g} m {'ahead' if fw > 0 else 'behind'}")
        if rt:
            bits.append(f"{abs(rt):g} m {'right' if rt > 0 else 'left'}")
        bits.append(f"+{up:g} m")
        return ", ".join(bits)

    def formation_stop(self, why=""):
        """Followers BRAKE (hold where they are); the relay stops. RTL ALL /
        LAND ALL work as always, with or without a formation."""
        f, self._formation = self._formation, None
        if f is None:
            return {"accepted": True, "result": "no formation flying"}
        held, failed = [], []
        for s in f["followers"]:
            try:
                r = self.set_mode(s, formation_geo.STOP_MODE, urgent=True)
                (held if r.get("accepted") else failed).append(s)
            except ValueError:
                failed.append(s)
        try:
            lv, _ = self._target(f["leader"])
            self._request_stream(lv, MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                                 STREAM_INTERVALS_US[MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT])
        except ValueError:
            pass
        self._event(None, "error" if failed else "notice",
                    "Formation stopped" + (f" ({why})" if why else "") +
                    (f": followers {', '.join(map(str, held))} holding" if held else "") +
                    (f"; NOT confirmed for {', '.join(map(str, failed))} - check them" if failed else ""))
        return {"accepted": not failed, "result": "formation stopped" + (f" ({why})" if why else "")}

    def _relay_leader(self, msg, f):
        buf = msg.get_msgbuf()
        for s in f["followers"]:
            with self._vlock:
                v = self.vehicles.get(s)
                lid = v["link_id"] if v else None
            lk = self.links.get(lid)
            if lk is None:
                continue
            try:
                lk.send_raw(buf, s)
                f["relayed"] += 1
            except (OSError, ValueError, AttributeError):
                pass

    def _formation_status(self, vs):
        f = self._formation
        if f is None:
            return None
        lv = vs.get(f["leader"], {})
        out = {"shape": f["shape"], "name": formation_geo.SHAPE_NAMES[f["shape"]],
               "leader": f["leader"], "relay": f["relay"], "relayed": f["relayed"],
               "spacing": f["spacing"], "height_step": f["height_step"], "turns": f.get("turns", True),
               "followers": {}}
        now = time.time()
        for s, off in f["followers"].items():
            fv = vs.get(s, {})
            err = None
            if lv.get("lat") is not None and fv.get("lat") is not None:
                hdg = lv.get("heading") if f.get("turns", True) else 0.0
                err = formation_geo.slot_error((lv["lat"], lv["lon"], lv.get("alt_rel"), hdg),
                                               (fv["lat"], fv["lon"], fv.get("alt_rel")), off)
            mode = fv.get("mode")
            following = mode == formation_geo.COPTER_FOLLOW
            if not following and now - f["t0"] > self.FORMATION_JOIN_S and s not in f["left"]:
                f["left"].add(s)
                self._event(s, "warning", f"Drone {s} left the formation (now in {mode}) - "
                                          "the others keep following the leader")
            out["followers"][s] = {"offset": off, "error": err, "mode": mode, "following": following}
        return out

    # -------------------------------------------------------------- spacing
    # Keeping the drones apart (rules in swarm_spacing.py):
    #   takeoff_staged - one at a time when they stand close on the ground;
    #   spread_out     - into a line / grid at a set spacing;
    #   spacing_tick   - "Keep distance": the GCS makes one drone of a
    #                    too-close pair give way (wait or move);
    #   traffic_tick   - ADS-B traffic for each drone's own avoidance (AVD).
    GUARD_HZ = 2.5
    GUARD_COOL_S = 2.0          # one guard command per drone per this long
    GUARD_CLEAR_S = 3.0         # clear this long before a waiting drone resumes
    GUARD_CLEAR_MARGIN = 1.3    # "clear" = outside the limits x this (no flicker)
    GUARD_HANDS_OFF_S = 3.0     # after this, a mode the guard did not set = someone took over

    def goto(self, sysid, lat, lon, alt_rel):
        """Fly one drone to a point (GUIDED, height above take-off). The
        drone does not answer a position target, so it is sent twice."""
        v, lk = self._target(sysid)
        if v["mode"] != "GUIDED":
            r = self.set_mode(sysid, "GUIDED", urgent=True)
            if not r["accepted"]:
                return {"accepted": False, "result": f"GUIDED {r['result']}",
                        **({"reason": r["reason"]} if r.get("reason") else {})}
        mask = 0b110111111000            # position only
        for n in range(2):
            lk.send(lambda mav: mav.set_position_target_global_int_send(
                0, sysid, v["comp"], MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, mask,
                int(round(lat * 1e7)), int(round(lon * 1e7)), float(alt_rel),
                0, 0, 0, 0, 0, 0, 0, 0))
            if n == 0:
                time.sleep(0.15)
        return {"accepted": True, "result": f"going to {lat:.6f}, {lon:.6f} at {alt_rel:.0f} m"}

    def staged_stop(self, why=""):
        if self._staged_running and not self._staged_stop.is_set():
            self._staged_stop.set()
            self._event(None, "warning", "Staged take-off stopped" + (f" ({why})" if why else "")
                        + ": drones not yet started stay on the ground")

    STAGED_TAKEOFF_TRIES = 3

    def takeoff_staged(self, alts):
        """Take off one drone at a time, the one going HIGHEST first: no
        drone ever climbs through a height another is already at. The next
        starts once the last is STAGED_CLEAR_M up (or half its height) and
        STAGED_GAP_S has passed. A drone that does not get up stops the
        rest. RTL / LAND / Disarm stop it too."""
        order = spacing_geo.staged_order(alts)
        self._staged_stop.clear()
        self._staged_running = True
        started = []
        try:
            self._event(None, "notice", "Staged take-off (drones close together on the ground), "
                                        "highest first: " + ", ".join(f"D{s} {alts[s]:g} m" for s in order))
            for i, s in enumerate(order):
                if self._staged_stop.is_set():
                    break
                st = self._state(s)
                if not st.get("armed"):
                    # Armed by the operator for this take-off, then disarmed
                    # by its own auto-disarm (no take-off within ~10 s) while
                    # waiting its turn: arm it again. Any other disarm
                    # (the operator's Disarm) has stopped the sequence above.
                    self._event(s, "info", f"Staged take-off: drone {s} disarmed itself while "
                                           "waiting its turn - arming it again")
                    r = self.arm(s, True)
                    if not r.get("accepted"):
                        raise _StagedFailed(s, f"arm {r.get('reason') or r.get('result')}")
                # A take-off lost on the radio (no reply, and the drone still
                # armed on the ground) is sent again: safe, as it is not
                # climbing (SITL, 2 % loss: one lost take-off had stopped the
                # whole sequence). A refusal is final.
                for _ in range(self.STAGED_TAKEOFF_TRIES):
                    r = self.takeoff(s, alts[s])
                    st = self._state(s)
                    if r.get("accepted") or r.get("result") != "TIMEOUT_NO_ACK" \
                            or not st.get("armed") or (st.get("alt_rel") or 0.0) > 0.5:
                        break
                    self._event(s, "info", f"Staged take-off: no reply from drone {s} and it is still "
                                           "on the ground - sending take-off again")
                if not r.get("accepted"):
                    raise _StagedFailed(s, r.get("reason") or r.get("result"))
                started.append(s)
                self._event(s, "info", f"Staged take-off: drone {s} climbing to {alts[s]:g} m")
                if i == len(order) - 1:
                    break
                need = min(spacing_geo.STAGED_CLEAR_M, 0.5 * alts[s])
                t0 = time.time()
                while True:
                    if self._staged_stop.is_set():
                        break
                    st = self._state(s)
                    if (st.get("alt_rel") or 0.0) >= need and time.time() - t0 >= spacing_geo.STAGED_GAP_S:
                        break
                    if time.time() - t0 > spacing_geo.STAGED_TIMEOUT_S:
                        raise _StagedFailed(s, f"not {need:g} m up after "
                                               f"{spacing_geo.STAGED_TIMEOUT_S:g} s")
                    if not st.get("armed") or st.get("mode") not in ("GUIDED", "AVOID_ADSB"):
                        raise _StagedFailed(s, f"now {'disarmed' if not st.get('armed') else st.get('mode')}")
                    time.sleep(0.2)
            if self._staged_stop.is_set():
                left = [s for s in order if s not in started]
                return {"accepted": False,
                        "result": f"stopped; took off {', '.join(map(str, started)) or 'none'}"
                                  + (f", not started {', '.join(map(str, left))}" if left else "")}
            return {"accepted": True, "result": "all took off, in order " + ", ".join(map(str, started))}
        except _StagedFailed as e:
            left = [s for s in order if s not in started and s != e.sysid]
            self._event(e.sysid, "error", f"Staged take-off stopped at drone {e.sysid}: {e.why}"
                        + (f" - drones {', '.join(map(str, left))} stay on the ground" if left else ""))
            return {"accepted": False, "result": f"stopped at drone {e.sysid}: {e.why}"}
        finally:
            self._staged_running = False

    def spread_out(self, sysids, spacing=spacing_geo.SPACING_M, pattern="line", min_v=3.0):
        """Fly the given drones (all in the air, holding in GUIDED / BRAKE)
        to stations in a line or grid, `spacing` apart, around their centre.
        Each takes the nearest station (no paths crossing) and transits at
        its own height, any two at least min_v + 1 m apart."""
        if len(sysids) < 2:
            raise ValueError("select at least two drones to spread out")
        vs, form = [], self._formation_members()
        for s in sysids:
            v, _ = self._target(s)
            if not v.get("armed") or (v.get("alt_rel") or 0.0) < self.FORMATION_MIN_ALT_M:
                raise ValueError(f"Drone {s} is not flying yet - take off first "
                                 f"(at least {self.FORMATION_MIN_ALT_M:g} m)")
            if v.get("lat") is None:
                raise ValueError(f"Drone {s}: no position yet")
            c = spacing_geo.classify(v, form)
            if c != "idle":
                raise ValueError(f"Drone {s} is in {v.get('mode')} ({c}) - spread out only moves drones "
                                 "holding in GUIDED or BRAKE. Hold them first (Hold), or deselect it.")
            vs.append(v)
        plan = spacing_geo.spread_plan(vs, spacing, pattern)
        heights = spacing_geo.transit_heights({v["sysid"]: v["alt_rel"] for v in vs}, min_v)
        out, failed = [], []
        for v in vs:
            s = v["sysid"]
            self._guard.pop(s, None)
            lat, lon = plan[s]
            d = haversine_m(v["lat"], v["lon"], lat, lon)
            r = self.goto(s, lat, lon, heights[s])
            (out if r["accepted"] else failed).append(
                f"D{s} {d:.0f} m at {heights[s]:g} m" if r["accepted"] else f"D{s}: {r['result']}")
        self._event(None, "error" if failed else "notice",
                    f"Spread out ({pattern}, {spacing:g} m): " + "; ".join(out + failed))
        return {"accepted": not failed, "result": ("; ".join(failed) if failed else
                                                   f"{len(out)} drones to their {pattern} stations")}

    def _formation_members(self):
        f = self._formation
        return set(f["followers"]) | {f["leader"]} if f else set()

    def _gap_signed(self, a, b):
        """a's height above b, the trusted way (see height_gap)."""
        dv, basis = height_gap(a, b)
        if basis == "above take-off":
            return (a.get("alt_rel") or 0.0) - (b.get("alt_rel") or 0.0)
        return (a.get("alt_amsl") or 0.0) - (b.get("alt_amsl") or 0.0)

    def spacing_status(self):
        return {"enabled": bool(self._guard_on), "managing": {s: dict(g) for s, g in list(self._guard.items())},
                "traffic_sent": self._traffic_sent, "staged": self._staged_running}

    def spacing_tick(self, enabled, min_h, min_v, spacing=spacing_geo.SPACING_M, lost_after=5.0):
        """Keep distance, called a few times a second (SwarmThread). For
        every airborne pair inside the separation limits now or within
        LOOKAHEAD_S, one drone gives way (swarm_spacing.give_way): a mission
        drone waits (BRAKE) and resumes once clear, a holding drone moves out
        of the way. Never touches a drone landing, returning, avoiding,
        flown by a pilot, or in a formation; never a drone on the ground."""
        now = time.time()
        if now - self._guard_t < 1.0 / self.GUARD_HZ:
            return
        self._guard_t = now
        if enabled != self._guard_on:
            self._guard_on = enabled
            if not enabled and self._guard:
                self._event(None, "warning", "Keep distance OFF: drones " +
                            ", ".join(map(str, sorted(self._guard))) + " stay where they are "
                            "(a waiting mission is NOT resumed - resume it with Auto)")
                self._guard.clear()
            if not enabled:
                return
        if not enabled:
            return
        with self._vlock:
            vs = {s: dict(v) for s, v in self.vehicles.items()}
        form = self._formation_members()
        air = [v for v in vs.values()
               if v.get("lat") is not None and abs(v["lat"]) > 1e-6 and v.get("armed")
               and (v.get("alt_rel") or 0.0) > spacing_geo.AIRBORNE_M
               and link_state(v, now, lost_after) in ("ok", "stale")]
        air.sort(key=lambda v: v["sysid"])
        for v in air:                    # still taking off: it stops at its take-off height
            c = self._climb_to.get(v["sysid"])
            if c and now - c[1] < 60 and c[0] > (v.get("alt_rel") or 0.0):
                v["climb_cap"] = c[0]
        conflicts, near = {}, set()
        for i, a in enumerate(air):
            for b in air[i + 1:]:
                dh, dz = spacing_geo.predicted_gaps(a, b, self._gap_signed(a, b))
                if dh < min_h * self.GUARD_CLEAR_MARGIN and dz < min_v * self.GUARD_CLEAR_MARGIN:
                    near.update((a["sysid"], b["sysid"]))
                if not (dh < min_h and dz < min_v):
                    continue
                gw = spacing_geo.give_way(a, b, form)
                pair = (a["sysid"], b["sysid"])
                if gw is None:
                    if now - self._guard_warned.get(pair, 0) > 30:
                        self._guard_warned[pair] = now
                        self._event(None, "warning",
                                    f"Keep distance: drones {pair[0]} ({a.get('mode')}) and {pair[1]} "
                                    f"({b.get('mode')}) are closing, and neither may be moved by the GCS "
                                    "(landing, returning, avoiding, pilot-flown or in a formation) - "
                                    "watch them")
                    continue
                sid, act, why = gw
                me, other = (a, b) if sid == a["sysid"] else (b, a)
                if act == "wait" and not spacing_geo.stopping_helps(
                        me, other, self._gap_signed(me, other), min_h, min_v):
                    act = "move"
                    why += "; stopping would not clear it (the other is flying at it)"
                if sid not in conflicts or conflicts[sid][1] == "wait":
                    conflicts[sid] = (other, act, why, dh, dz)
                # Last resort: already INSIDE the limits (not just heading
                # there) - the drone with right of way stops too, if it is
                # moving and may be commanded (a mission or Guided drone).
                cdh = haversine_m(a["lat"], a["lon"], b["lat"], b["lon"])
                if cdh < min_h and abs(self._gap_signed(a, b)) < min_v:
                    ro = other
                    rc = spacing_geo.classify(ro, form)
                    moving = math.hypot(ro.get("ve") or 0.0, ro.get("vn") or 0.0) > spacing_geo.MOVING_MS
                    if rc in ("mission", "idle") and moving and ro["sysid"] not in conflicts:
                        conflicts[ro["sysid"]] = (me, "wait", f"D{ro['sysid']} stops too: drones "
                                                  f"{pair[0]} and {pair[1]} are already inside the limits",
                                                  cdh, abs(self._gap_signed(a, b)))
        for sid, (other, act, why, dh, dz) in conflicts.items():
            if sid in self._guard_busy or now - self._guard_last.get(sid, 0) < self.GUARD_COOL_S:
                continue
            me = vs[sid]
            self._guard_last[sid] = now
            self._guard_busy.add(sid)
            threading.Thread(target=self._guard_act, daemon=True,
                             args=(me, other, act, why, spacing, dh, dz)).start()
        for sid, g in list(self._guard.items()):
            v = vs.get(sid)
            if v is None or not v.get("armed"):
                self._guard.pop(sid, None)
                continue
            if sid in self._guard_busy:
                continue
            if v.get("mode") not in (g["set"], "AVOID_ADSB") and now - g["t"] > self.GUARD_HANDS_OFF_S:
                self._guard.pop(sid, None)
                self._event(sid, "info", f"Keep distance: drone {sid} is now in {v.get('mode')} "
                                         "(changed by someone else) - the GCS no longer manages it")
                continue
            if sid in near:
                g["clear"] = None
                continue
            if g["clear"] is None:
                g["clear"] = now
            if now - g["clear"] < self.GUARD_CLEAR_S:
                continue
            if g["prev"] in spacing_geo.MISSION:
                self._guard_busy.add(sid)
                self._guard_last[sid] = now
                threading.Thread(target=self._guard_resume, args=(sid, g["prev"]), daemon=True).start()
            else:
                self._event(sid, "info", f"Keep distance: drone {sid} clear - holding there")
            self._guard.pop(sid, None)

    def _guard_act(self, me, other, act, why, spacing, dh, dz):
        sid, oid = me["sysid"], other["sysid"]
        prev = self._guard[sid]["prev"] if sid in self._guard else me.get("mode")
        try:
            where = f"{dh:.0f} m apart, {dz:.1f} m in height within {spacing_geo.LOOKAHEAD_S:g} s"
            if act == "wait":
                r = self.set_mode(sid, "BRAKE", urgent=True)
                if r.get("accepted"):
                    self._guard[sid] = {"set": "BRAKE", "prev": prev, "t": time.time(),
                                        "clear": None, "other": oid}
                    self._event(sid, "warning", f"Keep distance: {why} ({where}) - drone {sid} WAITS "
                                                f"(BRAKE), resumes {prev} when clear")
                else:
                    self._event(sid, "error", f"Keep distance: drone {sid} did not take BRAKE "
                                              f"({r.get('reason') or r.get('result')})")
            else:
                lat, lon = spacing_geo.away_point(me, other, spacing)
                alt = me.get("alt_rel") or 0.0
                climb = self._climb_to.get(sid)
                if climb and time.time() - climb[1] < 60 and climb[0] > alt:
                    alt = climb[0]               # still taking off: keep climbing to its height
                r = self.goto(sid, lat, lon, alt)
                if r.get("accepted"):
                    self._guard[sid] = {"set": "GUIDED", "prev": prev, "t": time.time(),
                                        "clear": None, "other": oid}
                    d = haversine_m(me["lat"], me["lon"], lat, lon)
                    self._event(sid, "warning", f"Keep distance: {why} ({where}) - drone {sid} MOVES "
                                                f"{d:.0f} m out of the way"
                                                + (f", then resumes {prev}" if prev in spacing_geo.MISSION else ""))
                else:
                    self._event(sid, "error", f"Keep distance: drone {sid} could not move "
                                              f"({r.get('reason') or r.get('result')})")
        except (ValueError, OSError) as e:
            self._event(sid, "error", f"Keep distance: drone {sid}: {e}")
        finally:
            self._guard_busy.discard(sid)

    def _guard_resume(self, sid, mode):
        try:
            r = self.set_mode(sid, mode, urgent=True)
            if r.get("accepted"):
                self._event(sid, "notice", f"Keep distance: drone {sid} clear - {mode} resumed")
            else:
                self._event(sid, "error", f"Keep distance: drone {sid} did not resume {mode} "
                                          f"({r.get('reason') or r.get('result')}) - it is holding")
        except (ValueError, OSError) as e:
            self._event(sid, "error", f"Keep distance: drone {sid} did not resume {mode}: {e}")
        finally:
            self._guard_busy.discard(sid)

    def apply_avoidance(self, sysid):
        """Turn on the drone's own collision avoidance, drone-sized
        (swarm_spacing.AVOIDANCE_PARAMS), and read back. Ground only."""
        v, _ = self._target(sysid)
        if v.get("armed"):
            raise ValueError(f"Drone {sysid} is armed - disarm before changing its avoidance")
        out = []
        for name, value in spacing_geo.AVOIDANCE_PARAMS:
            r = self.param_set(sysid, name, value)
            if not r["accepted"]:
                return {"accepted": False, "result": "; ".join(out + [f"{name}: {r['result']} "
                                                                       "(this firmware may lack ADS-B avoidance)"])}
            out.append(f"{name}={value:g}")
            if name == "AVD_ENABLE":
                time.sleep(0.5)          # the AVD_* parameters appear once it is enabled
        return {"accepted": True, "result": "on-board avoidance on (" + ", ".join(out) + ")"}

    @staticmethod
    def _wants_traffic(v):
        """Not near the ground, not landing at home (swarm_spacing)."""
        if (v.get("alt_rel") or 0.0) < spacing_geo.TRAFFIC_MIN_ALT_M:
            return False
        if v.get("mode") in spacing_geo.LANDING:
            h = v.get("home")
            if v.get("mode") == "LAND" or h is None or v.get("lat") is None:
                return False
            if haversine_m(v["lat"], v["lon"], h[0], h[1]) < spacing_geo.TRAFFIC_HOME_M:
                return False
        return True

    def traffic_tick(self, enabled=True, lost_after=5.0):
        """Give every armed drone the others' positions as ADS-B traffic, for
        its own collision avoidance (AVD). A drone must NEVER receive its own
        position (SITL: it then avoids itself for ever), so traffic about a
        drone goes only on a link - or, on a DDL radios link, to a radio -
        on which that drone has never been heard. Two drones sharing one
        radio link cannot be told about each other: keep distance covers
        them, and this is said once in the log."""
        if not enabled:
            return
        now = time.time()
        with self._vlock:
            vs = {s: dict(v) for s, v in self.vehicles.items()}
        flying = {s: v for s, v in vs.items()
                  if v.get("armed") and v.get("lat") is not None and abs(v["lat"]) > 1e-6
                  and (v.get("alt_rel") or 0.0) > spacing_geo.AIRBORNE_M
                  and link_state(v, now, lost_after) in ("ok", "stale")}
        if not flying:
            return
        for lk in list(self.links.values()):
            hz = spacing_geo.TRAFFIC_HZ if lk.rate >= self.SLOW_LINK_RATE else spacing_geo.TRAFFIC_HZ_SLOW
            m = lk.master
            if isinstance(m, MulticastLink):
                routes = []
                for ip, sids in list(m.radio_sids.items()):
                    tgt = next((s for s in sids if m.sys_radio.get(s) == ip and s in vs), None)
                    if tgt is not None:
                        routes.append((f"{lk.id}:{ip}", set(sids), tgt, f"radio {ip}"))
            else:
                routes = [(str(lk.id), set(getattr(lk, "heard", ())), 0, f"link {lk.id}")]
            for key, reach, tgt, name in routes:
                rx = [s for s in reach if vs.get(s, {}).get("armed") and vs[s].get("link_id") == lk.id]
                # Every drone on the route hears what is sent on it: if one of
                # them must not get traffic now (taking off, landing), nothing.
                if not rx or not all(self._wants_traffic(vs[s]) for s in rx) \
                        or now - self._traffic_t.get(key, 0) < 1.0 / hz:
                    continue
                self._traffic_t[key] = now
                held = sorted(s for s in reach if s in vs)
                if len(held) > 1 and any(s in flying for s in held) \
                        and (key, tuple(held)) not in self._traffic_warned:
                    self._traffic_warned.add((key, tuple(held)))
                    self._event(None, "info",
                                f"On-board avoidance: drones {', '.join(map(str, held))} share {name}, "
                                "so the GCS cannot send them each other's position (a drone must never "
                                "get its own). Keep distance still protects them; drones on other "
                                "links are sent.")
                for o in flying.values():
                    if o["sysid"] in reach:
                        continue
                    r = vs[rx[0]] if len(rx) == 1 else None
                    same = bool(r and r.get("home") and o.get("home") and
                                haversine_m(r["home"][0], r["home"][1], o["home"][0], o["home"][1])
                                <= SAME_FIELD_M)
                    alt = spacing_geo.traffic_alt_amsl(r, o, same) if r else (o.get("alt_amsl") or 0.0)
                    hv = math.hypot(o.get("vn") or 0.0, o.get("ve") or 0.0)
                    hdg = o.get("heading")
                    msg = MAV.MAVLink_adsb_vehicle_message(
                        spacing_geo.ICAO_BASE + o["sysid"], int(round(o["lat"] * 1e7)),
                        int(round(o["lon"] * 1e7)), 1, int(alt * 1000),
                        int((hdg or 0) * 100) % 36000, int(hv * 100),
                        int((o.get("climb") or 0.0) * 100), f"HIT{o['sysid']}".encode(),
                        14, 1, 0x1F, 0)
                    try:
                        with self._pack_lock:
                            buf = msg.pack(self._packer)
                        lk.send_raw(buf, tgt)
                        self._traffic_sent += 1
                    except (OSError, ValueError, AttributeError):
                        pass

    def mission_start(self, sysid):
        """Start the mission on a drone that is armed on the ground.

        Switching an armed copter to AUTO on the ground is not enough: it
        waits for the pilot to raise the throttle before it runs the
        mission's takeoff, and with no throttle it disarms itself after a
        few seconds (seen in SITL: 'Mission: 1 Takeoff', then 'Disarming
        motors'). With one transmitter for a whole swarm nobody can raise
        every throttle. MAV_CMD_MISSION_START - Mission Planner's 'Start
        Mission' - switches to AUTO AND starts the mission, takeoff
        included. Safe to receive twice (it does not restart a mission
        that is already running)."""
        r = self.command_long(sysid, MAV.MAV_CMD_MISSION_START, [0, 0], resends=1)
        if r["result"] == "TIMEOUT_NO_ACK" and self._confirm(sysid, lambda st: st.get("mode") == "AUTO"):
            return self._confirmed(r)
        return r

    def arm(self, sysid, on=True):
        if not on:
            self.staged_stop("Disarm sent")
        # Arming an armed drone (or disarming a disarmed one) is accepted by
        # ArduPilot, so one resend is safe.
        r = self.command_long(sysid, MAV.MAV_CMD_COMPONENT_ARM_DISARM, [1 if on else 0], resends=1)
        if r["result"] == "TIMEOUT_NO_ACK" and self._confirm(sysid, lambda st: st.get("armed") == on):
            return self._confirmed(r)
        return r

    def takeoff(self, sysid, alt_m):
        """GUIDED, then NAV_TAKEOFF to alt_m (vertical for a QuadPlane)."""
        v, _ = self._target(sysid)
        if v["mode"] != "GUIDED":
            r = self.set_mode(sysid, "GUIDED")
            if not r["accepted"]:
                return {"accepted": False, "result": f"GUIDED {r['result']}",
                        **({"reason": r["reason"]} if r.get("reason") else {})}
        alt0 = v.get("alt_rel") or 0.0
        self._climb_to[sysid] = (float(alt_m), time.time())
        # Not resent: a drone already climbing refuses a second takeoff, which
        # would turn a takeoff that worked into a FAILED. With no reply, the
        # drone climbing is the proof that it is taking off.
        r = self.command_long(sysid, MAV.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, float(alt_m)])
        if r["result"] == "TIMEOUT_NO_ACK" and self._confirm(
                sysid, lambda st: (st.get("alt_rel") or 0) > alt0 + 0.5 or (st.get("climb") or 0) > 0.3,
                wait=3.0):
            return self._confirmed(r)
        return r


    # ------------------------------------------------------------- missions
    # The MAVLink mission protocol, one drone at a time, addressed by system
    # ID so the other drones on a shared link ignore it. The drone drives an
    # upload (it asks for each item), so a lost packet is recovered by asking
    # again: the GCS resends MISSION_COUNT until the first request comes, and
    # answers every request, repeats included. A download asks for each item
    # itself and retries the ones that do not arrive.
    _MISSION_MSGS = ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK",
                     "MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ITEM")
    MISSION_TRIES = 6           # per step, on a lossy link
    MISSION_STEP_S = 1.5        # wait per try

    def _mission_open(self, sysid):
        lock = self._mlocks[sysid]
        if not lock.acquire(timeout=1):
            raise ValueError(f"Drone {sysid}: another mission transfer is running")
        q = queue.Queue()
        self._mq[sysid] = q
        return lock, q

    def _mission_close(self, sysid, lock):
        self._mq.pop(sysid, None)
        lock.release()

    @staticmethod
    def _qget(q, types, timeout, seq=None):
        end = time.time() + timeout
        while True:
            left = end - time.time()
            if left <= 0:
                return None
            try:
                m = q.get(timeout=left)
            except queue.Empty:
                return None
            if m.get_type() in types and (seq is None or getattr(m, "seq", None) == seq):
                return m

    def mission_upload(self, sysid, waypoints, on_progress=None):
        """Write a mission to one drone. waypoints: the Plan screen's list
        ({lat, lon, alt, command, frame, param1..4}). Item 0 is the home
        placeholder ArduPilot expects; positioned takeoffs get their leg, as
        on the single-vehicle Write. Returns {accepted, result, items}."""
        v, lk = self._target(sysid)
        wps = expand_takeoff_legs(list(waypoints))
        items = [dict(lat=0, lon=0, alt=0, command=MAV.MAV_CMD_NAV_WAYPOINT,
                      frame=MAV.MAV_FRAME_GLOBAL, param1=0, param2=0, param3=0, param4=0)]
        for wp in wps:
            items.append(dict(lat=wp["lat"], lon=wp["lon"], alt=wp["alt"],
                              command=int(wp.get("command", MAV.MAV_CMD_NAV_WAYPOINT)),
                              frame=int(wp.get("frame", MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT)),
                              param1=float(wp.get("param1", 0) or 0),
                              param2=float(wp.get("param2", 0) or 0),
                              param3=float(wp.get("param3", 0) or 0),
                              param4=float(wp.get("param4", 0) or 0)))
        comp = v["comp"]
        lock, q = self._mission_open(sysid)
        try:
            def send_count():
                lk.send(lambda mav: mav.mission_count_send(sysid, comp, len(items), 0))

            def send_item(seq):
                it = items[seq]
                lk.send(lambda mav: mav.mission_item_int_send(
                    sysid, comp, seq, it["frame"], it["command"], 1 if seq == 0 else 0, 1,
                    it["param1"], it["param2"], it["param3"], it["param4"],
                    int(round(it["lat"] * 1e7)), int(round(it["lon"] * 1e7)), float(it["alt"]), 0))
            send_count()
            started = False
            last = None
            misses = 0
            done = 0
            deadline = time.time() + 30 + 2.0 * len(items)
            while time.time() < deadline:
                m = self._qget(q, ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"),
                               self.MISSION_STEP_S)
                if m is None:
                    misses += 1
                    if misses > self.MISSION_TRIES * 2:
                        break
                    if not started:
                        send_count()            # the count (or the first request) was lost
                    elif last is not None:
                        send_item(last)         # our item was lost; the drone will ask again too
                    continue
                misses = 0
                if m.get_type() == "MISSION_ACK":
                    if getattr(m, "mission_type", 0) not in (0, None):
                        continue
                    if m.type == MAV.MAV_MISSION_ACCEPTED and done < len(items) - 1:
                        continue                # a stale ACK from an earlier transfer
                    entry = MAV.enums["MAV_MISSION_RESULT"].get(m.type)
                    name = entry.name.replace("MAV_MISSION_", "") if entry else str(m.type)
                    out = {"accepted": m.type == MAV.MAV_MISSION_ACCEPTED, "result": name,
                           "items": len(items) - 1}
                    if not out["accepted"]:
                        why = self._reason_since(sysid, time.time() - 3)
                        if why:
                            out["reason"] = why
                    return out
                seq = m.seq
                if seq >= len(items):
                    continue
                started = True
                send_item(seq)
                last = seq
                if seq > done:
                    done = seq
                    if on_progress:
                        on_progress(seq, len(items) - 1)
            return {"accepted": False, "result": "TIMEOUT", "items": len(items) - 1,
                    "reason": "no answer from the drone" if not started else
                    f"stopped after item {done} of {len(items) - 1}"}
        finally:
            self._mission_close(sysid, lock)

    def mission_download(self, sysid, on_progress=None):
        """Read one drone's mission. Returns {accepted, result, waypoints}
        with the home item removed, in the Plan screen's format."""
        v, lk = self._target(sysid)
        comp = v["comp"]
        lock, q = self._mission_open(sysid)
        try:
            count = None
            for _ in range(self.MISSION_TRIES):
                lk.send(lambda mav: mav.mission_request_list_send(sysid, comp, 0))
                m = self._qget(q, ("MISSION_COUNT",), self.MISSION_STEP_S)
                if m is not None:
                    count = m.count
                    break
            if count is None:
                return {"accepted": False, "result": "TIMEOUT", "waypoints": [],
                        "reason": "no mission count from the drone"}
            items = []
            for seq in range(count):
                got = None
                for _ in range(self.MISSION_TRIES):
                    lk.send(lambda mav, s=seq: mav.mission_request_int_send(sysid, comp, s, 0))
                    got = self._qget(q, ("MISSION_ITEM_INT", "MISSION_ITEM"), self.MISSION_STEP_S, seq=seq)
                    if got is not None:
                        break
                if got is None:
                    return {"accepted": False, "result": "TIMEOUT", "waypoints": [],
                            "reason": f"item {seq} of {count} never arrived"}
                is_int = got.get_type() == "MISSION_ITEM_INT"
                items.append({"seq": seq, "command": int(got.command), "frame": int(got.frame),
                              "param1": float(got.param1), "param2": float(got.param2),
                              "param3": float(got.param3), "param4": float(got.param4),
                              "lat": got.x / 1e7 if is_int else got.x,
                              "lon": got.y / 1e7 if is_int else got.y, "alt": float(got.z)})
                if on_progress:
                    on_progress(seq + 1, count)
            lk.send(lambda mav: mav.mission_ack_send(sysid, comp, MAV.MAV_MISSION_ACCEPTED, 0))
            wps = [{k: it[k] for k in ("lat", "lon", "alt", "command", "frame",
                                       "param1", "param2", "param3", "param4")}
                   for it in items if it["seq"] != 0]
            return {"accepted": True, "result": "OK", "waypoints": wps}
        finally:
            self._mission_close(sysid, lock)

    def mission_clear(self, sysid):
        v, lk = self._target(sysid)
        comp = v["comp"]
        lock, q = self._mission_open(sysid)
        try:
            for _ in range(self.MISSION_TRIES):
                lk.send(lambda mav: mav.mission_clear_all_send(sysid, comp, 0))
                m = self._qget(q, ("MISSION_ACK",), self.MISSION_STEP_S)
                if m is not None:
                    ok = m.type == MAV.MAV_MISSION_ACCEPTED
                    entry = MAV.enums["MAV_MISSION_RESULT"].get(m.type)
                    return {"accepted": ok, "result": entry.name.replace("MAV_MISSION_", "")
                            if entry else str(m.type)}
            return {"accepted": False, "result": "TIMEOUT", "reason": "no answer from the drone"}
        finally:
            self._mission_close(sysid, lock)

    # ----------------------------------------------------------- parameters
    def param_get(self, sysid, name, timeout=4.5):
        v, lk = self._target(sysid)
        ev, box = self._wait_add(self._params, (sysid, name))
        try:
            # Three tries: on a shared link several drones answer at once,
            # and one lost request is not a missing parameter.
            for _ in range(3):
                lk.send(lambda mav: mav.param_request_read_send(
                    sysid, v["comp"], name.encode(), -1))
                if ev.wait(timeout / 3):
                    return box[0]
            return None
        finally:
            self._wait_drop(self._params, (sysid, name), ev)

    def param_set(self, sysid, name, value, timeout=3.0, tries=3):
        """Write and confirm by the vehicle's own PARAM_VALUE echo.

        Sent up to `tries` times. On a lossy shared radio the write itself
        can be lost, and the only PARAM_VALUE that then arrives is a late
        answer to an earlier read, carrying the OLD value - seen in the
        ESP serial flight test: 'FS_GCS_ENABLE=1: vehicle holds 0', and the
        drone really did still hold 0. Writing the same value again is
        harmless, so a missing or old answer is retried."""
        v, lk = self._target(sysid)
        want = float(value)
        held = None
        for _ in range(tries):
            ev, box = self._wait_add(self._params, (sysid, name))
            try:
                lk.send(lambda mav: mav.param_set_send(
                    sysid, v["comp"], name.encode(), want, MAV.MAV_PARAM_TYPE_REAL32))
                if ev.wait(timeout):
                    held = box[0]
                    if abs(held - want) < 1e-3 * max(1.0, abs(want)):
                        return {"accepted": True, "result": f"vehicle holds {held:g}"}
            finally:
                self._wait_drop(self._params, (sysid, name), ev)
        if held is None:
            return {"accepted": False, "result": "no reply"}
        return {"accepted": False, "result": f"vehicle holds {held:g}"}

    def readiness(self, sysid):
        """Read the swarm-relevant parameters. {key: (name, value_SI)}"""
        v, _ = self._target(sysid)
        out = {}
        for key, names, scale in READINESS_PARAMS[v["interface"]]:
            for name in names:
                val = self.param_get(sysid, name)
                if val is not None:
                    if scale is None:       # RTL_ALT (cm) vs RTL_ALT_M (m)
                        val = val / 100.0 if name == "RTL_ALT" else val
                    else:
                        val = val * scale
                    out[key] = (name, val)
                    break
            else:
                out[key] = (names[0], None)
        return out

    def rtl_alt_param(self, sysid, alt_m):
        """(name, raw value) to write for an RTL altitude on this airframe."""
        v, _ = self._target(sysid)
        if self.param_get(sysid, "RTL_ALT_M") is not None:
            return "RTL_ALT_M", alt_m
        return "RTL_ALT", alt_m * 100.0

    def fs_gcs_param(self, sysid):
        v, _ = self._target(sysid)
        return "FS_GCS_ENABLE"
