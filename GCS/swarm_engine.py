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
import threading
import time

from pymavlink import mavutil

from mavlink_bridge import (ACK_TIMEOUT_S, GCS_SOURCE_SYSTEM, _harden_udp,
                            describe_heartbeat, is_autopilot_heartbeat,
                            vehicle_family)

MAV = mavutil.mavlink

# Which interface flies which family (same mapping as mavlink_thread).
INTERFACE_FOR_FAMILY = {"plane": "vtol", "vtol": "vtol", "copter": "copter"}
INTERFACE_NAMES = {"vtol": "VTOL", "copter": "Copter"}

# Mode tables straight from pymavlink, per firmware.
_MODES = {
    "copter": {name: num for num, name in mavutil.mode_mapping_acm.items()},
    "vtol": {name: num for num, name in mavutil.mode_mapping_apm.items()},
}
# What each swarm action means on each airframe.
ACTIONS = {
    "copter": {"guided": "GUIDED", "hold": "BRAKE", "auto": "AUTO",
               "rtl": "RTL", "land": "LAND"},
    "vtol": {"guided": "GUIDED", "hold": "QLOITER", "auto": "AUTO",
             "rtl": "QRTL", "land": "QLAND"},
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
    ],
    "vtol": [
        ("sysid", ("MAV_SYSID", "SYSID_THISMAV"), 1.0),
        ("gcs_lo", ("MAV_GCS_SYSID", "SYSID_MYGCS"), 1.0),
        ("gcs_hi", ("MAV_GCS_SYSID_HI",), 1.0),
        ("fs_gcs", ("FS_GCS_ENABL",), 1.0),
        ("rtl_alt", ("Q_RTL_ALT",), 1.0),
        ("batt_fs", ("BATT_FS_LOW_ACT",), 1.0),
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
            dv = abs((a.get("alt_amsl") or 0) - (b.get("alt_amsl") or 0))
            if dh < cfg["min_h_m"] and dv < cfg["min_v_m"]:
                alarms.append({
                    "kind": "separation", "sysids": (a["sysid"], b["sysid"]),
                    "text": f"Drones {a['sysid']} and {b['sysid']} too close: "
                            f"{dh:.0f} m apart, {dv:.1f} m in height"})
    for v in vehicles:
        st = link_state(v, now, cfg["lost_after_s"])
        if st == "lost":
            alarms.append({"kind": "link", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: LINK LOST "
                                   f"({now - v['last_hb']:.0f} s silent)"})
        elif st == "conflict":
            alarms.append({"kind": "conflict", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: two aircraft report "
                                   "this system ID - commands blocked"})
        if (v.get("batt_present") and v.get("batt_pct") is not None
                and 0 <= v["batt_pct"] < cfg["low_batt_pct"]):
            alarms.append({"kind": "battery", "sysids": (v["sysid"],),
                           "text": f"Drone {v['sysid']}: battery {v['batt_pct']}%"})
    return alarms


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

    def open(self):
        self.master = mavutil.mavlink_connection(
            self.connection, baud=self.baud, source_system=GCS_SOURCE_SYSTEM)
        _harden_udp(self.master)
        self.running = True
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._hb_loop, daemon=True).start()

    def close(self):
        self.running = False
        try:
            self.master.close()
        except Exception:
            pass

    def send(self, fn):
        with self.lock:
            fn(self.master.mav)

    def _hb_loop(self):
        while self.running:
            try:
                self.send(lambda mav: mav.heartbeat_send(
                    MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0,
                    MAV.MAV_STATE_ACTIVE))
            except (OSError, AttributeError, ValueError):
                pass
            time.sleep(1.0)

    def _rx_loop(self):
        while self.running:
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
        # Recent STATUSTEXT per drone, so a refused command can carry the
        # drone's own reason ("Arm: Need Position Estimate").
        self._texts = collections.defaultdict(lambda: collections.deque(maxlen=20))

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
        return lid

    def remove_link(self, link_id):
        lk = self.links.pop(link_id, None)
        if lk is not None:
            lk.close()
            self._event(None, "info", f"Link {link_id} closed: {lk.connection}")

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
            lk = self.links.get(v["link_id"])
            v["link_name"] = lk.connection if lk else "closed"
        links = []
        for lk in self.links.values():
            n = sum(1 for v in vs if v["link_id"] == lk.id)
            links.append({"id": lk.id, "connection": lk.connection,
                          "vehicles": n, "rate": round(lk.rate, 1),
                          "rx_age": (now - lk.last_rx) if lk.last_rx else None,
                          "error": lk.error})
        return {"vehicles": sorted(vs, key=lambda v: v["sysid"]), "links": links}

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
            if not is_autopilot_heartbeat(msg):
                key = (link.id, sid, comp)
                if key not in self._others:
                    self._others.add(key)
                    self._event(sid, "info",
                                f"Also on link {link.id}: {describe_heartbeat(msg)} "
                                "- not a flight controller, ignored")
                return
            self._on_heartbeat(link, msg, sid, comp)
            return
        with self._vlock:
            v = self.vehicles.get(sid)
        if v is None or comp != v["comp"]:
            if t == "COMMAND_ACK" or t == "PARAM_VALUE":
                pass                       # still route answers below
            else:
                return
        if t == "GLOBAL_POSITION_INT":
            v.update(lat=msg.lat / 1e7, lon=msg.lon / 1e7,
                     alt_rel=msg.relative_alt / 1000.0, alt_amsl=msg.alt / 1000.0,
                     heading=msg.hdg / 100.0 if msg.hdg != 65535 else v.get("heading"))
        elif t == "VFR_HUD":
            v.update(gs=msg.groundspeed, climb=msg.climb, throttle=msg.throttle,
                     airspeed=msg.airspeed)
        elif t == "SYS_STATUS":
            volts = msg.voltage_battery / 1000.0
            present = BATTERY_PRESENT_MIN_V <= volts < BATTERY_NOT_MEASURED_V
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
        elif t == "COMMAND_ACK":
            self._fulfil(self._acks, (sid, msg.command), msg.result)
        elif t == "PARAM_VALUE":
            self._fulfil(self._params, (sid, msg.param_id), msg.param_value)

    # Waiters: {key: [(Event, box), ...]}. A LIST per key, because two jobs
    # can wait for the same answer at once (two readiness checks reading the
    # same parameter of the same drone). With one slot per key the second
    # wait replaced the first, which then timed out: the readiness table
    # showed "not read" for parameters the drone had answered.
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
                if (comp != v["comp"] or msg.type != v["mav_type"]
                        or (other_link and own_fresh and v["hb_count"] > 1)):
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
        if new:
            iface = INTERFACE_NAMES.get(v["interface"], f"unsupported {v['family']}")
            self._event(sid, "notice", f"Drone {sid} joined on link {link.id}: "
                                       f"{iface} ({describe_heartbeat(msg)})")
            self._request_streams(v)

    def _request_streams(self, v):
        lk = self.links.get(v["link_id"])
        if lk is None:
            return
        for msg_id, us in STREAM_INTERVALS_US.items():
            try:
                lk.send(lambda mav, m=msg_id, u=us: mav.command_long_send(
                    v["sysid"], v["comp"], MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    m, u, 0, 0, 0, 0, 0))
            except (OSError, AttributeError, ValueError):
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
            raise ValueError(f"Drone {sysid}: {v['family']} is not a VTOL or Copter")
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

    def set_mode(self, sysid, name):
        v, _ = self._target(sysid)
        num = _MODES[v["interface"]].get(name)
        if num is None:
            raise ValueError(f"{name} is not a {INTERFACE_NAMES[v['interface']]} mode")
        r = self.command_long(sysid, MAV.MAV_CMD_DO_SET_MODE,
                              [MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num], resends=1)
        if r["result"] == "TIMEOUT_NO_ACK" and self._confirm(sysid, lambda st: st.get("mode") == name):
            return self._confirmed(r)
        return r

    def action(self, sysid, kind):
        """'guided' / 'hold' / 'auto' / 'rtl' / 'land' for this airframe."""
        v, _ = self._target(sysid)
        return self.set_mode(sysid, ACTIONS[v["interface"]][kind])

    def arm(self, sysid, on=True):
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
        # Not resent: a drone already climbing refuses a second takeoff, which
        # would turn a takeoff that worked into a FAILED. With no reply, the
        # drone climbing is the proof that it is taking off.
        r = self.command_long(sysid, MAV.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, float(alt_m)])
        if r["result"] == "TIMEOUT_NO_ACK" and self._confirm(
                sysid, lambda st: (st.get("alt_rel") or 0) > alt0 + 0.5 or (st.get("climb") or 0) > 0.3,
                wait=3.0):
            return self._confirmed(r)
        return r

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

    def param_set(self, sysid, name, value, timeout=3.0):
        """Write and confirm by the vehicle's own PARAM_VALUE echo."""
        v, lk = self._target(sysid)
        ev, box = self._wait_add(self._params, (sysid, name))
        try:
            lk.send(lambda mav: mav.param_set_send(
                sysid, v["comp"], name.encode(), float(value),
                MAV.MAV_PARAM_TYPE_REAL32))
            if not ev.wait(timeout):
                return {"accepted": False, "result": "no reply"}
            ok = abs(box[0] - float(value)) < 1e-3 * max(1.0, abs(float(value)))
            return {"accepted": ok, "result": f"vehicle holds {box[0]:g}"}
        finally:
            self._wait_drop(self._params, (sysid, name), ev)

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
        if v["interface"] == "vtol":
            return "Q_RTL_ALT", alt_m
        if self.param_get(sysid, "RTL_ALT_M") is not None:
            return "RTL_ALT_M", alt_m
        return "RTL_ALT", alt_m * 100.0

    def fs_gcs_param(self, sysid):
        v, _ = self._target(sysid)
        return "FS_GCS_ENABLE" if v["interface"] == "copter" else "FS_GCS_ENABL"
