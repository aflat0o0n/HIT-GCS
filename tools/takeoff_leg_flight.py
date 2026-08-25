"""Fly a plan whose first item is a TAKEOFF on real ArduPlane SITL, twice.

This is the flight-side proof of the takeoff-leg fix that
tools/takeoff_leg_check.py covers on the bench. It flies the SAME plan with
the engine as shipped and again with expand_takeoff_legs disabled, and
measures how close the aircraft actually came to each planned waypoint:

    python tools/takeoff_leg_flight.py fixed  out/
    python tools/takeoff_leg_flight.py prefix out/

"fixed" is the engine as shipped. "prefix" replaces expand_takeoff_legs with
the identity function, reproducing the behaviour that was reported - the
aircraft climbs at home and skips the position drawn for waypoint 1.

Ground truth comes from a SECOND MAVLink connection (SITL SERIAL1, tcp:5761)
that never touches the GCS, so "the GCS says it flew the mission" and "the
vehicle flew the mission" stay independent statements. Closest approach is
measured to the flown PATH - point to segment across every consecutive pair
of samples - not to the nearest sample.

Vehicle side, as in docs/development/testing-with-sitl.md option D:

    ./arduplane --model quadplane --home 33.675,72.95,520,0 \\
        --defaults quadplane.parm --speedup 5 \\
        --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2

Start a FRESH SITL for each run, or the second run begins wherever the first
one landed.

    PLAN=tools/plans/taxila_circuit.json   the mission to fly
    GCS_LINK / OBSERVER                    where to talk and where to watch
    HIT_RADIUS_M=60                        how close counts as reached
"""
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS"))

from pymavlink import mavutil                                    # noqa: E402

import mavlink_bridge as mb                                      # noqa: E402

MODE = sys.argv[1] if len(sys.argv) > 1 else "fixed"
OUT = sys.argv[2] if len(sys.argv) > 2 else "takeoff_leg_flight"
if MODE not in ("fixed", "prefix"):
    sys.exit("usage: takeoff_leg_flight.py fixed|prefix [OUTDIR]")
os.makedirs(OUT, exist_ok=True)

GCS_LINK = os.environ.get("GCS_LINK", "tcp:127.0.0.1:5762")
OBSERVER = os.environ.get("OBSERVER", "tcp:127.0.0.1:5761")
PLAN_FILE = os.environ.get(
    "PLAN", os.path.join(ROOT, "tools", "plans", "taxila_circuit.json"))
HIT_RADIUS_M = float(os.environ.get("HIT_RADIUS_M", "60"))
MAX_FLIGHT_S = float(os.environ.get("MAX_FLIGHT_S", "900"))

VTOL_TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF
WAYPOINT = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT

# The operator's plan: waypoint 1 is the takeoff, the rest are waypoints.
PLAN = []
for _i, _p in enumerate(json.load(open(PLAN_FILE))):
    PLAN.append({"lat": _p["lat"], "lon": _p["lon"], "alt": float(_p["alt"]),
                 "command": VTOL_TAKEOFF if _i == 0 else WAYPOINT,
                 "frame": mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                 "param1": 0.0, "param2": 0.0, "param3": 0.0, "param4": 0.0})

T0 = time.time()
LOG = []


def say(msg):
    line = "[%7.1fs] %s" % (time.time() - T0, msg)
    LOG.append(line)
    print(line, flush=True)


def seg_distance(p, a, b):
    """Metres from point p to the segment a-b, all (lat, lon)."""
    def xy(q):
        return ((q[1] - p[1]) * 111320.0 * math.cos(math.radians(p[0])),
                (q[0] - p[0]) * 111320.0)
    ax, ay = xy(a)
    bx, by = xy(b)
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.hypot(ax, ay)
    t = max(0.0, min(1.0, -(ax * dx + ay * dy) / (dx * dx + dy * dy)))
    return math.hypot(ax + t * dx, ay + t * dy)


def path_closest(track, wp):
    """Closest the flown path ever came to wp, and when.

    Measured against the path, not the samples: at cruise speed a 10 Hz fix is
    tens of metres apart, so "nearest sample" would report a miss the aircraft
    never flew.
    """
    best, best_t = float("inf"), None
    pt = (wp["lat"], wp["lon"])
    for i in range(1, len(track)):
        d = seg_distance(pt, (track[i - 1][1], track[i - 1][2]),
                         (track[i][1], track[i][2]))
        if d < best:
            best, best_t = d, track[i][0]
    return best, best_t


def metres(lat1, lon1, lat2, lon2):
    dlat = (lat2 - lat1) * 111320.0
    dlon = (lon2 - lon1) * 111320.0 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.hypot(dlat, dlon)


class Observer(threading.Thread):
    """Independent link: records the truth about where the vehicle went."""

    daemon = True

    def __init__(self):
        super().__init__()
        self.track = []          # [t, lat, lon, alt_rel, mode, armed, cur_wp]
        self.seq_events = []
        self.mode_events = []
        self.running = True
        self.state = {"mode": "?", "armed": False, "cur": -1,
                      "lat": 0.0, "lon": 0.0, "alt": 0.0}

    def run(self):
        m = mavutil.mavlink_connection(OBSERVER, source_system=250)
        m.wait_heartbeat(timeout=30)
        # The observer asks for its own stream rates; it must not depend on
        # what the GCS happens to have requested on the other link.
        for msg_id, us in (
                (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000),
                (mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT, 200000)):
            m.mav.command_long_send(
                m.target_system, m.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0, msg_id, us, 0, 0, 0, 0, 0)
        while self.running:
            msg = m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = round(time.time() - T0, 2)
            kind = msg.get_type()
            if kind == "GLOBAL_POSITION_INT":
                self.state.update(lat=msg.lat / 1e7, lon=msg.lon / 1e7,
                                  alt=msg.relative_alt / 1000.0)
                self.track.append([t, self.state["lat"], self.state["lon"],
                                   self.state["alt"], self.state["mode"],
                                   self.state["armed"], self.state["cur"]])
            elif kind == "HEARTBEAT" and msg.get_srcSystem() == 1:
                mode = mavutil.mode_string_v10(msg)
                armed = bool(msg.base_mode & 128)
                if mode != self.state["mode"] or armed != self.state["armed"]:
                    self.mode_events.append([t, mode, armed])
                self.state.update(mode=mode, armed=armed)
            elif kind == "MISSION_CURRENT":
                if msg.seq != self.state["cur"]:
                    self.seq_events.append([t, msg.seq])
                self.state["cur"] = msg.seq


def wait_for_gps(bridge):
    deadline = time.time() + 180
    while time.time() < deadline:
        s = bridge.snapshot()
        if s["gps_fix"] >= 3 and s["ekf_ok"] and s["satellites"] >= 6:
            say("GPS %s, %d sats, EKF ok, home %.6f,%.6f"
                % (s["gps_fix_name"], s["satellites"], s["lat"], s["lon"]))
            return True
        time.sleep(2)
    say("FAILED: no GPS/EKF")
    return False


def main():
    obs = Observer()
    obs.start()
    say("observer up on %s (independent of the GCS)" % OBSERVER)

    if MODE == "prefix":
        mb.expand_takeoff_legs = lambda wps: [dict(w) for w in wps]
        say("EXPANSION DISABLED - reproducing the reported behaviour")
    else:
        say("engine as shipped - expand_takeoff_legs active")

    bridge = mb.Bridge()
    bridge.connect(GCS_LINK)
    say("GCS engine connected on %s" % GCS_LINK)
    if not wait_for_gps(bridge):
        return 1
    home = (bridge.snapshot()["lat"], bridge.snapshot()["lon"])

    result = bridge.mission_upload(PLAN)
    say("mission_upload -> %s" % json.dumps(result))
    onboard = bridge.mission_download()
    say("vehicle holds %d items:" % len(onboard))
    for it in onboard:
        say("    seq %d cmd %-3d %.7f, %.7f  alt %.1f"
            % (it["seq"], it["command"], it["lat"], it["lon"], it["alt"]))

    say("set_mode AUTO -> %s" % json.dumps(bridge.set_mode("AUTO")))
    for _ in range(10):
        r = bridge.arm(True)
        if r.get("accepted"):
            say("arm -> accepted")
            break
        say("arm rejected (%s), retrying" % r.get("result"))
        time.sleep(3)
    else:
        say("FAILED: would not arm")
        return 1
    say("mission_start -> %s" % json.dumps(bridge.mission_start()))

    closest = {i: float("inf") for i in range(len(PLAN))}
    closest_t = {i: None for i in range(len(PLAN))}
    end = time.time() + MAX_FLIGHT_S
    last_seq = -1
    while time.time() < end:
        time.sleep(0.4)
        st = obs.state
        if st["lat"] == 0.0:
            continue
        for i, wp in enumerate(PLAN):
            d = metres(st["lat"], st["lon"], wp["lat"], wp["lon"])
            closest[i] = min(closest[i], d)
        if st["cur"] != last_seq:
            say("vehicle is now on mission item %d (alt %.0f m, %s)"
                % (st["cur"], st["alt"], st["mode"]))
            last_seq = st["cur"]
        if all(closest[i] <= HIT_RADIUS_M for i in range(len(PLAN))):
            say("every planned waypoint has been flown")
            break
        if (st["cur"] >= len(onboard) - 1
                and closest[len(PLAN) - 1] <= HIT_RADIUS_M):
            say("last mission item reached")
            break

    time.sleep(1.0)
    for i, wp in enumerate(PLAN):
        closest[i], closest_t[i] = path_closest(obs.track, wp)
    say("closest approach of the FLOWN PATH to each planned waypoint "
        "(%d track samples):" % len(obs.track))
    missed = 0
    for i, wp in enumerate(PLAN):
        hit = closest[i] <= HIT_RADIUS_M
        missed += 0 if hit else 1
        say("    plan wp%d (%s) %.7f,%.7f -> %.1f m at t=%ss %s"
            % (i + 1, "TAKEOFF" if i == 0 else "WAYPOINT", wp["lat"],
               wp["lon"], closest[i], closest_t[i],
               "REACHED" if hit else "*** MISSED ***"))

    say("QRTL -> %s" % json.dumps(bridge.rtl(vtol_land=True)))
    land_end = time.time() + 240
    while time.time() < land_end:
        if not obs.state["armed"]:
            say("disarmed - on the ground")
            break
        time.sleep(1)
    else:
        say("still armed at the end of the landing window")

    obs.running = False
    time.sleep(0.5)
    path = os.path.join(OUT, "flight_%s.json" % MODE)
    json.dump({"mode": MODE, "home": home, "plan": PLAN,
               "upload_result": result, "onboard_mission": onboard,
               "closest_m": {str(i + 1): round(closest[i], 1) for i in closest},
               "closest_t": {str(i + 1): closest_t[i] for i in closest_t},
               "hit_radius_m": HIT_RADIUS_M, "track": obs.track,
               "seq_events": obs.seq_events, "mode_events": obs.mode_events,
               "log": LOG}, open(path, "w"), indent=1)
    say("wrote %s" % path)
    bridge.disconnect()
    return 1 if (MODE == "fixed" and missed) else 0


if __name__ == "__main__":
    code = main()
    # A Bridge receive thread can outlive disconnect(); do not wait on it.
    os._exit(code)
