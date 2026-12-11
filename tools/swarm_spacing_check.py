#!/usr/bin/env python
"""Keeping the drones apart: the rules (swarm_spacing.py) and the engine's
traffic routing, without any drone or window.

  * who gives way, for every pair of mode classes;
  * where a drone moves (away from a holding drone, sideways out of a
    moving drone's track, split by ID when on the same spot);
  * line / grid stations, nearest assignment without crossings, transit
    heights, staged take-off order, the 3 s look-ahead;
  * ADS-B traffic: a drone is NEVER sent its own position - not on its own
    link, not on a shared link, not to its DDL radio - and is sent every
    drone it can safely be told about;
  * keep distance through the engine: the right drone gets the right
    command (fake commands, no radio).

    python tools/swarm_spacing_check.py
"""
import itertools
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "GCS"))

from pymavlink import mavutil                     # noqa: E402

import swarm_spacing as sg                         # noqa: E402
import swarm_engine as se                          # noqa: E402
from mcast_link import MulticastLink              # noqa: E402

RESULTS = []
LAT0, LON0 = 33.675, 72.95


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail and not ok else ''}")


def pos(e, n):
    return sg._ll(LAT0, LON0, e, n)


def drone(sid, mode, e=0.0, n=0.0, **kw):
    lat, lon = pos(e, n)
    d = {"sysid": sid, "mode": mode, "lat": lat, "lon": lon}
    d.update(kw)
    return d


# ------------------------------------------------------------- give way
modes = {"RTL": "emergency", "LAND": "emergency", "SMART_RTL": "emergency", "AVOID_ADSB": "emergency",
         "LOITER": "pilot", "ALT_HOLD": "pilot", "STABILIZE": "pilot", "POSHOLD": "pilot",
         "FOLLOW": "formation", "AUTO": "mission", "CIRCLE": "mission", "GUIDED": "idle",
         "BRAKE": "idle", "SOMETHING_NEW": "unknown"}
check("classify: every mode in its class", all(sg.classify({"sysid": 1, "mode": m}) == c for m, c in modes.items()),
      {m: sg.classify({"sysid": 1, "mode": m}) for m in modes})
check("classify: a formation member is 'formation' whatever its mode",
      sg.classify({"sysid": 1, "mode": "AUTO"}, {1, 2}) == "formation")
never = ("RTL", "LAND", "SMART_RTL", "AVOID_ADSB", "LOITER", "ALT_HOLD", "FOLLOW", "SOMETHING_NEW")
bad = []
for ma, mb in itertools.product(modes, repeat=2):
    for a_id, b_id in ((1, 2), (2, 1)):
        r = sg.give_way({"sysid": a_id, "mode": ma}, {"sysid": b_id, "mode": mb})
        if r is None:
            if sg.classify({"sysid": 0, "mode": ma}) in ("mission", "idle") or \
                    sg.classify({"sysid": 0, "mode": mb}) in ("mission", "idle"):
                bad.append((ma, mb, "nobody acts although one could"))
            continue
        sid, act, _ = r
        mode = ma if sid == a_id else mb
        if mode in never:
            bad.append((ma, mb, f"moved a {mode} drone"))
        if act != {"mission": "wait", "idle": "move"}[sg.classify({"sysid": 0, "mode": mode})]:
            bad.append((ma, mb, f"wrong action {act} for {mode}"))
        ca, cb = sg.classify({"sysid": 0, "mode": ma}), sg.classify({"sysid": 0, "mode": mb})
        if {ca, cb} == {"mission", "idle"} and mode not in ("GUIDED", "BRAKE"):
            bad.append((ma, mb, "mission gave way to a holding drone"))
        if ca == cb and ca in ("mission", "idle") and sid != max(a_id, b_id):
            bad.append((ma, mb, "same priority but the lower ID gave way"))
check("give way: never a landing / returning / avoiding / pilot / formation / unknown drone; "
      "holding before mission; same priority -> higher ID; someone acts whenever someone can",
      not bad, bad[:4])
check("give way: two drones that may not be moved -> None (alarm only)",
      sg.give_way({"sysid": 1, "mode": "RTL"}, {"sysid": 2, "mode": "LOITER"}) is None)

# ---------------------------------------------------------- away point
o = drone(1, "GUIDED", 0, 0)
m = drone(2, "GUIDED", 3, 4)
lat, lon = sg.away_point(m, o, 15)
e, n = sg._en(LAT0, LON0, lat, lon)
check("away point, other holding: straight away, spacing + 2 m from it",
      abs(math.hypot(e, n) - 17) < 0.1 and abs(math.atan2(n, e) - math.atan2(4, 3)) < 0.01, (e, n))
lat, lon = sg.away_point(drone(2, "GUIDED", 0, 0), drone(1, "GUIDED", 0, 0), 15)
e2, _ = sg._en(LAT0, LON0, lat, lon)
lat, lon = sg.away_point(drone(1, "GUIDED", 0, 0), drone(2, "GUIDED", 0, 0), 15)
e1, _ = sg._en(LAT0, LON0, lat, lon)
check("away point, same spot: the higher ID east, the lower west", e2 > 16 and e1 < -16, (e1, e2))
mov = drone(1, "AUTO", -20, 0, ve=5.0, vn=0.0)                 # flying east along n = 0
lat, lon = sg.away_point(drone(2, "GUIDED", 0, 3), mov, 15)
e, n = sg._en(LAT0, LON0, lat, lon)
check("away point, other flying through: sideways (north, the side it is on) out of the track, "
      "not along it", abs(e) < 0.1 and abs(n - 17) < 0.1, (e, n))
lat, lon = sg.away_point(drone(2, "GUIDED", 0, 0), mov, 15)
e, n = sg._en(LAT0, LON0, lat, lon)
check("away point, exactly on the track: higher ID to the right of the track (south when flying east)",
      abs(n + 17) < 0.1, (e, n))

# ------------------------------------------------- stations, assignment
st = sg.stations(3, 15, "line")
check("line stations: 15 m apart, centred", st == [(-15.0, 0.0), (0.0, 0.0), (15.0, 0.0)], st)
st = sg.stations(5, 12, "grid")
gaps = [math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in itertools.combinations(st, 2)]
check("grid stations: 5 drones, no two closer than the spacing", min(gaps) >= 12 - 1e-9 and len(st) == 5, st)


def crosses(p1, p2, q1, q2):
    def ccw(a, b, c):
        return (c[1] - a[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - a[0])
    return (ccw(p1, q1, q2) * ccw(p2, q1, q2) < 0) and (ccw(p1, p2, q1) * ccw(p1, p2, q2) < 0)


import random                                       # noqa: E402
rng = random.Random(7)
crossings = 0
for _ in range(200):
    k = rng.randint(2, 6)
    ds = [(s, rng.uniform(-6, 6), rng.uniform(-6, 6)) for s in range(1, k + 1)]
    plan = sg.assign(ds, sg.stations(k, 15, rng.choice(("line", "grid"))))
    segs = [((e, n), plan[s]) for s, e, n in ds]
    crossings += sum(1 for a, b in itertools.combinations(segs, 2) if crosses(a[0], a[1], b[0], b[1]))
check("assignment: 200 random crowds of 2-6 drones, no two paths cross", crossings == 0, crossings)
vs = [drone(1, "GUIDED", 0, 0), drone(2, "GUIDED", 3, 0), drone(3, "GUIDED", 6, 0)]
plan = sg.spread_plan(vs, 15, "line")
es = {s: round(sg._en(LAT0, LON0, *plan[s])[0], 1) for s in plan}
check("spread plan: three drones 3 m apart -> -12 / 3 / 18 m east (centre kept, order kept)",
      es == {1: -12.0, 2: 3.0, 3: 18.0}, es)
th = sg.transit_heights({1: 20, 2: 21, 3: 30, 4: 30.5}, 3)
check("transit heights: any two at least min_v + 1 apart, nobody descends",
      all(th[s] >= h for s, h in {1: 20, 2: 21, 3: 30, 4: 30.5}.items())
      and min(abs(a - b) for a, b in itertools.combinations(th.values(), 2)) >= 4 - 1e-9, th)
check("staged order: highest first, then by ID", sg.staged_order({1: 20, 2: 25, 3: 30, 4: 25}) == [3, 2, 4, 1])
d, a, b = sg.closest_ground_pair(vs)
check("closest pair on the ground", abs(d - 3) < 0.05 and (a, b) == (1, 2), (d, a, b))

# ----------------------------------------------------------- look-ahead
a = drone(1, "AUTO", 0, 0, ve=5.0, vn=0.0, climb=0.0)
b = drone(2, "AUTO", 40, 0, ve=-5.0, vn=0.0, climb=0.0)
dh, dz = sg.predicted_gaps(a, b, 0.0, 3.0)
check("look-ahead: head-on at 10 m/s closing, 40 m apart -> 10 m within 3 s", abs(dh - 10) < 0.2, dh)
b = drone(2, "AUTO", 0, 20, ve=0.0, vn=5.0)
dh, _ = sg.predicted_gaps(a, b, 0.0)
check("look-ahead: drones moving apart -> today's gap", abs(dh - math.hypot(15, 20)) < 1.0 or dh >= 20, dh)
dh, dz = sg.predicted_gaps(drone(1, "G", 0, 0, climb=2.0), drone(2, "G", 5, 0, climb=0.0), -5.0)
check("look-ahead: the lower drone climbing at 2 m/s into one 5 m above -> 0 m in height", dz < 0.01, dz)

lo = drone(2, "G", 0, 0, climb=2.5, alt_rel=12.0, climb_cap=25.0)
hi = drone(3, "G", 3, 0, climb=0.0, alt_rel=30.0)
_, dz = sg.predicted_gaps(lo, hi, -18.0)
check("look-ahead: a drone taking off to 25 m under one at 30 m stops at 25 (5 m kept, no false alarm)",
      abs(dz - 5.0) < 0.01, dz)
lo.pop("climb_cap")
_, dz = sg.predicted_gaps(lo, hi, -18.0)
check("look-ahead: ... without a take-off height it is carried on (conservative)", dz <= 3.0 + 1e-6, dz)

# ------------------------------------------------- traffic routing
MAV = mavutil.mavlink


class Rec:
    """Stands in for a pymavlink connection: records what is written."""
    def __init__(self):
        self.out = []
        self.mav = MAV.MAVLink(None, srcSystem=254)

    def write(self, buf):
        self.out.append(bytes(buf))


class FakeLink(se.SwarmLink):
    def __init__(self, engine, lid, master):
        super().__init__(engine, lid, f"fake{lid}", 0)
        self.master = master
        self.rate = 50.0


def decoded(bufs):
    p = MAV.MAVLink(None)
    out = []
    for b in bufs:
        for m in p.parse_buffer(b) or []:
            if m.get_type() == "ADSB_VEHICLE":
                out.append(m.ICAO_address - sg.ICAO_BASE)
    return out


def flying(eng, sid, lid, e, n, alt=20.0):
    lat, lon = pos(e, n)
    eng.vehicles[sid] = {"sysid": sid, "comp": 1, "link_id": lid, "mav_type": 2, "family": "copter",
                         "interface": "copter", "mode": "GUIDED", "armed": True, "last_hb": time.time(),
                         "hb_count": 5, "conflict": False, "lat": lat, "lon": lon, "alt_rel": alt,
                         "alt_amsl": 520 + alt, "heading": 90.0, "vn": 0.0, "ve": 2.0, "climb": 0.0,
                         "home": (LAT0, LON0, 520.0), "landed": 2}


eng = se.SwarmEngine()
ra, rb = Rec(), Rec()
la, lb = FakeLink(eng, 1, ra), FakeLink(eng, 2, rb)
eng.links = {1: la, 2: lb}
la.heard, lb.heard = {1}, {2, 3}
flying(eng, 1, 1, 0, 0)
flying(eng, 2, 2, 30, 0, 25)
flying(eng, 3, 2, 60, 0, 30)
eng.traffic_tick(True)
got_a, got_b = decoded(ra.out), decoded(rb.out)
check("traffic: drone 1 alone on link A is sent drones 2 and 3", sorted(got_a) == [2, 3], got_a)
check("traffic: link B (drones 2 and 3 share it) gets drone 1 ONLY - never 2 or 3", got_b == [1], got_b)
check("traffic: the log says 2 and 3 cannot be told about each other",
      any("drones 2, 3 share link 2" in e["text"] for e in eng.events), [e["text"] for e in eng.events][-2:])
# the altitude is put in the receiver's frame (same field)
p = MAV.MAVLink(None)
m = [x for b in ra.out for x in (p.parse_buffer(b) or []) if x.get_type() == "ADSB_VEHICLE"][0]
check("traffic: the other drone's height in drone 1's own sea-level frame, flagged as a UAV",
      abs(m.altitude / 1000 - (520 + 25 if m.ICAO_address - sg.ICAO_BASE == 2 else 550)) < 0.01
      and m.emitter_type == 14, (m.altitude, m.emitter_type))
# a drone that once came in on link A as well (a second radio) is never sent on A
ra.out.clear()
la.heard.add(3)
eng._traffic_t.clear()
eng.traffic_tick(True)
check("traffic: a drone ever heard on a link is never sent its position there", decoded(ra.out) == [2],
      decoded(ra.out))
# disarmed receivers get nothing; off sends nothing
ra.out.clear(), rb.out.clear()
eng._traffic_t.clear()
eng.traffic_tick(False)
check("traffic off: nothing sent", not ra.out and not rb.out)
eng.vehicles[1]["armed"] = False
eng._traffic_t.clear()
eng.traffic_tick(True)
check("traffic: a disarmed drone is sent nothing, and is not sent as traffic",
      not decoded(ra.out) and 1 not in decoded(rb.out), (decoded(ra.out), decoded(rb.out)))
eng.vehicles[1]["armed"] = True
# no traffic to a drone low down or landing at home; on a shared link, none to the link at all
ra.out.clear(), rb.out.clear()
eng.vehicles[3]["alt_rel"] = 5.0
eng._traffic_t.clear()
eng.traffic_tick(True)
check("traffic: a drone below 8 m (taking off / landing) gets none - nor does anyone sharing its link",
      not decoded(rb.out) and sorted(decoded(ra.out)) == [2], (decoded(ra.out), decoded(rb.out)))
eng.vehicles[3]["alt_rel"] = 30.0
ra.out.clear()
eng.vehicles[1]["mode"] = "RTL"
eng._traffic_t.clear()
eng.traffic_tick(True)
check("traffic: a drone in RTL right over its home gets none", not decoded(ra.out), decoded(ra.out))
lat, lon = pos(100, 0)
eng.vehicles[1].update(lat=lat, lon=lon)
eng._traffic_t.clear()
eng.traffic_tick(True)
check("traffic: a drone in RTL still on its way home (100 m out) does get it", decoded(ra.out) == [2],
      decoded(ra.out))
eng.vehicles[1].update(mode="GUIDED", lat=pos(0, 0)[0], lon=pos(0, 0)[1])

# DDL radios: one radio per drone -> each told about the others, never itself
eng2 = se.SwarmEngine()
mc = MulticastLink("mcast:224.0.0.1:14999?iface=127.0.0.1&radios=127.0.0.2,127.0.0.3,127.0.0.4",
                   source_system=254, note=lambda t: None)
sent = []


class Port:
    def sendto(self, data, dest):
        sent.append((dest[0], bytes(data)))


real_port, mc.port = mc.port, Port()
lm = FakeLink(eng2, 1, mc)
eng2.links = {1: lm}
for sid, ip in ((1, "127.0.0.2"), (2, "127.0.0.3"), (3, "127.0.0.4")):
    mc.sys_radio[sid] = ip
    mc.radio_sids.setdefault(ip, set()).add(sid)
    lm.heard.add(sid)
    flying(eng2, sid, 1, 30 * sid, 0, 15 + 5 * sid)
eng2.traffic_tick(True)
by_ip = {}
for ip, data in sent:
    by_ip.setdefault(ip, []).extend(decoded([data]))
check("traffic over DDL radios: each radio gets the OTHER two drones, never its own",
      {ip: sorted(v) for ip, v in by_ip.items()} == {"127.0.0.2": [2, 3], "127.0.0.3": [1, 3],
                                                       "127.0.0.4": [1, 2]}, by_ip)
# two drones behind one radio -> never told about each other
sent.clear()
mc.radio_sids["127.0.0.3"].add(3)
mc.radio_sids.pop("127.0.0.4")
mc.sys_radio[3] = "127.0.0.3"
eng2._traffic_t.clear()
eng2.traffic_tick(True)
by_ip = {}
for ip, data in sent:
    by_ip.setdefault(ip, []).extend(decoded([data]))
check("traffic over DDL radios: two drones behind one radio are not sent each other",
      sorted(by_ip.get("127.0.0.3", [])) == [1] and sorted(by_ip.get("127.0.0.2", [])) == [2, 3], by_ip)
mc.port = real_port
mc.close()

# ------------------------------------------- keep distance in the engine
cmds = []


class Guard(se.SwarmEngine):
    def set_mode(self, sysid, name, urgent=False):
        cmds.append((sysid, "mode", name))
        self.vehicles[sysid]["mode"] = name
        return {"accepted": True, "result": "ACCEPTED"}

    def goto(self, sysid, lat, lon, alt):
        cmds.append((sysid, "goto", round(alt, 1)))
        self.vehicles[sysid]["mode"] = "GUIDED"
        return {"accepted": True, "result": "sent"}


def settle(e):
    end = time.time() + 2
    while e._guard_busy and time.time() < end:
        time.sleep(0.02)


gd = Guard()
gd.links = {1: FakeLink(gd, 1, Rec())}
flying(gd, 1, 1, 0, 0, 20)
flying(gd, 2, 1, 6, 0, 21)
gd.vehicles[1].update(mode="AUTO", ve=0.0)                      # both hovering
gd.vehicles[2].update(ve=0.0)
gd.spacing_tick(True, 10, 3, 15)
settle(gd)
check("keep distance: AUTO (D1) and GUIDED (D2) 6 m apart -> D2 moves, D1 untouched",
      cmds and all(c[0] == 2 for c in cmds) and cmds[0][1] == "goto", cmds)
cmds.clear()
gd._guard.clear()
gd._guard_last.clear()
gd.vehicles[2]["mode"] = "AUTO"
gd.vehicles[1]["mode"] = "AUTO"
gd._guard_t = 0
gd.spacing_tick(True, 10, 3, 15)
settle(gd)
check("keep distance: two missions stopped INSIDE the limits -> the higher ID (D2) moves out "
      "(waiting would not part them)", cmds == [(2, "goto", 21.0)], cmds)
cmds.clear()
lat, lon = pos(40, 0)
gd.vehicles[2].update(lat=lat, lon=lon, ve=0.0)
gd.vehicles[1].update(ve=0.0)
gd._guard_t = 0
gd.spacing_tick(True, 10, 3, 15)
gd.GUARD_CLEAR_S = 0.2
time.sleep(0.3)
gd._guard_t = 0
gd.spacing_tick(True, 10, 3, 15)
settle(gd)
check("keep distance: clear again -> D2 resumes its mission (AUTO)", cmds == [(2, "mode", "AUTO")], cmds)
cmds.clear()
for mode in ("RTL", "LAND", "LOITER", "AVOID_ADSB"):
    gd.vehicles[2].update(lat=pos(5, 0)[0], lon=pos(5, 0)[1], mode=mode)
    gd.vehicles[1]["mode"] = mode
    gd._guard_last.clear()
    gd._guard_t = 0
    gd.spacing_tick(True, 10, 3, 15)
    settle(gd)
check("keep distance: RTL / LAND / LOITER / AVOID_ADSB pairs -> no command at all", not cmds, cmds)
gd.vehicles[1]["mode"] = gd.vehicles[2]["mode"] = "GUIDED"
gd.vehicles[2]["alt_rel"] = 1.0                                 # D2 on the ground
gd._guard_t = 0
gd.spacing_tick(True, 10, 3, 15)
settle(gd)
check("keep distance: a drone on the ground is never commanded", not cmds, cmds)
gd.vehicles[2]["alt_rel"] = 21.0
gd._guard_t = 0
gd.spacing_tick(False, 10, 3, 15)
settle(gd)
check("keep distance OFF: no command", not cmds, cmds)
gd._guard_t = 0
gd._formation = {"leader": 1, "followers": {2: (0, 0, 0)}}
gd.spacing_tick(True, 10, 3, 15)
settle(gd)
check("keep distance: formation drones are never commanded", not cmds, cmds)
gd._formation = None
gd._guard_t = 0
gd.vehicles[2]["alt_rel"] = 25.0                                # 5 m above: vertical gap kept
gd.spacing_tick(True, 10, 3, 15)
settle(gd)
check("keep distance: 1 m apart sideways but 5 m apart in height -> nothing", not cmds, cmds)

# head-on: stopping would not help -> the giving-way mission drone moves instead of waiting
cmds.clear()
gd2 = Guard()
gd2.links = {1: FakeLink(gd2, 1, Rec())}
flying(gd2, 1, 1, 0, 0, 25)
flying(gd2, 2, 1, 60, 0, 25)
gd2.vehicles[1].update(mode="AUTO", ve=5.0)
gd2.vehicles[2].update(mode="AUTO", ve=-5.0)
gd2.spacing_tick(True, 10, 3, 15)
settle(gd2)
check("keep distance: two missions head-on 60 m apart -> D2 MOVES aside at once (braking would not clear it)",
      cmds == [(2, "goto", 25.0)], cmds)
cmds.clear()
gd3 = Guard()
gd3.links = {1: FakeLink(gd3, 1, Rec())}
flying(gd3, 1, 1, 0, 0, 25)
flying(gd3, 2, 1, 0, -40, 25)
gd3.vehicles[1].update(mode="AUTO", ve=5.0, vn=0.0)             # D1 flies east along n = 0
gd3.vehicles[2].update(mode="AUTO", ve=0.0, vn=5.0)             # D2 flies north, into D1's path ahead
lat, lon = pos(0, -25)
gd3.vehicles[2].update(lat=lat, lon=lon)
gd3.vehicles[1].update(lat=pos(-22, 0)[0], lon=pos(-22, 0)[1])
gd3.spacing_tick(True, 10, 3, 15)
settle(gd3)
check("keep distance: crossing missions, stopping clears it -> D2 WAITS (BRAKE)",
      cmds == [(2, "mode", "BRAKE")], cmds)
cmds.clear()
gd4 = Guard()
gd4.links = {1: FakeLink(gd4, 1, Rec())}
flying(gd4, 1, 1, 0, 0, 25)
flying(gd4, 2, 1, 7, 0, 25)
gd4.vehicles[1].update(mode="AUTO", ve=4.0)
gd4.vehicles[2].update(mode="GUIDED", ve=0.0)
gd4.spacing_tick(True, 10, 3, 15)
settle(gd4)
check("keep distance: already inside the limits -> D2 moves AND the moving mission drone D1 stops too",
      sorted(cmds) == [(1, "mode", "BRAKE"), (2, "goto", 25.0)], cmds)

n_ok = sum(RESULTS)
print(f"\nspacing check: {n_ok}/{len(RESULTS)} passed")
sys.exit(0 if n_ok == len(RESULTS) else 1)
