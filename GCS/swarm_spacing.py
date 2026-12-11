"""
swarm_spacing.py - keeping the drones apart: the rules, with no Qt and no radio.

User request (2026-12-11): drones may stand close together on the ground;
in the air they must spread out and keep their distance by themselves.
Four layers, each on the safe side:

 1. STAGGERED TAKE-OFF (staged_order): when any two drones stand closer than
    STAGED_GROUND_M, they take off one at a time, the one going HIGHEST
    first, so no later drone climbs through a height already occupied.
 2. SPREAD OUT (stations / assign): every airborne drone gets a station in a
    line or grid around the fleet's centre, SPACING apart; each drone takes
    the station that keeps the paths shortest (no crossings), and flies
    there at its own staggered height.
 3. KEEP DISTANCE, by the GCS (classify / give_way / away_point): when two
    drones are inside the separation limits, ONE of them gives way:
      - a drone that is landing, returning home, avoiding (on-board), or
        flown by a pilot, is never moved;
      - a formation drone is never moved by this layer (the formation
        stops itself on a separation alarm);
      - a drone on a mission (AUTO, CIRCLE) WAITS: it brakes, and resumes
        its mission once clear;
      - a drone that is holding (GUIDED, BRAKE) MOVES straight away from the
        other to the full spacing;
      - the lower priority gives way; a tie: the HIGHER system ID gives way.
 4. ON-BOARD AVOIDANCE (AVOIDANCE_PARAMS, traffic): ArduPilot's own
    collision avoidance (AVD_*) on every drone, fed by the GCS with the
    others' positions as ADS-B traffic. A drone that predicts a conflict
    climbs or descends away from it by itself (the one above climbs, the
    one below descends) and then resumes. SITL, 2026-12-11: two drones
    flown head-on at the same height both reacted ~24 m apart (5 s ahead)
    and separated 4 m vertically.
    NEVER send a drone its own position as traffic: SITL showed it then
    "avoids itself" for ever (climbing), even with ADSB_ICAO_ID set and a
    reboot. So traffic goes only over a path that reaches that drone alone.
"""

import itertools
import math

SPACING_M = 15.0            # spread-out spacing / distance restored by keep-distance
STAGED_GROUND_M = 8.0       # closer than this on the ground: take off one at a time
STAGED_CLEAR_M = 5.0        # the next one starts when the last is this high ...
STAGED_GAP_S = 3.0          # ... and at least this long after its takeoff
STAGED_TIMEOUT_S = 40.0     # a drone not up by then stops the sequence
AIRBORNE_M = 2.0            # below this a drone is on the ground for these rules

# Mode classes. A mode not listed is treated as "never move" (unknown = safe).
EMERGENCY = {"RTL", "SMART_RTL", "LAND", "AVOID_ADSB", "THROW"}
PILOT = {"STABILIZE", "ALT_HOLD", "ACRO", "SPORT", "DRIFT", "LOITER", "POSHOLD", "FLIP",
         "AUTOTUNE", "FLOWHOLD", "ZIGZAG", "SYSTEMID", "TURTLE", "AUTO_RTL"}
MISSION = {"AUTO", "CIRCLE"}
IDLE = {"GUIDED", "BRAKE"}

# (rank, can_act, action). Lower rank = more right of way.
#   action "move": fly straight away from the other drone and hold;
#   action "wait": brake, resume the mode it was in once clear;
#   action None:   never commanded by keep-distance.
_CLASSES = {
    "emergency": (0, None),
    "pilot": (0, None),
    "formation": (1, None),
    "mission": (1, "wait"),
    "idle": (2, "move"),
    "unknown": (0, None),
}


def classify(v, formation_members=()):
    """'emergency' | 'pilot' | 'formation' | 'mission' | 'idle' | 'unknown'."""
    mode = v.get("mode")
    if mode in EMERGENCY:
        return "emergency"
    if v.get("sysid") in formation_members or mode == "FOLLOW":
        return "formation"
    if mode in PILOT:
        return "pilot"
    if mode in MISSION:
        return "mission"
    if mode in IDLE:
        return "idle"
    return "unknown"


def give_way(a, b, formation_members=()):
    """Which of two conflicting drones acts, and how: (sysid, action, why)
    or None when neither may be commanded (the alarm stands)."""
    ca, cb = classify(a, formation_members), classify(b, formation_members)
    ra, acta = _CLASSES[ca]
    rb, actb = _CLASSES[cb]
    cands = []
    for v, r, act, c in ((a, ra, acta, ca), (b, rb, actb, cb)):
        if act is not None:
            cands.append((r, v["sysid"], act, c))
    if not cands:
        return None
    # the lower priority (higher rank number) gives way; a tie: the higher ID
    cands.sort(key=lambda x: (x[0], x[1]), reverse=True)
    r, sid, act, c = cands[0]
    other = b if sid == a["sysid"] else a
    co = cb if sid == a["sysid"] else ca
    why = f"D{sid} ({c}) gives way to D{other['sysid']} ({co})"
    if len(cands) == 2 and cands[0][0] == cands[1][0]:
        why += ": same priority, the higher ID gives way"
    return sid, act, why


def _en(lat0, lon0, lat, lon):
    k = 111320.0 * math.cos(math.radians(lat0))
    return (lon - lon0) * k, (lat - lat0) * 111320.0


def _ll(lat0, lon0, e, n):
    k = 111320.0 * math.cos(math.radians(lat0))
    return lat0 + n / 111320.0, lon0 + e / k


def horizontal_m(a, b):
    e, n = _en(a["lat"], a["lon"], b["lat"], b["lon"])
    return math.hypot(e, n)


MOVING_MS = 1.0             # faster than this, a drone is "flying through"


def away_point(mover, other, spacing=SPACING_M, margin=2.0):
    """(lat, lon) where `mover` is out of the way of `other`, spacing +
    margin from it.

    `other` holding still: straight away from it. `other` flying through
    (a mission): sideways out of its track, on the side the mover is
    already on - backing away along its track would only keep the mover in
    its path. Exactly on the track or on the same spot: the higher ID goes
    right (east), the lower left (west)."""
    want = spacing + margin
    e, n = _en(other["lat"], other["lon"], mover["lat"], mover["lon"])
    ve, vn = other.get("ve") or 0.0, other.get("vn") or 0.0
    sp = math.hypot(ve, vn)
    if sp > MOVING_MS:
        ue, un = ve / sp, vn / sp                    # along its track
        re, rn = un, -ue                             # to the right of its track
        side = e * re + n * rn                       # mover's distance right of the track
        if abs(side) < 0.5:
            sgn = 1.0 if mover["sysid"] > other["sysid"] else -1.0
        else:
            sgn = 1.0 if side > 0 else -1.0
        shift = max(0.0, want - abs(side))
        return _ll(mover["lat"], mover["lon"], re * sgn * shift, rn * sgn * shift)
    d = math.hypot(e, n)
    if d < 0.5:
        e, n, d = (1.0 if mover["sysid"] > other["sysid"] else -1.0), 0.0, 1.0
    return _ll(other["lat"], other["lon"], e / d * want, n / d * want)


# Keep distance looks this far ahead. 3 s was too short (SITL, two missions
# head-on at 5 m/s each): the giving-way drone had too little time to get
# out of the way. 6 s at 10 m/s closing = acts some 70 m apart.
LOOKAHEAD_S = 6.0


STOP_LOOK_S = 30.0


def stopping_helps(mover, other, dv_now, min_h, min_v, look_s=STOP_LOOK_S):
    """Would the giving-way drone be clear if it just stopped where it is?
    Not when the other drone's path runs through that spot (head-on, or
    crossing right there) - however far off it still is: then it has to
    get out of the way, not wait in the path."""
    still = dict(mover, ve=0.0, vn=0.0, climb=0.0)
    dh, dz = predicted_gaps(still, other, dv_now, look_s)
    return not (dh < min_h and dz < min_v)


def _closest(p, v, look):
    """Smallest |p + v t| for t in [0, look] (vectors as tuples)."""
    vv = sum(x * x for x in v)
    t = 0.0 if vv < 1e-9 else max(0.0, min(look, -sum(a * b for a, b in zip(p, v)) / vv))
    return math.sqrt(sum((a + b * t) ** 2 for a, b in zip(p, v)))


def predicted_gaps(a, b, dv_now, look_s=LOOKAHEAD_S):
    """(horizontal, vertical) closest gaps between two drones over the next
    look_s seconds, from their positions and velocities (vn / ve m/s, climb
    m/s up). dv_now: the present height gap, signed a above b, measured the
    trusted way (swarm_engine.height_gap). Each minimum is taken on its own,
    which errs on the safe side."""
    e, n = _en(a["lat"], a["lon"], b["lat"], b["lon"])        # b relative to a
    rv = ((b.get("ve") or 0.0) - (a.get("ve") or 0.0), (b.get("vn") or 0.0) - (a.get("vn") or 0.0))
    dh = _closest((e, n), rv, look_s)
    # Height: a drone taking off stops at its take-off height ("climb_cap",
    # set by the engine), so its climb is not carried on past it. Without
    # this a drone climbing to 25 m under one hovering at 30 m read as a
    # collision 6 s ahead (SITL, staged take-off).
    def rise(v, t):
        r = (v.get("climb") or 0.0) * t
        cap = v.get("climb_cap")
        if cap is not None and r > 0 and v.get("alt_rel") is not None:
            r = min(r, max(0.0, cap - v["alt_rel"]))
        return r
    steps = max(1, int(look_s / 0.25))
    dz = min(abs(dv_now + rise(a, look_s * k / steps) - rise(b, look_s * k / steps)) for k in range(steps + 1))
    return dh, dz


def stations(n, spacing=SPACING_M, pattern="line"):
    """n station offsets (east, north) in metres, centred on (0, 0).
    line: west to east; grid: rows of ceil(sqrt(n)), filled west to east,
    north to south."""
    if pattern == "grid":
        cols = max(1, math.ceil(math.sqrt(n)))
        rows = math.ceil(n / cols)
        pts = [((i % cols - (cols - 1) / 2) * spacing, ((rows - 1) / 2 - i // cols) * spacing)
               for i in range(n)]
    else:
        pts = [((i - (n - 1) / 2) * spacing, 0.0) for i in range(n)]
    return pts


def assign(drones, pts):
    """Give each drone (list of (sysid, east, north)) a station so that the
    TOTAL of the trips is as short as possible (then the longest): the
    shortest total never has two straight paths crossing. Exhaustive up to
    7 drones, greedy beyond. {sysid: (east, north)}."""
    n = len(drones)
    if n <= 7:
        best, best_key = None, None
        for perm in itertools.permutations(range(n)):
            d = [math.hypot(drones[i][1] - pts[perm[i]][0], drones[i][2] - pts[perm[i]][1])
                 for i in range(n)]
            key = (round(sum(d), 3), max(d) if d else 0.0)
            if best_key is None or key < best_key:
                best, best_key = perm, key
        return {drones[i][0]: pts[best[i]] for i in range(n)}
    left = list(range(len(pts)))
    out = {}
    for sid, e, nn in sorted(drones, key=lambda x: x[0]):
        j = min(left, key=lambda k: math.hypot(e - pts[k][0], nn - pts[k][1]))
        left.remove(j)
        out[sid] = pts[j]
    return out


def spread_plan(vs, spacing=SPACING_M, pattern="line"):
    """{sysid: (lat, lon)} stations around the centre of the given drones
    ({sysid, lat, lon} each)."""
    lat0 = sum(v["lat"] for v in vs) / len(vs)
    lon0 = sum(v["lon"] for v in vs) / len(vs)
    drones = [(v["sysid"],) + _en(lat0, lon0, v["lat"], v["lon"]) for v in vs]
    plan = assign(drones, stations(len(vs), spacing, pattern))
    return {s: _ll(lat0, lon0, e, n) for s, (e, n) in plan.items()}


def closest_ground_pair(vs):
    """(distance m, a, b) of the two closest drones, or (None, None, None)."""
    best = (None, None, None)
    for a, b in itertools.combinations(vs, 2):
        d = horizontal_m(a, b)
        if best[0] is None or d < best[0]:
            best = (d, a["sysid"], b["sysid"])
    return best


def transit_heights(alts, min_v):
    """Heights to fly a spread-out at: each drone's own, but any two at
    least min_v + 1 m apart, so paths that cross in plan never meet. Only
    ever climbs (the lowest keeps its height). alts: {sysid: alt_rel}."""
    out, last = {}, None
    for s in sorted(alts, key=lambda k: (alts[k], k)):
        h = alts[s] if last is None else max(alts[s], last + min_v + 1.0)
        out[s] = round(h, 1)
        last = h
    return out


def staged_order(alts):
    """Take-off order: the drone going HIGHEST first (then by ID)."""
    return sorted(alts, key=lambda s: (-alts[s], s))


# ArduPilot on-board collision avoidance, drone-sized (its defaults are for
# manned aircraft: 100-300 m, 30 s). Failsafe action 2 = climb or descend
# away from the threat; recovery 1 = back to the mode it was in.
AVOIDANCE_PARAMS = [
    ("AVD_ENABLE", 1),
    ("ADSB_TYPE", 1),            # take ADS-B traffic over MAVLink
    ("AVD_F_ACTION", 2),
    ("AVD_W_ACTION", 1),
    ("AVD_F_RCVRY", 1),
    ("AVD_F_DIST_XY", 10),
    ("AVD_F_DIST_Z", 4),
    ("AVD_F_TIME", 8),
    ("AVD_W_DIST_XY", 20),
    ("AVD_W_DIST_Z", 6),
    ("AVD_W_TIME", 10),
]
# SITL head-on, 5 m/s each, with 8 m / 4 m / 5 s: each drone went back to
# its mission as soon as it was 4 m clear in height, re-avoided, and so on;
# they passed 3.5 m apart once. 10 m / 8 s acts sooner. The height band
# stays 4 m: under the 5 m take-off step, or drones stacked after a staged
# take-off (3 m apart, 5 m in height) would "avoid" each other hovering.
ICAO_BASE = 0xA00000             # ICAO address given to drone N in the traffic = ICAO_BASE + N
# No traffic is sent to a drone below this height, or landing near its home
# (LAND, or RTL / Smart RTL within TRAFFIC_HOME_M of home): there a climb or
# descent away would fight its take-off or landing. SITL: three drones
# landing at homes 3 m apart switched to AVOID_ADSB and back to RTL over
# and over. Staged take-off, staggered RTL heights and keep distance cover
# those phases.
TRAFFIC_MIN_ALT_M = 8.0
TRAFFIC_HOME_M = 15.0
LANDING = {"LAND", "RTL", "SMART_RTL"}
TRAFFIC_HZ = 2.0
TRAFFIC_HZ_SLOW = 0.5            # on a link slower than SLOW_LINK_RATE


def traffic_alt_amsl(receiver, other, same_field):
    """The other drone's height for the receiver, in the receiver's own
    sea-level frame. GPS sea-level heights of drones on one field differ by
    5-10 m (first real flight), so for drones launched from the same field
    the other's height above ITS take-off is placed on the receiver's
    take-off height: the vertical gap the receiver sees is the true one."""
    if same_field and receiver.get("alt_rel") is not None and other.get("alt_rel") is not None:
        return receiver["alt_amsl"] - receiver["alt_rel"] + other["alt_rel"]
    return other.get("alt_amsl") or 0.0
