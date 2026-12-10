"""
swarm_formation.py - formation flight geometry, with no Qt and no radio.

How the swarm flies in formation (user request, 2026-12-10):
  * One drone is the LEADER. It flies however the operator flies it: its
    own mission (Auto), Guided, or RC.
  * Every other selected drone is a FOLLOWER in ArduCopter's own FOLLOW
    mode: the flight controller holds a fixed offset from the leader by
    itself, using the leader's GLOBAL_POSITION_INT messages (position and
    velocity). The offsets turn with the leader's heading (FOLL_OFS_TYPE 1).
  * The leader's messages reach each follower over the DDLmesh, drone to
    drone, if the air units pass each other's MAVLink to their flight
    controllers - and in any case the GCS relays them too (swarm_engine).
  * The GCS sets everything up (FOLL_* parameters, modes), watches the
    formation, and stops it: followers BRAKE (hold where they are).

This file: the shapes, the separation check for a shape, the parameters
each follower needs, and how far a follower is from its slot.

Offsets are in the leader's own frame: x metres FORWARD (negative =
behind), y metres to the RIGHT (negative = left), up metres ABOVE the
leader. ArduPilot's FOLL_OFS_Z is DOWN, so up is sent negated.
"""

import math

# (key, name shown to the operator)
SHAPES = [
    ("v", "V"),
    ("line", "Line behind"),
    ("abreast", "Side by side"),
    ("echelon_right", "Echelon right"),
    ("echelon_left", "Echelon left"),
    ("grid", "Grid"),
]
SHAPE_NAMES = dict(SHAPES)

COPTER_FOLLOW = "FOLLOW"     # ArduCopter mode 23
STOP_MODE = "BRAKE"          # followers hold where they are when the formation stops

# Follow-mode settings that are the same for every follower.
FOLL_OFS_TYPE_RELATIVE = 1   # offsets turn with the leader's heading
FOLL_OFS_TYPE_NED = 0        # offsets fixed to the compass: forward = north, right = east
FOLL_ALT_TYPE_RELATIVE = 1   # heights above home (drones launched from one field)
FOLL_YAW_SAME_AS_LEAD = 2    # follower points where the leader points
DIST_MAX_M = 150.0           # a leader further away than this is not followed

ACCEL_LIMIT_NOTE = ("keep the leader slow (about 5 m/s or less) and its turns gentle: "
                    "in a turn the outer drones must fly faster than the leader")


def slots(shape, n_followers, spacing, height_step):
    """Offsets for n followers: [(forward, right, up)], follower 1 first.
    The leader is at (0, 0, 0). Follower k is k x height_step above it,
    so no two drones share a height."""
    s = float(spacing)
    out = []
    if shape == "grid":
        cols = max(2, math.ceil(math.sqrt(n_followers + 1)))
        for k in range(1, n_followers + 1):
            row, col = divmod(k, cols)
            out.append((-row * s, (col - (cols - 1) / 2) * s + (cols - 1) / 2 * s, 0.0))
    else:
        for k in range(1, n_followers + 1):
            side = 1 if k % 2 else -1          # odd: right, even: left
            rank = (k + 1) // 2
            if shape == "line":
                fw, rt = -k * s, 0.0
            elif shape == "abreast":
                fw, rt = 0.0, side * rank * s
            elif shape == "echelon_right":
                fw, rt = -k * s, k * s
            elif shape == "echelon_left":
                fw, rt = -k * s, -k * s
            else:                              # "v": pairs behind, right then left
                fw, rt = -rank * s, side * rank * s
            out.append((fw, rt, 0.0))
    return [(round(fw, 2), round(rt, 2), round(k * float(height_step), 2))
            for k, (fw, rt, _) in enumerate(out, start=1)]


def slot_conflicts(offsets, min_h, min_v):
    """Pairs of slots (leader = 0) closer than min_h sideways AND min_v in
    height - the swarm's own separation rule. [] = the shape is safe."""
    pts = [(0.0, 0.0, 0.0)] + list(offsets)
    bad = []
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            h = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
            v = abs(pts[i][2] - pts[j][2])
            if h < min_h and v < min_v:
                bad.append((i, j, round(h, 1), round(v, 1)))
    return bad


def follow_params(leader_sysid, offset, turns=True):
    """[(name, value)] for one follower, in the order they must be written
    (FOLL_ENABLE first: the other FOLL_* parameters exist only once it is 1).
    turns: the shape turns with the leader's heading (a V stays behind it);
    False: the shape keeps its compass orientation (forward = north), so the
    followers do not swing round the leader at every corner (SITL: after a
    90 deg turn a rotating V needed ~10-15 s to re-form; on straight legs
    both hold their slots within a metre)."""
    fw, rt, up = offset
    return [
        ("FOLL_ENABLE", 1),
        ("FOLL_SYSID", int(leader_sysid)),
        ("FOLL_OFS_TYPE", FOLL_OFS_TYPE_RELATIVE if turns else FOLL_OFS_TYPE_NED),
        ("FOLL_OFS_X", float(fw)),
        ("FOLL_OFS_Y", float(rt)),
        ("FOLL_OFS_Z", float(-up)),            # ArduPilot: positive = BELOW the leader
        ("FOLL_ALT_TYPE", FOLL_ALT_TYPE_RELATIVE),
        ("FOLL_YAW_BEHAVE", FOLL_YAW_SAME_AS_LEAD),
        ("FOLL_DIST_MAX", DIST_MAX_M),
    ]


def slot_position(leader, offset):
    """Where a follower should be: (lat, lon, height above home) from the
    leader's (lat, lon, alt_rel, heading_deg) and the follower's offset.
    Pass heading 0 for a shape that keeps its compass orientation."""
    lat, lon, alt, hdg = leader
    fw, rt, up = offset
    h = math.radians(hdg or 0.0)
    north = fw * math.cos(h) - rt * math.sin(h)
    east = fw * math.sin(h) + rt * math.cos(h)
    k = 111320.0 * math.cos(math.radians(lat))
    return lat + north / 111320.0, lon + east / k, (alt or 0.0) + up


def slot_error(leader, follower, offset):
    """(horizontal m, vertical m) between a follower and its slot."""
    slat, slon, salt = slot_position(leader, offset)
    flat, flon, falt = follower
    k = 111320.0 * math.cos(math.radians(slat))
    dn = (flat - slat) * 111320.0
    de = (flon - slon) * k
    return math.hypot(dn, de), abs((falt or 0.0) - salt)
