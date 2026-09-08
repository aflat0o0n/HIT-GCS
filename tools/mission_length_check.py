#!/usr/bin/env python
"""Check the Plan screen's mission-length arithmetic. No SITL, no GUI.

The distance itself is checked against an INDEPENDENT formula - the
spherical law of cosines, on the same sphere - rather than against numbers
this module produced earlier. Two derivations agreeing to a metre is
evidence; one derivation agreeing with itself is not.

    python tools/mission_length_check.py
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import gcs_frontend_pyqt6 as g                                # noqa: E402

WAYPOINT = g.mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
VTOL_TAKEOFF = g.mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF
RTL = g.mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
DO_JUMP = g.mavutil.mavlink.MAV_CMD_DO_JUMP
DELAY = g.mavutil.mavlink.MAV_CMD_CONDITION_DELAY

RESULTS = []


def check(name, got, want, tol=None):
    ok = (abs(got - want) <= tol) if tol is not None else (got == want)
    RESULTS.append((name, ok))
    print(("  ok    " if ok else "  FAIL  ") + name)
    if not ok:
        print("        got  %r\n        want %r (tol %r)" % (got, want, tol))


def wp(lat, lon, command=WAYPOINT):
    return {"lat": lat, "lon": lon, "alt": 50.0, "command": command,
            "frame": 3}


def law_of_cosines_m(lat1, lon1, lat2, lon2):
    """Independent great-circle distance, same sphere, different formula."""
    r = 6371008.8
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    c = math.sin(p1) * math.sin(p2) + math.cos(p1) * math.cos(p2) * math.cos(dl)
    return r * math.acos(max(-1.0, min(1.0, c)))


def main():
    # --- the distance function itself, against a different derivation ----
    pairs = [(33.675, 72.95, 33.680, 72.96),          # a short leg
             (33.675, 72.95, 33.900, 73.40),          # a long one
             (33.675, 72.95, 33.675, 72.95),          # zero
             (0.0, 0.0, 0.0, 1.0),                    # a degree on the equator
             (51.5, -0.13, 40.71, -74.0)]             # London - New York
    for lat1, lon1, lat2, lon2 in pairs:
        mine = g.haversine_m(lat1, lon1, lat2, lon2)
        theirs = law_of_cosines_m(lat1, lon1, lat2, lon2)
        check("haversine matches law of cosines %.3f,%.3f -> %.3f,%.3f"
              % (lat1, lon1, lat2, lon2), mine, theirs, tol=1.0)

    # A degree of longitude on the equator is a known quantity.
    check("one degree on the equator is ~111.2 km",
          g.haversine_m(0.0, 0.0, 0.0, 1.0), 111195.0, tol=50.0)

    # --- what counts as a leg ------------------------------------------
    home = {"lat": 33.675, "lon": 72.95, "alt": 520.0}
    leg = g.haversine_m(33.675, 72.95, 33.680, 72.96)

    metres, legs, from_home = g.mission_length_m([wp(33.680, 72.96)], home)
    check("home to one waypoint is one leg", legs, 1)
    check("...and its length", metres, leg, tol=0.01)
    check("...and it says it started from home", from_home, True)

    metres, legs, from_home = g.mission_length_m([wp(33.680, 72.96)], None)
    check("no home, one waypoint: nothing to measure", legs, 0)
    check("...so no distance", metres, 0.0)
    check("...and it says so", from_home, False)

    two = [wp(33.680, 72.96), wp(33.685, 72.97)]
    metres, legs, _ = g.mission_length_m(two, None)
    check("no home, two waypoints: one leg", legs, 1)
    check("...measured between them", metres,
          g.haversine_m(33.680, 72.96, 33.685, 72.97), tol=0.01)

    metres, legs, _ = g.mission_length_m(two, home)
    check("with home the same plan gains the leg out to waypoint 1", legs, 2)
    check("...and the length grows by exactly that leg", metres,
          leg + g.haversine_m(33.680, 72.96, 33.685, 72.97), tol=0.01)

    # --- items that carry no position ----------------------------------
    with_extras = [wp(33.680, 72.96),
                   wp(0.0, 0.0, DO_JUMP),
                   wp(0.0, 0.0, DELAY),
                   wp(33.685, 72.97)]
    plain, _, _ = g.mission_length_m(two, home)
    mixed, mixed_legs, _ = g.mission_length_m(with_extras, home)
    check("DO_ and CONDITION_ items add no distance", mixed, plain, tol=0.01)
    check("...and no legs", mixed_legs, 2)

    # A positioned row that was never placed still holds 0/0. Counting it
    # would route the mission through Null Island - about 3700 km away.
    never_placed = [wp(33.680, 72.96), wp(0.0, 0.0), wp(33.685, 72.97)]
    unplaced, unplaced_legs, _ = g.mission_length_m(never_placed, home)
    check("an unplaced 0/0 waypoint is not flown through", unplaced, plain,
          tol=0.01)
    check("...and adds no leg", unplaced_legs, 2)

    # --- a takeoff is flown to, RTL is not a destination -----------------
    takeoff_first = [wp(33.680, 72.96, VTOL_TAKEOFF), wp(33.685, 72.97)]
    t_metres, t_legs, _ = g.mission_length_m(takeoff_first, home)
    check("a positioned takeoff is a point on the path", t_legs, 2)
    check("...and measures the same as a plain waypoint there", t_metres,
          plain, tol=0.01)

    with_rtl = two + [wp(0.0, 0.0, RTL)]
    r_metres, r_legs, _ = g.mission_length_m(with_rtl, home)
    check("RTL adds no distance - the return leg is not counted", r_metres,
          plain, tol=0.01)
    check("...and no leg", r_legs, 2)

    # --- degenerate input ------------------------------------------------
    check("an empty plan is zero", g.mission_length_m([], home)[0], 0.0)
    check("...with no legs", g.mission_length_m([], home)[1], 0)
    check("an empty plan does not claim a home start",
          g.mission_length_m([], home)[2], False)

    # --- order matters, and a reorder changes the total ------------------
    far = [wp(33.680, 72.96), wp(33.900, 73.40), wp(33.685, 72.97)]
    near = [wp(33.680, 72.96), wp(33.685, 72.97), wp(33.900, 73.40)]
    check("visiting the far point in the middle is longer",
          g.mission_length_m(far, home)[0] > g.mission_length_m(near, home)[0],
          True)

    passed = sum(1 for _, ok in RESULTS if ok)
    print("\n%d/%d checks passed" % (passed, len(RESULTS)))
    return 0 if passed == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
