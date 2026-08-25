#!/usr/bin/env python
"""Prove a TAKEOFF waypoint is still flown to, not skipped.

The bug this guards: ArduPilot's NAV_TAKEOFF / NAV_VTOL_TAKEOFF use only the
ALTITUDE of their mission item. Plan waypoint 1 as a takeoff and waypoint 2 as
a waypoint, and the aircraft climbs at HOME and flies straight to waypoint 2 -
the position drawn for waypoint 1 is never visited. mavlink_bridge answers it
by following every positioned takeoff with a real NAV_WAYPOINT at that same
spot (expand_takeoff_legs), so the drawn route is the flown route.

This checks the expansion itself and, through a fake flight controller, the
exact MISSION_ITEM_INT stream mission_upload puts on the wire - no vehicle,
no SITL, no GUI:

    python tools/takeoff_leg_check.py

Exits non-zero on the first failed check, so it can gate a commit. The flying
end of the same behaviour is covered by tools/vtol_full_flight.py against real
ArduPlane SITL (docs/development/testing-with-sitl.md).
"""
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS"))

from pymavlink import mavutil                                    # noqa: E402

from mavlink_bridge import Bridge, expand_takeoff_legs           # noqa: E402

TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
VTOL_TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF
WAYPOINT = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
RTL = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH

CHECKS = []


def check(name):
    def wrap(fn):
        CHECKS.append((name, fn))
        return fn
    return wrap


def wp(lat, lon, alt=20.0, command=WAYPOINT, **kw):
    """One plan row, exactly as the Plan window stores it."""
    item = {"lat": lat, "lon": lon, "alt": alt, "command": command,
            "frame": mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            "param1": 0.0, "param2": 0.0, "param3": 0.0, "param4": 0.0}
    item.update(kw)
    return item


# --------------------------------------------------------------------------
# expand_takeoff_legs
# --------------------------------------------------------------------------
@check("takeoff on waypoint 1 gains the leg to waypoint 1")
def _reported_case():
    plan = [wp(33.6750, 72.9500, 50.0, TAKEOFF, param1=15.0),
            wp(33.6800, 72.9600, 60.0)]
    out = expand_takeoff_legs(plan)
    assert len(out) == 3, out
    assert out[0]["command"] == TAKEOFF
    assert out[0]["param1"] == 15.0, "takeoff lost its minimum pitch"
    assert out[1]["command"] == WAYPOINT
    assert (out[1]["lat"], out[1]["lon"]) == (33.6750, 72.9500)
    assert out[1]["alt"] == 50.0
    assert out[1]["param1"] == 0, "min pitch became a hold time"
    assert out[2]["lat"] == 33.6800, "waypoint 2 moved"


@check("expansion is idempotent")
def _idempotent():
    plan = [wp(33.6750, 72.9500, 50.0, TAKEOFF), wp(33.6800, 72.9600)]
    once = expand_takeoff_legs(plan)
    assert expand_takeoff_legs(once) == once, "a second Write stacked a copy"
    # Same for a plan read back off the vehicle, where the leg is already there.
    assert len(expand_takeoff_legs(expand_takeoff_legs(once))) == 3


@check("a takeoff with no position is left alone")
def _no_position():
    plan = [wp(0.0, 0.0, 50.0, TAKEOFF), wp(33.68, 72.96)]
    assert len(expand_takeoff_legs(plan)) == 2, "invented a leg at 0/0"


@check("VTOL_TAKEOFF is expanded too, last item included")
def _vtol_last():
    out = expand_takeoff_legs([wp(33.675, 72.95, 40.0, VTOL_TAKEOFF)])
    assert len(out) == 2 and out[1]["command"] == WAYPOINT, out


@check("a plan without a takeoff is untouched")
def _plain_plan():
    plan = [wp(33.675, 72.95), wp(33.68, 72.96), wp(0, 0, 0, RTL)]
    assert expand_takeoff_legs(plan) == plan


@check("the added leg keeps the takeoff's altitude frame")
def _frame_kept():
    out = expand_takeoff_legs([wp(33.675, 72.95, 500.0, TAKEOFF,
                                  frame=mavutil.mavlink.MAV_FRAME_GLOBAL)])
    assert out[1]["frame"] == mavutil.mavlink.MAV_FRAME_GLOBAL, out[1]


@check("the caller's plan is not mutated")
def _no_mutation():
    plan = [wp(33.675, 72.95, 50.0, TAKEOFF), wp(33.68, 72.96)]
    before = [dict(row) for row in plan]
    expand_takeoff_legs(plan)
    assert plan == before, "the Plan window's list was edited under it"


# --------------------------------------------------------------------------
# Bridge.mission_upload, against a flight controller that only answers
# --------------------------------------------------------------------------
class _Msg:
    def __init__(self, msg_type, **fields):
        self._type = msg_type
        self.__dict__.update(fields)

    def get_type(self):
        return self._type


class _FakeMav:
    """Requests every item in order and accepts, like a real FC."""

    def __init__(self, bridge):
        self.bridge = bridge
        self.sent = []

    def mission_count_send(self, tsys, tcomp, count, mission_type):
        threading.Thread(target=self._request, args=(count,),
                         daemon=True).start()

    def _request(self, count):
        for seq in range(count):
            self.bridge._feed(_Msg("MISSION_REQUEST_INT", seq=seq))
            time.sleep(0.005)
        self.bridge._feed(_Msg("MISSION_ACK",
                               type=mavutil.mavlink.MAV_MISSION_ACCEPTED))

    def mission_item_int_send(self, tsys, tcomp, seq, frame, command, current,
                              autocontinue, p1, p2, p3, p4, x, y, z,
                              mission_type):
        self.sent.append({"seq": seq, "command": command, "lat": x / 1e7,
                          "lon": y / 1e7, "alt": z, "param1": p1,
                          "current": current, "mission_type": mission_type})


def _offline_bridge():
    """A Bridge wired to _FakeMav instead of a link."""
    bridge = Bridge()
    bridge.connected = True

    def feed(msg):
        with bridge._subs_lock:
            for q in bridge._subs.get(msg.get_type(), []):
                q.put(msg)

    bridge._feed = feed
    master = type("_Master", (), {})()
    master.target_system = 1
    master.target_component = 1
    master.mav = _FakeMav(bridge)
    bridge.master = master
    return bridge


@check("mission_upload writes home, takeoff, the leg, then waypoint 2")
def _upload_stream():
    bridge = _offline_bridge()
    progress = []
    result = bridge.mission_upload(
        [wp(33.6750, 72.9500, 50.0, TAKEOFF, param1=15.0),
         wp(33.6800, 72.9600, 60.0)],
        on_progress=lambda sent, total: progress.append((sent, total)))
    sent = bridge.master.mav.sent
    assert len(sent) == 4, sent
    assert sent[0]["seq"] == 0 and sent[0]["current"] == 1, "home item"
    assert sent[1]["command"] == TAKEOFF and sent[1]["param1"] == 15.0
    assert sent[2]["command"] == WAYPOINT
    assert round(sent[2]["lat"], 6) == 33.675
    assert round(sent[2]["lon"], 6) == 72.95
    assert round(sent[3]["lat"], 6) == 33.68, "waypoint 2 must come last"
    assert result["accepted"] and result["waypoints"] == 3
    assert result["takeoff_legs_added"] == 1, result
    assert progress[-1] == (3, 3), progress


@check("fence uploads are never expanded")
def _fence_untouched():
    bridge = _offline_bridge()
    vertex = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
    result = bridge.mission_upload(
        [wp(33.60, 72.90, 0.0, vertex, param1=3)], kind="fence")
    sent = bridge.master.mav.sent
    assert len(sent) == 1, sent          # no home item, no added leg
    assert result["takeoff_legs_added"] == 0


def main():
    failed = 0
    for name, fn in CHECKS:
        try:
            fn()
        except AssertionError as exc:
            failed += 1
            print(f"FAIL  {name}\n        {exc}")
        except Exception as exc:                     # noqa: BLE001
            failed += 1
            print(f"ERROR {name}\n        {type(exc).__name__}: {exc}")
        else:
            print(f"ok    {name}")
    print(f"\n{len(CHECKS) - failed}/{len(CHECKS)} checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
