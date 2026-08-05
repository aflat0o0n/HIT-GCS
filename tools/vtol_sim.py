#!/usr/bin/env python
"""Minimal MAVLink QuadPlane simulator.

Stands in for the SITL that Mission Planner launches, on boxes that have no
Mission Planner and no ArduPilot build. It speaks MAVLink 2 as sysid 1 and
streams a scripted VTOL sortie out of the Taxila map area: vertical take-off,
transition to fixed wing, a circuit through a full range of headings,
transition back, land.

By default it listens on tcp 127.0.0.1:5762 as a server, which is the topology
Mission Planner's SITL uses and what the GCS's Connect defaults point at:

    --link tcpin:127.0.0.1:5762     MP SITL on the same PC          (default)
    --link udpout:127.0.0.1:14550   a Mission Planner UDP forward
    --mp-noise                      also put Mission-Planner-shaped traffic on
                                    the link: GCS heartbeats from sysid 255 and
                                    COMMAND_ACKs addressed to it, which the GCS
                                    is supposed to ignore rather than act on

Only exists to answer questions about what the GCS *displays*, so it models
kinematics, not aerodynamics. Real SITL remains the authority on how a vehicle
behaves.
"""
import argparse
import math
import os
import sys
import threading
import time

# Real SITL and Mission Planner talk MAVLink 2; must be set before the import.
os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil    # noqa: E402

LAT0, LON0 = 33.675, 72.95        # map centre / home
ALT0 = 520.0                       # AMSL ground level, metres
SYSID, COMPID = 1, 1

# ArduPlane custom modes
M_QLOITER, M_QHOVER, M_AUTO, M_QRTL, M_QLAND, M_FBWA, M_CRUISE = 19, 18, 10, 21, 20, 5, 7

MAV = mavutil.mavlink

# ---------------------------------------------------------------- kinematics
class Vehicle:
    def __init__(self):
        self.lat, self.lon = LAT0, LON0
        self.alt = 0.0            # relative
        self.hdg = 0.0            # deg
        self.gs = 0.0             # ground speed m/s
        self.climb = 0.0
        self.armed = False
        self.mode = M_QLOITER
        self.vtol = 3             # MC
        self.landed = 1           # ON_GROUND
        self.roll = self.pitch = 0.0

    def step(self, dt):
        d = self.gs * dt
        br = math.radians(self.hdg)
        self.lat += (d * math.cos(br)) / 111320.0
        self.lon += (d * math.sin(br)) / (111320.0 * math.cos(math.radians(self.lat)))
        self.alt = max(0.0, self.alt + self.climb * dt)


V = Vehicle()
RUNNING = True
MP_NOISE = False        # put Mission-Planner-shaped traffic on the same link


def send_stream(m):
    """Telemetry streams, roughly at the rates a real quadplane uses."""
    t0 = time.time()
    n = 0
    while RUNNING:
        n += 1
        now = time.time()
        boot = int((now - t0) * 1000)
        base = MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if V.armed:
            base |= MAV.MAV_MODE_FLAG_SAFETY_ARMED
        # 10 Hz: position + attitude (what drives the map marker)
        m.mav.global_position_int_send(
            boot, int(V.lat * 1e7), int(V.lon * 1e7),
            int((ALT0 + V.alt) * 1000), int(V.alt * 1000),
            0, 0, 0, int(V.hdg * 100) % 36000)
        m.mav.attitude_send(boot, math.radians(V.roll), math.radians(V.pitch),
                            math.radians(V.hdg), 0, 0, 0)
        if n % 2 == 0:            # 5 Hz
            m.mav.vfr_hud_send(V.gs + 1.0, V.gs, int(V.hdg) % 360,
                               int(min(100, V.gs * 3 + (40 if V.armed else 0))),
                               ALT0 + V.alt, V.climb)
        if n % 5 == 0:            # 2 Hz
            # 20 = MAV_TYPE_VTOL_QUADROTOR; the bridge maps it to "vtol"
            m.mav.heartbeat_send(20,
                                 MAV.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                 base, V.mode, MAV.MAV_STATE_ACTIVE)
            m.mav.sys_status_send(0, 0, 0, 300, 24600, 1500, 87,
                                  0, 0, 0, 0, 0, 0)
            m.mav.gps_raw_int_send(boot, 3, int(V.lat * 1e7), int(V.lon * 1e7),
                                   int((ALT0 + V.alt) * 1000), 80, 90,
                                   int(V.gs * 100), int(V.hdg * 100) % 36000, 18)
            m.mav.extended_sys_state_send(V.vtol, V.landed)
        if n % 10 == 0:           # 1 Hz
            m.mav.ekf_status_report_send(1 | 2 | 4 | 8 | 16, 0.3, 0.2, 0.1, 0.2, 0.1, 0.0)
            m.mav.mission_current_send(0)
            m.mav.nav_controller_output_send(0, 0, 0, int(V.hdg) % 360, 0, 0, 0, 0)
            m.mav.home_position_send(int(LAT0 * 1e7), int(LON0 * 1e7),
                                     int(ALT0 * 1000), 0, 0, 0,
                                     [1.0, 0, 0, 0], 0, 0, 0)
            if MP_NOISE:
                _mission_planner_traffic(m)
        time.sleep(0.1)


def _mission_planner_traffic(m):
    """What a Mission Planner sharing this link looks like on the wire.

    A router (or an MP UDP forward) hands us MP's own packets as well as the
    vehicle's: heartbeats from sysid 255 announcing MAV_TYPE_GCS, and
    COMMAND_ACKs addressed to MP rather than to us. The GCS is supposed to
    ignore both instead of letting them drive vehicle state, so the sim can
    emit them on demand and the check can prove it does.
    """
    src_s, src_c = m.mav.srcSystem, m.mav.srcComponent
    try:
        m.mav.srcSystem, m.mav.srcComponent = 255, 190
        m.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID,
                             0, 0, MAV.MAV_STATE_ACTIVE)
    finally:
        m.mav.srcSystem, m.mav.srcComponent = src_s, src_c
    # an ACK for a command MP sent, addressed to MP (sysid 255), not to us
    m.mav.command_ack_send(MAV.MAV_CMD_COMPONENT_ARM_DISARM,
                           MAV.MAV_RESULT_ACCEPTED, 0, 0, 255, 190)


def ack_loop(m):
    """Keep the GCS happy: ACK anything it commands."""
    while RUNNING:
        try:
            msg = m.recv_match(blocking=True, timeout=1)
        except Exception:
            break
        if msg is None:
            continue
        t = msg.get_type()
        if t == "COMMAND_LONG":
            if msg.command == MAV.MAV_CMD_COMPONENT_ARM_DISARM:
                V.armed = bool(msg.param1)
                print(f"[sim] GCS {'ARM' if msg.param1 else 'DISARM'} command")
            m.mav.command_ack_send(msg.command, MAV.MAV_RESULT_ACCEPTED)
        elif t == "SET_MODE":
            V.mode = msg.custom_mode
        elif t == "COMMAND_INT":
            m.mav.command_ack_send(msg.command, MAV.MAV_RESULT_ACCEPTED)


def say(m, text):
    m.mav.statustext_send(MAV.MAV_SEVERITY_INFO, text.encode()[:50])
    print(f"[sim] {text}")


def fly(m):
    """The sortie. Each phase advances the kinematic state at 20 Hz."""
    def phase(seconds, fn, label=None):
        if label:
            say(m, label)
        steps = int(seconds * 20)
        for i in range(steps):
            fn(i / 20.0, i / max(1, steps - 1))
            V.step(0.05)
            time.sleep(0.05)

    # 1. sitting on the pad
    phase(4, lambda t, f: None, "Pre-arm: 3D fix, EKF ready")

    # 2. arm + vertical take-off to 60 m in multicopter mode
    V.armed = True
    V.mode = M_QHOVER
    V.landed = 3          # TAKEOFF
    say(m, "Armed - QuadPlane VTOL takeoff")

    def climb(t, f):
        V.climb = 6.0 if V.alt < 60 else 0.0
        V.gs = 0.5
        V.landed = 2 if V.alt > 3 else 3
    phase(12, climb)

    # 3. transition to fixed wing: accelerate forward, rotors tilt/stop
    V.climb = 0.0
    V.vtol = 1            # TRANSITION_TO_FW
    V.landed = 2          # IN_AIR

    def trans(t, f):
        V.gs = 2 + f * 24
        V.pitch = 5 * (1 - f)
    phase(8, trans, "Transitioning to fixed wing")
    V.vtol = 4            # FW
    V.mode = M_CRUISE
    V.pitch = 0.0

    # 4. fixed-wing circuit - a racetrack so the marker sweeps all headings
    def leg(t, f):
        V.gs = 26.0
        V.climb = 0.0

    def turn(rate):
        def _t(t, f):
            V.gs = 24.0
            V.hdg = (V.hdg + rate * 0.05) % 360
            V.roll = 25 * (1 if rate > 0 else -1)
        return _t

    say(m, "Cruise - flying circuit")
    phase(14, leg)                    # north
    phase(15, turn(12), "Right turn onto downwind")   # 180 deg
    V.roll = 0.0
    phase(16, leg)                    # south
    phase(15, turn(12), "Right turn onto final")      # 180 deg
    V.roll = 0.0
    phase(10, leg)                    # north, back over home

    # 5. transition back to multicopter and descend
    V.vtol = 2            # TRANSITION_TO_MC
    V.mode = M_QRTL

    def back(t, f):
        V.gs = 26 * (1 - f) + 1
        V.climb = -1.0
    phase(8, back, "Transition back to multicopter (QRTL)")
    V.vtol = 3            # MC

    def land(t, f):
        V.gs = 0.4
        V.climb = -4.0 if V.alt > 1 else 0.0
    V.mode = M_QLAND
    phase(18, land, "QLAND - descending")

    V.armed = False
    V.landed = 1
    V.gs = V.climb = 0.0
    say(m, "Landed and disarmed")
    for _ in range(40):
        time.sleep(0.1)


def main():
    global MP_NOISE
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--link", default="tcpin:127.0.0.1:5762",
                    help="pymavlink connection string to serve on "
                         "(default tcpin:127.0.0.1:5762, as MP's SITL)")
    ap.add_argument("--mp-noise", action="store_true",
                    help="also emit Mission-Planner-shaped traffic (sysid 255 "
                         "GCS heartbeats, ACKs addressed to MP)")
    args = ap.parse_args()
    MP_NOISE = args.mp_noise

    print(f"[sim] link {args.link}"
          f"{' + Mission Planner traffic' if MP_NOISE else ''} ...", flush=True)
    m = mavutil.mavlink_connection(args.link, source_system=SYSID,
                                   source_component=COMPID)
    print("[sim] GCS connected", flush=True)
    threading.Thread(target=send_stream, args=(m,), daemon=True).start()
    threading.Thread(target=ack_loop, args=(m,), daemon=True).start()
    try:
        fly(m)
    finally:
        global RUNNING
        RUNNING = False
    print("[sim] sortie complete", flush=True)


if __name__ == "__main__":
    main()
