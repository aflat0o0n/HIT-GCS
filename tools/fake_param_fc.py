#!/usr/bin/env python
"""Fake ArduPlane flight controller: heartbeat and the parameter protocol only.

tools/vtol_sim.py has no parameters, so this stands in for SITL when checking a
page that reads and writes them. Listens on tcp 127.0.0.1:5762 (the GCS default)
and dumps its parameters to $PARAM_STATE (default ./params_state.json) after
every change, so a check can see what the "vehicle" really stored.

    python tools/fake_param_fc.py [NAME_TO_OMIT ...]
"""
import json, os, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil
MAV = mavutil.mavlink
STATE = os.path.abspath(os.environ.get("PARAM_STATE", "params_state.json"))
P = {"BATT_LOW_VOLT": 0.0, "BATT_LOW_MAH": 0.0, "BATT_LOW_TIMER": 10.0,
     "BATT_FS_LOW_ACT": 0.0, "THR_FS_VALUE": 950.0, "THR_FAILSAFE": 1.0,
     "FS_GCS_ENABL": 0.0, "FS_SHORT_ACTN": 0.0, "FS_LONG_ACTN": 0.0,
     "MAV_GCS_SYSID": 255.0, "MAV_GCS_SYSID_HI": 0.0,   # ArduPlane 4.7 defaults
     "ARSPD_FBW_MIN": 12.0}
for n in sys.argv[1:]:
    P.pop(n, None)            # simulate firmware without a parameter
TYPES = {n: MAV.MAV_PARAM_TYPE_REAL32 if n == "BATT_LOW_VOLT" else MAV.MAV_PARAM_TYPE_INT16 for n in P}
def dump(): json.dump(P, open(STATE, "w"))
dump()
m = mavutil.mavlink_connection("tcpin:127.0.0.1:5762", source_system=1, source_component=1)
names = list(P)
def send(n):
    m.mav.param_value_send(n.encode(), P[n], TYPES[n], len(P), names.index(n))
last = 0
while True:
    if time.time() - last > 1:
        last = time.time()
        try:
            m.mav.heartbeat_send(MAV.MAV_TYPE_VTOL_QUADROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, 81, 0, MAV.MAV_STATE_STANDBY)
        except Exception:
            pass
    msg = m.recv_match(blocking=True, timeout=0.1)
    if msg is None: continue
    t = msg.get_type()
    if t == "PARAM_REQUEST_READ":
        n = msg.param_id
        if n in P: send(n)
    elif t == "PARAM_REQUEST_LIST":
        for n in names: send(n)
    elif t == "PARAM_SET":
        n = msg.param_id
        if n in P:
            v = msg.param_value
            if TYPES[n] != MAV.MAV_PARAM_TYPE_REAL32: v = float(round(v))
            P[n] = v; dump(); send(n)
            print("[fc] set", n, v, flush=True)
