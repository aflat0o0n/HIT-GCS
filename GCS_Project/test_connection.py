# SITL connection test - checks if telemetry is coming through
from pymavlink import mavutil

print("Connecting to SITL on tcp:127.0.0.1:5762 ...")
master = mavutil.mavlink_connection('tcp:127.0.0.1:5762')

print("Waiting for heartbeat...")
master.wait_heartbeat()
print(f"Heartbeat received! System {master.target_system}, Component {master.target_component}")
print("Connection works! Reading 10 messages:\n")

count = 0
while count < 10:
    msg = master.recv_match(blocking=True)
    if msg is None:
        continue
    mtype = msg.get_type()
    if mtype in ("GLOBAL_POSITION_INT", "VFR_HUD", "SYS_STATUS", "GPS_RAW_INT", "HEARTBEAT"):
        print(f"  {mtype}: {msg.to_dict()}")
        count += 1

print("\nSUCCESS! Data is flowing. Ready to connect your HIT app.")