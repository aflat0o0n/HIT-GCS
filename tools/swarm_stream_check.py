#!/usr/bin/env python
"""Telemetry on a lossy shared link: every drone gets everything it needs.

The GCS asks each drone for its telemetry rates (position, GPS, EKF, battery,
home ...) when it joins. On a link that loses messages - ESP-NOW has no
retries - one of those requests can be lost, and that message then never
comes: a drone without GPS or EKF status never looks ready, and Arm is
refused for good. Seen in 4 of 6 runs at 3 % loss before the GCS watched its
streams; it now asks again for any message that stays silent.

Three ArduCopter SITL drones on ONE UDP link losing LOSS (default 3 %) of the
MAVLink messages each way, started RUNS times (default 5). Each time, within
90 s, every drone must show EKF ok, a 3D fix, a home position, a position and
a battery voltage in the GCS engine.

    python tools/swarm_stream_check.py
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_stream_check"))
os.environ["OUT_DIR"] = WORK
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS"))

import swarm_plan_check as spc                                  # noqa: E402  (SITL + lossy link helpers)
from swarm_engine import SwarmEngine                            # noqa: E402

RUNS = int(os.environ.get("RUNS", "5"))
NEEDED = ("ekf_ok", "gps_fix", "home", "lat", "batt_v")


def main():
    ok_runs = 0
    for it in range(RUNS):
        spc.PROCS.clear()
        for i, sid in enumerate(spc.DRONES):
            spc.start_sitl(i, sid)
        time.sleep(7)
        link = spc.LossyLink([5762 + 10 * i for i in range(3)], 14595 + it)
        link.start()
        eng = SwarmEngine()
        eng.add_link(f"udpin:0.0.0.0:{14595 + it}")
        t0, ready = time.time(), False
        while time.time() - t0 < 90:
            vs = {v["sysid"]: v for v in eng.snapshot()["vehicles"]}
            if len(vs) == 3 and all(v.get("ekf_ok") and (v.get("gps_fix") or 0) >= 3
                                    and all(v.get(k) for k in NEEDED) for v in vs.values()):
                ready = True
                break
            time.sleep(1)
        vs = {v["sysid"]: v for v in eng.snapshot()["vehicles"]}
        missing = {s: [k for k in NEEDED if not v.get(k)] for s, v in vs.items()}
        ok_runs += ready
        print(f"[{'PASS' if ready else 'FAIL'}] run {it + 1}: all three drones complete in "
              f"{time.time() - t0:.0f} s; missing {missing}; link lost {link.dropped} of {link.sent}", flush=True)
        eng.shutdown()
        for p in spc.PROCS:
            p.terminate()
            try:
                p.wait(10)
            except Exception:
                p.kill()
        time.sleep(3)
    print(f"\nswarm stream check: {ok_runs}/{RUNS} checks passed", flush=True)
    return RUNS - ok_runs


if __name__ == "__main__":
    os._exit(main())
