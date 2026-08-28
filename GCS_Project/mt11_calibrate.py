#!/usr/bin/env python3
"""
mt11_calibrate.py — work out which of the MT11's six int16 fields is
yaw, which is pitch, which is roll, and where each one's zero sits.

Why this exists
---------------
Your pod reports field 1 at about -173 deg while level. The MT11's pitch
range is -90..+20, so either that field is not pitch, or its zero is
somewhere other than horizontal. Guessing produces a HUD that looks
plausible and is wrong, which is worse than one that admits it does not
know. This measures it instead.

    python mt11_calibrate.py                # guided, moves nothing
    python mt11_calibrate.py --write        # also patch pod_thread.py
    python mt11_calibrate.py --ip 192.168.144.25

You move the gimbal by hand between four prompts. Nothing is commanded,
so this is safe to run with the pod mounted, though a bench is easier.

Each reading is the median of several samples, so a gimbal that is
micro-correcting on its stabilisation loop will not skew the result.
"""

from __future__ import annotations

import argparse
import os
import re
import statistics
import sys
import time

# mt11_logger.py sits in the repo's temp/ directory, not beside this
# file, so its folder has to go on the import path first.
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir, "temp"))

from mt11_logger import Pod, Cmd, DEFAULT_IP, SDK_PORT

N_SAMPLES = 15
AXES = ("yaw", "pitch", "roll")


# --------------------------------------------------------------------------
# Measurement
# --------------------------------------------------------------------------

def read_fields(pod: Pod, n: int = N_SAMPLES) -> list[float]:
    """Median of n attitude reads, per field. Median rejects the odd
    outlier from a dropped or late packet without needing a filter."""
    rows: list[tuple[int, ...]] = []
    deadline = time.monotonic() + 5.0
    while len(rows) < n and time.monotonic() < deadline:
        payload, _ = pod.request(Cmd.ATTITUDE, b"", timeout=0.4)
        if payload is not None:
            rows.append(pod.raw_fields)
        time.sleep(0.03)
    if not rows:
        raise RuntimeError("no attitude replies from the pod")
    return [statistics.median(r[i] for r in rows) for i in range(6)]


# The attitude payload is six int16s: three ANGLES then three RATES
# (yaw, pitch, roll, yaw_rate, pitch_rate, roll_rate). Only the first
# three can carry an axis. Rates are excluded deliberately: they spike
# far harder than any angle while the gimbal is moving, so anything that
# ranks fields by how much they changed will pick a rate every time.
ANGLE_FIELDS = (0, 1, 2)

# Raw units are tenths of a degree, so a full turn is 3600.
FULL_TURN_RAW = 3600.0


def wrap_raw(delta: float) -> float:
    """Shortest way round, in raw tenths of a degree.

    Angles are circular and this pod parks pitch at about -179.9, i.e.
    right on the +/-180 boundary. Plain subtraction turns a two-tenths
    wobble there into a 3598 jump, which then beats every genuine
    movement and captures whichever axis is being measured. Comparing
    the short way round removes that entirely.
    """
    while delta > FULL_TURN_RAW / 2:
        delta -= FULL_TURN_RAW
    while delta < -FULL_TURN_RAW / 2:
        delta += FULL_TURN_RAW
    return delta


def analyse(level: list[float], moved: list[float],
            expect_negative: bool) -> dict:
    """Which field moved, by how much, and in which direction.

    expect_negative describes the physical move: tilting down and rolling
    left should both drive their axis negative under the usual aerospace
    convention, so if the field went the other way the scale is inverted.
    """
    deltas = [wrap_raw(moved[i] - level[i]) for i in range(6)]
    ranked = sorted(ANGLE_FIELDS, key=lambda i: abs(deltas[i]), reverse=True)
    best, second = ranked[0], ranked[1]

    result = {
        "index": best,
        "delta": deltas[best],
        "runner_up": second,
        "runner_up_delta": deltas[second],
        "deltas": deltas,
        "inverted": (deltas[best] > 0) if expect_negative else (deltas[best] < 0),
        "confident": abs(deltas[best]) > 100          # 10 deg in raw units
                     and abs(deltas[best]) > 3 * abs(deltas[second]),
    }
    return result


def prompt(text: str) -> None:
    print()
    print("  " + text)
    input("  press Enter when the gimbal is holding still... ")


# --------------------------------------------------------------------------
# Reporting
# --------------------------------------------------------------------------

def describe(label: str, r: dict) -> None:
    print(f"\n  {label}")
    print(f"    moved most : f{r['index']}  by {r['delta']/10:+.1f} deg")
    print(f"    next       : f{r['runner_up']}  by {r['runner_up_delta']/10:+.1f} deg")
    if not r["confident"]:
        print("    !! NOT CONFIDENT — the move was too small, or two fields")
        print("       moved together. Redo this step with a bigger, cleaner")
        print("       motion along one axis only.")
    if r["inverted"]:
        print("    sign is inverted for this axis")


def build_map(level: list[float], results: dict[str, dict]) -> dict:
    out = {}
    for axis in AXES:
        r = results[axis]
        scale = -0.1 if r["inverted"] else 0.1
        # Offset makes the level attitude read zero on this axis.
        offset = -(level[r["index"]] * scale)
        out[axis] = {"index": r["index"], "scale": scale,
                     "offset": round(offset, 1)}
    return out


def render_map(m: dict) -> str:
    lines = ["AXIS_MAP = {"]
    for axis in AXES:
        a = m[axis]
        lines.append(f'    "{axis}":{"":<{6-len(axis)}}'
                     f'{{"index": {a["index"]}, "scale": {a["scale"]}, '
                     f'"offset": {a["offset"]}}},')
    lines.append("}")
    return "\n".join(lines)


def write_into_pod_thread(path: str, m: dict) -> bool:
    if not os.path.isfile(path):
        print(f"\n  Cannot patch: {path} not found.")
        return False
    src = open(path, encoding="utf-8").read()
    new_src, n = re.subn(r"AXIS_MAP = \{.*?\n\}", render_map(m), src,
                         count=1, flags=re.S)
    if not n:
        print(f"\n  Cannot patch: no AXIS_MAP block found in {path}.")
        return False
    new_src, n2 = re.subn(r"AXES_CONFIRMED = False",
                          "AXES_CONFIRMED = True", new_src, count=1)
    open(path, "w", encoding="utf-8").write(new_src)
    print(f"\n  Patched {path}  (AXIS_MAP updated"
          f"{', AXES_CONFIRMED = True' if n2 else ''})")
    return True


# --------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 axis mapping calibration")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--port", type=int, default=SDK_PORT)
    ap.add_argument("--write", action="store_true",
                    help="patch AXIS_MAP into pod_thread.py")
    ap.add_argument("--target", default="pod_thread.py")
    a = ap.parse_args()

    pod = Pod(a.ip, a.port)
    try:
        pod.open()
    except OSError as exc:
        print(f"Could not reach the pod: {exc}")
        return 2

    print("=" * 62)
    print("  MT11 AXIS CALIBRATION")
    print("=" * 62)
    print("  Four positions. Move the gimbal by hand; nothing is commanded.")
    print("  Hold each position still before pressing Enter.")

    try:
        prompt("1/4  Camera LEVEL, pointing straight forward.")
        level = read_fields(pod)
        print("       " + "  ".join(f"f{i}={v:.0f}" for i, v in enumerate(level)))

        prompt("2/4  Tilt the camera fully DOWN.")
        down = read_fields(pod)
        pitch = analyse(level, down, expect_negative=True)
        describe("PITCH (tilt down)", pitch)

        prompt("3/4  Back to LEVEL, then rotate the camera 90 deg RIGHT.")
        right = read_fields(pod)
        yaw = analyse(level, right, expect_negative=False)
        describe("YAW (rotate right)", yaw)

        prompt("4/4  Camera level again, then tilt the WHOLE POD to the LEFT.")
        rolled = read_fields(pod)
        roll = analyse(level, rolled, expect_negative=True)
        describe("ROLL (pod tilted left)", roll)
    except KeyboardInterrupt:
        print("\n  aborted")
        pod.close()
        return 1
    except RuntimeError as exc:
        print(f"\n  {exc}")
        pod.close()
        return 3

    results = {"yaw": yaw, "pitch": pitch, "roll": roll}
    chosen = [results[x]["index"] for x in AXES]

    print()
    print("=" * 62)
    if len(set(chosen)) != 3:
        print("  PROBLEM: two axes resolved to the same field "
              f"({chosen}).")
        print("  One of the moves was too small or mixed two axes together.")
        print("  Re-run and make each motion large and along one axis only.")
        pod.close()
        return 4
    if not all(results[x]["confident"] for x in AXES):
        print("  Some steps were not confident — treat the result below as")
        print("  provisional and re-run with larger movements.")

    mapping = build_map(level, results)
    print("  RESULT")
    print("=" * 62)
    for axis in AXES:
        m = mapping[axis]
        print(f"    {axis:<5} -> f{m['index']}   scale {m['scale']:+.1f}   "
              f"offset {m['offset']:+.1f} deg")

    print()
    print(render_map(mapping))

    # Sanity check against what the pod is reporting right now.
    print()
    print("  Verification — put the camera back to level and forward.")
    input("  press Enter... ")
    now = read_fields(pod)
    print()
    for axis in AXES:
        m = mapping[axis]
        val = now[m["index"]] * m["scale"] + m["offset"]
        print(f"    {axis:<5} reads {val:+7.1f} deg   (should be near 0)")
    print()
    print("  If those are not all close to zero, the level reference in")
    print("  step 1 was off. Re-run rather than trusting it.")

    if a.write:
        write_into_pod_thread(a.target, mapping)
    else:
        print(f"\n  Paste the AXIS_MAP block above into {a.target} and set")
        print("  AXES_CONFIRMED = True, or re-run with --write to do it here.")

    pod.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())