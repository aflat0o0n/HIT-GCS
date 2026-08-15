#!/usr/bin/env python3
"""
mt11_imagemode.py — find how the MT11 switches between its sensors.

The blind sweep showed 0x10 answering with two bytes (00 02), which is
the shape of a get-image-mode reply. Its setter, 0x11, stayed silent -
but the sweep sent it with an EMPTY payload, and a setter with no
argument is not really being asked anything. This tries real arguments.

The method is a readback loop rather than a guess: write a candidate
value with 0x11, read 0x10 straight back, and see whether the reported
mode changed. Whatever makes 0x10 report a different value is the
control, regardless of what any document says the field means.

    python mt11_imagemode.py                 # 1-byte arguments, 0..7
    python mt11_imagemode.py --two-byte      # also try 2-byte arguments
    python mt11_imagemode.py --restore 0 2   # put a known value back

This only changes which sensor feeds the video stream, which is
reversible and does not move the gimbal. Watch the RTSP stream in VLC
while it runs: the picture changing is the real confirmation, more
reliable than the reported mode value.
"""

from __future__ import annotations

import argparse
import sys
import time

from mt11_logger import Pod, DEFAULT_IP, SDK_PORT

GET_IMAGE_MODE = 0x10
SET_IMAGE_MODE = 0x11


def read_mode(pod: Pod) -> bytes | None:
    payload, _ = pod.request(GET_IMAGE_MODE, b"", timeout=0.8)
    return payload


def try_set(pod: Pod, data: bytes) -> tuple[bytes | None, bytes | None]:
    """Write a candidate, then read the mode back. Returns (ack, mode)."""
    ack, _ = pod.request(SET_IMAGE_MODE, data, timeout=0.8)
    time.sleep(0.4)                     # let the sensor actually switch
    return ack, read_mode(pod)


def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 image-mode prober")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--port", type=int, default=SDK_PORT)
    ap.add_argument("--two-byte", action="store_true",
                    help="also try two-byte arguments")
    ap.add_argument("--max", type=int, default=7,
                    help="highest value to try (default 7)")
    ap.add_argument("--restore", nargs="+", type=int, default=None,
                    metavar="BYTE",
                    help="write these bytes and exit, e.g. --restore 0 2")
    a = ap.parse_args()

    pod = Pod(a.ip, a.port)
    try:
        pod.open()
    except OSError as exc:
        print(f"Could not reach the pod: {exc}")
        return 2

    baseline = read_mode(pod)
    if baseline is None:
        print("0x10 did not answer, so there is nothing to read back "
              "against. Power-cycle the pod and try again.")
        pod.close()
        return 3
    print(f"Starting image mode: {baseline.hex(' ')}")

    if a.restore is not None:
        data = bytes(a.restore)
        ack, mode = try_set(pod, data)
        print(f"wrote {data.hex(' ')}  ->  ack "
              f"{ack.hex(' ') if ack else 'none'}, "
              f"mode now {mode.hex(' ') if mode else 'unreadable'}")
        pod.close()
        return 0

    print()
    print("Watch rtsp://%s:8554/video1 in VLC while this runs." % a.ip)
    print("A changed picture is better proof than a changed number.")
    print()
    print(f"  {'SENT':<10} {'ACK':<8} {'MODE AFTER':<12} RESULT")
    print(f"  {'-'*10} {'-'*8} {'-'*12} {'-'*20}")

    found = []
    candidates = [bytes([v]) for v in range(a.max + 1)]
    if a.two_byte:
        candidates += [bytes([hi, lo])
                       for hi in range(a.max + 1) for lo in range(3)]

    for data in candidates:
        ack, mode = try_set(pod, data)
        if mode is None:
            note = "no readback"
        elif mode != baseline:
            note = "CHANGED"
            found.append((data, mode))
            baseline = mode              # track from the new state
        else:
            note = "no change"
        print(f"  {data.hex(' '):<10} "
              f"{(ack.hex(' ') if ack else '--'):<8} "
              f"{(mode.hex(' ') if mode else '--'):<12} {note}")

    print()
    if found:
        print("Arguments that moved the image mode:")
        for data, mode in found:
            print(f"  0x11 <- {data.hex(' ')}   gave mode {mode.hex(' ')}")
        print()
        print("Match these against what you saw in VLC to label them.")
        print("Restore with:  python mt11_imagemode.py --restore 0 2")
    else:
        print("Nothing changed the reported mode. Either 0x11 is not the")
        print("setter on this pod, or it needs a payload shape not tried")
        print("here. The MT11 SDK document from Reebot would settle it.")

    pod.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
