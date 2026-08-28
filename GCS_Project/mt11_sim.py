#!/usr/bin/env python3
"""
mt11_sim.py
===========

A minimal UDP simulator of the MT11's SDK port. It speaks the same
0x5566 framing and answers the read-only commands with plausible data,
sweeping the gimbal slowly so the attitude log has something to show.

Use it to exercise mt11_probe_log.py, payload_thread.py and your GCS
wiring at a desk, without the pod powered up.

    python mt11_sim.py                  # listen on 127.0.0.1:37260
    python mt11_sim.py --port 37260 --loss 0.05 --delay 25

Then point the tools at it:

    python mt11_probe_log.py --ip 127.0.0.1 --duration 20

It is NOT a substitute for testing against real hardware -- it replies
with the payload layouts this code *expects*, so it will happily confirm
assumptions that may be wrong for the actual MT11.
"""

from __future__ import annotations

import argparse
import math
import os
import random
import socket
import struct
import sys
import time

# mt11_logger.py sits in the repo's temp/ directory, not beside this
# file, so its folder has to go on the import path first.
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir, "temp"))

from mt11_logger import Cmd, crc16

STX = b"\x55\x66"


def encode_ack(cmd_id: int, seq: int, data: bytes) -> bytes:
    body = (STX + b"\x02" + struct.pack("<H", len(data))
            + struct.pack("<H", seq) + bytes([cmd_id]) + data)
    return body + struct.pack("<H", crc16(body))


def decode(frame: bytes) -> tuple[int, int, bytes] | None:
    if len(frame) < 10 or frame[:2] != STX:
        return None
    n = struct.unpack_from("<H", frame, 3)[0]
    if len(frame) < 10 + n:
        return None
    if struct.unpack_from("<H", frame, 8 + n)[0] != crc16(frame[:8 + n]):
        return None
    seq = struct.unpack_from("<H", frame, 5)[0]
    return frame[7], seq, frame[8:8 + n]


class SimState:
    def __init__(self):
        self.t0 = time.monotonic()
        self.zoom = 1.0
        self.recording = False
        self.mode = 1              # Follow

    def attitude(self) -> tuple[float, float, float]:
        t = time.monotonic() - self.t0
        yaw = 60.0 * math.sin(t * 0.15)
        pitch = -35.0 + 25.0 * math.sin(t * 0.11 + 1.0)
        roll = 1.5 * math.sin(t * 0.9)
        return yaw, pitch, roll


def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 SDK simulator")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=37260)
    ap.add_argument("--loss", type=float, default=0.0, help="reply loss 0.0-1.0")
    ap.add_argument("--delay", type=float, default=0.0, help="added ms of latency")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    st = SimState()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.host, args.port))
    print(f"MT11 simulator on {args.host}:{args.port}  "
          f"(loss {args.loss:.0%}, +{args.delay:g} ms)")
    print("Ctrl+C to stop.")

    while True:
        try:
            pkt, peer = sock.recvfrom(4096)
        except KeyboardInterrupt:
            print("\nstopped")
            return 0

        parsed = decode(pkt)
        if parsed is None:
            continue
        cmd_id, seq, data = parsed

        if cmd_id == Cmd.ATTITUDE:
            yaw, pitch, roll = st.attitude()
            payload = struct.pack("<6h",
                                  int(yaw * 10), int(pitch * 10), int(roll * 10),
                                  0, 0, 0)
        elif cmd_id == Cmd.HEARTBEAT:
            payload = b"\x00"
        elif cmd_id == Cmd.FIRMWARE_VERSION:
            payload = bytes.fromhex("0000010300000203000001030000")
        elif cmd_id == Cmd.HARDWARE_ID:
            payload = b"MT11SIM\x00"
        elif cmd_id == Cmd.MAX_ZOOM:
            payload = bytes([30, 0])
        elif cmd_id == Cmd.ABSOLUTE_ZOOM:
            if len(data) >= 2:
                st.zoom = data[0] + data[1] / 10.0
            payload = bytes([int(st.zoom), int(st.zoom * 10) % 10])
        elif cmd_id == Cmd.GIMBAL_CONFIG:
            payload = bytes([0, 0, 1, int(st.recording), st.mode, 0, 0])
        elif cmd_id == Cmd.GET_IMAGE_MODE:
            payload = bytes([1])
        elif cmd_id == Cmd.PHOTO_VIDEO:
            if data and data[0] == 2:
                st.recording = not st.recording
            payload = b"\x00"
        elif cmd_id in (Cmd.ROTATE, Cmd.CENTER, Cmd.SET_ANGLE,
                        Cmd.MANUAL_ZOOM, Cmd.MANUAL_FOCUS):
            payload = b"\x01"
        else:
            continue                       # unknown ID: silence, like real HW

        if not args.quiet and cmd_id != Cmd.ATTITUDE:
            print(f"  <- 0x{cmd_id:02X} seq={seq}  -> {payload.hex(' ')}")

        if random.random() < args.loss:
            continue
        if args.delay:
            time.sleep(args.delay / 1000.0)
        sock.sendto(encode_ack(cmd_id, seq, payload), peer)


if __name__ == "__main__":
    raise SystemExit(main())
