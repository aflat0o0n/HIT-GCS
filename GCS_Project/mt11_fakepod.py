#!/usr/bin/env python3
"""
mt11_fakepod.py — a UDP stub that answers every command the GCS uses.

For testing the GCS without hardware. Not a substitute for
mt11_simulator.py, which models gimbal dynamics and serves video; this
one only answers the SDK, but it answers ALL of it, including the
thermal commands the simulator predates.

    python mt11_fakepod.py                    # listens on 127.0.0.1:37260
    python mt11_fakepod.py --port 37260 -v    # log every exchange

Then point the GCS at 127.0.0.1.

It models the wide/zoom handover the same way the pod does: effective
zoom is absolute x standard, and 0x10 reports WIDE on the main stream
whenever that product is at or below 3.3x. That makes it the only rig
available for testing the wide-angle path end to end.
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
import time

from mt11_protocol import Cmd, Source, crc16, WIDE_HANDOVER, THERMAL_W, THERMAL_H


class FakePod:
    def __init__(self) -> None:
        self.zoom_abs = 1.0
        self.zoom_std = 1.0
        self.main = Source.ZOOM
        self.sub = Source.THERMAL
        self.palette = 3            # Ironbow
        self.gain = 1               # high
        self.recording = False
        self.zoom_linkage = False
        self.motion_mode = 1        # Follow
        self.yaw = self.pitch = self.roll = 0.0
        # Commanded RATES from 0x07, in -100..100 stick units.
        self.yaw_rate = self.pitch_rate = 0
        self.last = time.time()
        # Structural limits from the manual. Yaw is unlimited and wraps.
        self.PITCH_MIN, self.PITCH_MAX = -90.0, 30.0

    def integrate(self) -> None:
        """Advance the gimbal by whatever rate is currently commanded.

        0x07 is a RATE command, not a position: the pod keeps moving until
        it is sent 0,0. Acking it without integrating is what made this
        stub look dead to a drag gesture.
        """
        now = time.time()
        dt = min(0.25, now - self.last)
        self.last = now
        if not (self.yaw_rate or self.pitch_rate):
            return
        MAX_DEG_S = 90.0
        self.yaw = (self.yaw + self.yaw_rate / 100.0 * MAX_DEG_S * dt)
        self.yaw = (self.yaw + 180.0) % 360.0 - 180.0
        self.pitch = max(self.PITCH_MIN, min(
            self.PITCH_MAX,
            self.pitch + self.pitch_rate / 100.0 * MAX_DEG_S * dt))

    @property
    def effective_zoom(self) -> float:
        return max(1.0, self.zoom_abs * self.zoom_std)

    def live_main(self) -> int:
        """Wide-angle is REPORTED, never selected. When the operator has
        asked for zoom and the effective level is inside the wide band,
        the pod substitutes the wide sensor and says so."""
        if self.main == Source.ZOOM and self.effective_zoom <= WIDE_HANDOVER:
            return int(Source.WIDE)
        return int(self.main)

    def handle(self, cmd: int, d: bytes) -> bytes | None:
        z = self.effective_zoom

        if cmd == Cmd.HEARTBEAT:
            return None                              # never replies
        if cmd == Cmd.FIRMWARE_VERSION:
            return bytes.fromhex("06000189" "1101008a" "00000000")
        if cmd == Cmd.HARDWARE_ID:
            return b"8A02240216" + b"\x00\x00"
        if cmd == Cmd.CAMERA_STATE:
            return bytes([0, 0, 0, 1 if self.recording else 0,
                          self.motion_mode, 1, 0,
                          1 if self.zoom_linkage else 0])
        if cmd == Cmd.ATTITUDE:
            self.integrate()
            return struct.pack("<6h", int(self.yaw * 10),
                               int((self.pitch - 179.9) * 10),
                               int(self.roll * 10),
                               int(self.yaw_rate * 9),
                               int(self.pitch_rate * 9), 0)
        if cmd == Cmd.GET_STITCH_MODE:
            return bytes([self.live_main(), int(self.sub)])
        if cmd == Cmd.SET_STITCH_MODE and len(d) >= 2:
            # Mirrors the page-10 send enum: main 0/2/3, sub 0/2.
            if d[0] in (0, 2, 3) and d[1] in (0, 2):
                self.main, self.sub = d[0], d[1]
            return bytes([self.live_main(), int(self.sub)])
        if cmd == Cmd.ZOOM_RANGE:
            return bytes([165, 1])
        if cmd == Cmd.CURRENT_ZOOM:
            return bytes([int(z), int(round((z - int(z)) * 10)) % 10])
        if cmd == Cmd.ABSOLUTE_ZOOM and len(d) >= 2:
            self.zoom_abs = max(1.0, min(30.9, d[0] + d[1] / 10.0))
            return b"\x01"
        if cmd == Cmd.MANUAL_ZOOM and d:
            step = struct.unpack("<b", d[:1])[0]
            if step > 0:
                self.zoom_std = min(20.0, self.zoom_std * 1.15)
            elif step < 0:
                self.zoom_std = max(1.0, self.zoom_std * 0.87)
            z = self.effective_zoom
            return struct.pack("<H", int(round(z * 10)))
        if cmd == Cmd.ROTATE and len(d) >= 2:
            self.integrate()                     # bank motion at the old rate
            self.yaw_rate, self.pitch_rate = struct.unpack("<bb", d[:2])
            return b"\x01"
        if cmd == Cmd.CENTER:
            self.integrate()
            self.yaw_rate = self.pitch_rate = 0
            mode = d[0] if d else 1
            if mode in (1, 2, 3):
                self.yaw = 0.0
            if mode in (2, 4):
                self.pitch = self.PITCH_MIN      # face downward
            elif mode in (1, 3):
                self.pitch = 0.0
            return b"\x01"
        if cmd in (Cmd.MANUAL_FOCUS, Cmd.AUTO_FOCUS):
            return b"\x01"
        if cmd == Cmd.SET_ANGLE and len(d) >= 4:
            self.integrate()
            self.yaw_rate = self.pitch_rate = 0
            y, p = struct.unpack("<hh", d[:4])
            self.yaw = y / 10
            self.pitch = max(self.PITCH_MIN, min(self.PITCH_MAX, p / 10))
            return struct.pack("<3h", y, p, 0)
        if cmd == Cmd.PHOTO_RECORD and d:
            f = d[0]
            if f == 2:
                self.recording = not self.recording
            elif f == 10:
                self.zoom_linkage = not self.zoom_linkage
            elif f in (3, 4, 5):
                self.motion_mode = f - 3
            return None                              # 0x0C has no ACK
        if cmd == Cmd.GET_GIMBAL_MODE:
            return bytes([self.motion_mode])
        if cmd == Cmd.LASER_COORDS:
            return struct.pack("<ii", int(73.0479 * 1e7), int(33.6844 * 1e7))

        # ---- thermal ----
        if cmd == Cmd.GET_PALETTE:
            return bytes([self.palette])
        if cmd == Cmd.SET_PALETTE and d:
            if d[0] != 1:
                self.palette = d[0]
            return bytes([self.palette])
        if cmd == Cmd.GET_THERMAL_GAIN:
            return bytes([self.gain])
        if cmd == Cmd.SET_THERMAL_GAIN and d:
            self.gain = 1 if d[0] else 0
            return bytes([self.gain])
        if cmd == Cmd.THERMAL_SHUTTER:
            return b"\x01"
        if cmd == Cmd.TEMP_AT_POINT and len(d) >= 4:
            x, y = struct.unpack("<HH", d[:4])
            # A warm blob near the centre so the number moves with the click.
            import math
            dist = math.hypot(x - THERMAL_W / 2, y - THERMAL_H / 2)
            temp = 45.0 - min(25.0, dist / 12.0)
            return struct.pack("<HHH", int(temp * 100), x, y)
        if cmd == Cmd.TEMP_IN_BOX and len(d) >= 9:
            x0, y0, x1, y1 = struct.unpack("<4H", d[:8])
            if d[8] == 0:
                return struct.pack("<8H", x0, y0, x1, y1, 0, 0, 0, 0)
            return struct.pack("<8H", x0, y0, x1, y1,
                               4517, 1832,
                               (x0 + x1) // 2, (y0 + y1) // 2)
        if cmd == Cmd.TF_CARD_INFO:
            return b"\x02"                           # mounted, normal
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 SDK stub")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=37260)
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()

    pod = FakePod()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((a.host, a.port))
    print(f"fake MT11 on {a.host}:{a.port}   Ctrl+C to stop")
    print("point the GCS at this address")

    try:
        while True:
            buf, addr = sock.recvfrom(2048)
            if len(buf) < 10 or buf[0] != 0x55 or buf[1] != 0x66:
                continue
            dlen = struct.unpack_from("<H", buf, 3)[0]
            total = 8 + dlen + 2
            if len(buf) < total:
                continue
            if struct.unpack_from("<H", buf, total - 2)[0] != \
                    crc16(buf[:total - 2]):
                if a.verbose:
                    print("  bad CRC, ignored")
                continue
            seq = struct.unpack_from("<H", buf, 5)[0]
            cmd, data = buf[7], buf[8:total - 2]
            reply = pod.handle(cmd, data)
            if a.verbose:
                try:
                    name = Cmd(cmd).name
                except ValueError:
                    name = f"0x{cmd:02X}"
                print(f"  {name:<18} <- {data.hex(' ') or '(none)':<12} "
                      f"-> {reply.hex(' ') if reply else 'no ack'}")
            if reply is None:
                continue
            body = struct.pack("<HBHHB", 0x6655, 0x02, len(reply), seq,
                               cmd) + reply
            sock.sendto(body + struct.pack("<H", crc16(body)), addr)
    except KeyboardInterrupt:
        print("\nstopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())