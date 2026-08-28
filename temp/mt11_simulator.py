#!/usr/bin/env python3
"""
mt11_simulator.py — a working stand-in for the UniPod MT11.

Models the pod as observed on hardware ID 8A02240216: the 0x5566 SDK on
UDP, a stabilised three-axis gimbal, four camera sources, and the
main/sub stream assignment that decides which source appears on which
address.

Run it and point the GCS at 127.0.0.1 to develop and test without the
pod on the bench.

    python mt11_simulator.py
    python mt11_simulator.py --loss 0.05 --delay 20    # degraded link
    python mt11_simulator.py --no-video               # SDK only

Streams (MJPEG over HTTP, which cv2.VideoCapture opens like any URL):

    http://127.0.0.1:8554/video1     main stream, video1
    http://127.0.0.1:8554/video2     main stream, video2
    http://127.0.0.1:8555/video1     sub stream,  video1
    http://127.0.0.1:8555/video2     sub stream,  video2

Two ports rather than two IPs because 192.168.144.25 and .80 are not
bindable on a development machine. The mapping is the same: 8554 is the
primary address, 8555 the secondary.

MJPEG rather than RTSP because a correct RTSP server needs GStreamer or
a media server binary; MJPEG needs nothing and OpenCV reads it happily.
The GCS's own camera settings accept any URL, so this substitutes
directly for testing.

What it deliberately reproduces
-------------------------------
* Pitch reads about -179.9 raw while the camera is level. The real pod
  parks its pitch zero on the +/-180 wrap boundary, and that quirk broke
  axis calibration, angle comparison and display until each was fixed.
  Anything written against this simulator meets the same problem.
* 0x00 (heartbeat) never replies. Liveness must be judged on attitude.
* Fields 3-5 are RATES, not angles. They swing hard during motion and
  return to zero, which defeats any "which field moved most" logic.
* 0x11 accepts only 0, 2 and 3.
* An EMPTY payload to 0x11 corrupts the source assignment, exactly as
  happened on the real pod during a blind command sweep. Use
  --strict-empty to make it refuse instead, and compare.
"""

from __future__ import annotations

import argparse
import math
import random
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

STX = b"\x55\x66"

# ---------------------------------------------------------------- CRC


def _crc_table() -> list[int]:
    t = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        t.append(c)
    return t


_CRC = _crc_table()


def crc16(data: bytes) -> int:
    c = 0
    for b in data:
        c = ((c << 8) & 0xFFFF) ^ _CRC[((c >> 8) ^ b) & 0xFF]
    return c


# ------------------------------------------------------------ commands

CMD_HEARTBEAT = 0x00
CMD_FIRMWARE = 0x01
CMD_HARDWARE_ID = 0x02
CMD_AUTO_FOCUS = 0x04
CMD_MANUAL_ZOOM = 0x05
CMD_MANUAL_FOCUS = 0x06
CMD_ROTATE = 0x07
CMD_CENTER = 0x08
CMD_GIMBAL_CONFIG = 0x0A
CMD_PHOTO_VIDEO = 0x0C
CMD_ATTITUDE = 0x0D
CMD_SET_ANGLE = 0x0E
CMD_ABSOLUTE_ZOOM = 0x0F
CMD_GET_IMAGE_MODE = 0x10
CMD_SET_IMAGE_MODE = 0x11
CMD_MAX_ZOOM = 0x16

# Camera sources
WIDE, ZOOM, THERMAL = 0, 1, 2
SOURCE_NAME = {WIDE: "wide angle", ZOOM: "zoom", THERMAL: "thermal"}

# Image mode -> (main video1, main video2, sub video1, sub video2).
# Only 0, 2 and 3 are accepted, matching the real pod. Mode 0 is the
# factory arrangement recorded before anything was written to 0x11.
IMAGE_MODES = {
    0: (WIDE, THERMAL, ZOOM, THERMAL),
    2: (ZOOM, THERMAL, WIDE, THERMAL),
    3: (THERMAL, ZOOM, THERMAL, WIDE),
}

# What an empty payload does. The real pod was left serving the same
# source on both addresses after exactly this, and the wide angle became
# unreachable.
CORRUPT_ASSIGNMENT = (ZOOM, THERMAL, ZOOM, THERMAL)


# ------------------------------------------------------------- gimbal


class Gimbal:
    """Three axes with rate limits, mode behaviour and a stabiliser."""

    PITCH_MIN, PITCH_MAX = -90.0, 20.0
    MAX_RATE = 90.0                # deg/s at full stick

    def __init__(self):
        self.yaw = self.pitch = self.roll = 0.0     # display frame
        self.yaw_rate = self.pitch_rate = self.roll_rate = 0.0
        self.cmd_yaw_speed = self.cmd_pitch_speed = 0
        self.target: tuple[float, float] | None = None
        self.mode = "Follow"
        self.recording = False
        self.zoom_abs = 1.0
        self.zoom_std = 1.0
        self.focus = 0.5                            # 0 near .. 1 far
        self.focus_dir = 0
        self._t = time.monotonic()

    def step(self) -> None:
        now = time.monotonic()
        dt = min(0.2, now - self._t)
        self._t = now
        if dt <= 0:
            return

        prev = (self.yaw, self.pitch, self.roll)

        if self.target is not None:
            ty, tp = self.target
            self.yaw += _clamp(_wrap(ty - self.yaw), -self.MAX_RATE * dt,
                               self.MAX_RATE * dt)
            self.pitch += _clamp(tp - self.pitch, -self.MAX_RATE * dt,
                                 self.MAX_RATE * dt)
            if abs(_wrap(ty - self.yaw)) < 0.2 and abs(tp - self.pitch) < 0.2:
                self.yaw, self.pitch = ty, tp
                self.target = None
        else:
            # Speed falls off as zoom rises, as the manual describes.
            scale = 1.0 / max(1.0, self.effective_zoom() ** 0.5)
            self.yaw += self.cmd_yaw_speed / 100.0 * self.MAX_RATE * dt * scale
            self.pitch += (self.cmd_pitch_speed / 100.0 * self.MAX_RATE
                           * dt * scale)

        self.yaw = _wrap(self.yaw)
        self.pitch = _clamp(self.pitch, self.PITCH_MIN, self.PITCH_MAX)
        # Roll is stabilised: it stays at zero however the body moves,
        # which is why it cannot be identified by watching it move.
        self.roll = 0.0

        self.yaw_rate = _wrap(self.yaw - prev[0]) / dt
        self.pitch_rate = (self.pitch - prev[1]) / dt
        self.roll_rate = (self.roll - prev[2]) / dt

        if self.focus_dir:
            self.focus = _clamp(self.focus + self.focus_dir * dt * 0.4, 0.0, 1.0)

    def effective_zoom(self) -> float:
        return max(1.0, self.zoom_abs * self.zoom_std)

    def active_lens(self) -> int:
        """Below the handover the wide-angle lens is used, above it the
        zoom lens - the MT11 switches automatically rather than exposing
        the wide angle as a selectable view."""
        return WIDE if self.effective_zoom() <= 3.3 else ZOOM

    def raw_fields(self) -> tuple[int, ...]:
        """Six int16 as the pod reports them.

        Pitch carries a -179.9 offset so that level reads -1799, exactly
        as the hardware does. Anything consuming this has to wrap.
        """
        return (
            int(round(_wrap(self.yaw) * 10)),
            int(round(_wrap(self.pitch - 179.9) * 10)),
            int(round(self.roll * 10)),
            int(round(_clamp(self.yaw_rate, -180, 180) * 10)),
            int(round(_clamp(self.pitch_rate, -180, 180) * 10)),
            int(round(_clamp(self.roll_rate, -180, 180) * 10)),
        )


def _wrap(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


# ---------------------------------------------------------- pod state


class Pod:
    def __init__(self, strict_empty: bool = False):
        self.gimbal = Gimbal()
        self.image_mode = 0
        self.assignment = IMAGE_MODES[0]
        self.strict_empty = strict_empty
        self.log_lock = threading.Lock()

    def describe(self) -> str:
        a = self.assignment
        return (f"mode {self.image_mode}  "
                f"main[{SOURCE_NAME[a[0]]}, {SOURCE_NAME[a[1]]}]  "
                f"sub[{SOURCE_NAME[a[2]]}, {SOURCE_NAME[a[3]]}]")

    def set_image_mode(self, data: bytes) -> bytes:
        if not data:
            if self.strict_empty:
                self._say("0x11 with empty payload REFUSED (--strict-empty)")
                return bytes([self.image_mode, 0x02])
            # This is the failure that cost a working configuration on
            # real hardware: no source byte, so the assignment is
            # overwritten with whatever the firmware falls back to.
            self.assignment = CORRUPT_ASSIGNMENT
            self._say("!! 0x11 with EMPTY payload - source assignment "
                      "overwritten")
            self._say("   " + self.describe())
            return bytes([self.image_mode, 0x02])

        value = data[0]
        if value not in IMAGE_MODES:
            self._say(f"0x11 <- {value} rejected (only 0, 2, 3 accepted)")
            return bytes([self.image_mode, 0x02])
        self.image_mode = value
        self.assignment = IMAGE_MODES[value]
        self._say(f"0x11 <- {value}   {self.describe()}")
        return bytes([value, 0x02])

    def _say(self, msg: str) -> None:
        with self.log_lock:
            print(f"  {msg}", flush=True)


# --------------------------------------------------------- SDK server


def handle(pod: Pod, cmd: int, data: bytes) -> bytes | None:
    g = pod.gimbal

    if cmd == CMD_HEARTBEAT:
        return None                       # silent, as the real pod is
    if cmd == CMD_FIRMWARE:
        return bytes.fromhex("060001891101008a00000000")
    if cmd == CMD_HARDWARE_ID:
        return b"8A02240216\x00\x00"
    if cmd == CMD_ATTITUDE:
        return struct.pack("<6h", *g.raw_fields())
    if cmd == CMD_GIMBAL_CONFIG:
        mode_byte = {"Lock": 0, "Follow": 1, "FPV": 2}[g.mode]
        return bytes([0, 0, 0, 2, mode_byte, 2, 0, 0])
    if cmd == CMD_MAX_ZOOM:
        return bytes([165, 1])            # 165.1x hybrid
    if cmd == CMD_GET_IMAGE_MODE:
        return bytes([pod.image_mode, 0x02])
    if cmd == CMD_SET_IMAGE_MODE:
        return pod.set_image_mode(data)

    if cmd == CMD_ROTATE and len(data) >= 2:
        y, p = struct.unpack("<bb", data[:2])
        g.cmd_yaw_speed, g.cmd_pitch_speed = y, p
        g.target = None
        return b"\x01"
    if cmd == CMD_SET_ANGLE and len(data) >= 4:
        y, p = struct.unpack("<hh", data[:4])
        g.target = (_wrap(y / 10.0),
                    _clamp(p / 10.0, g.PITCH_MIN, g.PITCH_MAX))
        g.cmd_yaw_speed = g.cmd_pitch_speed = 0
        return b"\x01"
    if cmd == CMD_CENTER:
        g.target = (0.0, 0.0)
        return b"\x00"
    if cmd == CMD_ABSOLUTE_ZOOM:
        if len(data) >= 2:
            g.zoom_abs = _clamp(data[0] + data[1] / 10.0, 1.0, 165.1)
            pod._say(f"absolute zoom -> {g.zoom_abs:.1f}x  "
                     f"(lens: {SOURCE_NAME[g.active_lens()]})")
        return b"\x01"
    if cmd == CMD_MANUAL_ZOOM:
        if len(data) >= 1:
            d = struct.unpack("<b", data[:1])[0]
            # Standard zoom is separate from absolute, as the manual says.
            g.zoom_std = _clamp(g.zoom_std * (1.15 if d > 0 else
                                              0.87 if d < 0 else 1.0),
                                1.0, 20.0)
        return b"\x01"
    if cmd == CMD_MANUAL_FOCUS:
        g.focus_dir = struct.unpack("<b", data[:1])[0] if data else 0
        return b"\x01"
    if cmd == CMD_AUTO_FOCUS:
        g.focus_dir = 0
        g.focus = 1.0
        return b"\x01"
    if cmd == CMD_PHOTO_VIDEO and data:
        v = data[0]
        if v == 2:
            g.recording = not g.recording
        elif v in (3, 4, 5):
            g.mode = {3: "Lock", 4: "Follow", 5: "FPV"}[v]
            pod._say(f"motion mode -> {g.mode}")
        return b"\x01"

    return None


def sdk_server(pod: Pod, host: str, port: int, loss: float,
               delay_ms: float) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    print(f"  SDK      udp://{host}:{port}")
    while True:
        try:
            pkt, peer = sock.recvfrom(4096)
        except OSError:
            continue
        if len(pkt) < 10 or pkt[:2] != STX:
            continue
        n = struct.unpack_from("<H", pkt, 3)[0]
        if len(pkt) < 10 + n:
            continue
        if struct.unpack_from("<H", pkt, 8 + n)[0] != crc16(pkt[:8 + n]):
            continue
        seq = struct.unpack_from("<H", pkt, 5)[0]
        cmd, data = pkt[7], pkt[8:8 + n]

        reply = handle(pod, cmd, data)
        if reply is None:
            continue
        if random.random() < loss:
            continue
        if delay_ms:
            time.sleep(delay_ms / 1000.0)
        body = (STX + b"\x02" + struct.pack("<H", len(reply))
                + struct.pack("<H", seq) + bytes([cmd]) + reply)
        sock.sendto(body + struct.pack("<H", crc16(body)), peer)


def physics(pod: Pod) -> None:
    while True:
        pod.gimbal.step()
        time.sleep(0.02)


# ------------------------------------------------------------- video


def render(pod: Pod, source: int, w: int = 1280, h: int = 720) -> np.ndarray:
    """Draw a frame for one sensor, distinguishable at a glance."""
    g = pod.gimbal
    img = np.zeros((h, w, 3), np.uint8)

    # A scene that shifts with gimbal attitude, so pointing is visible.
    ox = int(-g.yaw * 6) % 160
    oy = int(g.pitch * 6) % 160
    for x in range(-160 + ox, w + 160, 160):
        cv2.line(img, (x, 0), (x, h), (60, 60, 60), 1)
    for y in range(-160 + oy, h + 160, 160):
        cv2.line(img, (0, y), (w, y), (60, 60, 60), 1)
    for i, (cx, cy, r) in enumerate([(320, 300, 70), (900, 420, 95),
                                     (640, 180, 55)]):
        px = int(cx + ox - 80)
        py = int(cy + oy - 80)
        cv2.circle(img, (px, py), r, (90 + i * 40, 120, 160 - i * 30), -1)

    if source == WIDE:
        img[:] = cv2.addWeighted(img, 1.0, np.full_like(img, 30), 1.0, 0)
        label, colour = "WIDE ANGLE  84 deg", (120, 240, 120)
    elif source == ZOOM:
        # A crop of the same scene, which is what a longer lens shows.
        z = max(2.0, g.effective_zoom())
        cw, ch = int(w / z), int(h / z)
        x0, y0 = (w - cw) // 2, (h - ch) // 2
        img = cv2.resize(img[y0:y0 + ch, x0:x0 + cw], (w, h))
        label = f"ZOOM  {g.effective_zoom():.1f}x"
        colour = (120, 200, 255)
    else:
        grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img = cv2.applyColorMap(grey, cv2.COLORMAP_INFERNO)
        img = cv2.resize(img, (int(w * 0.75), h))
        pad = np.zeros((h, w, 3), np.uint8)
        x0 = (w - img.shape[1]) // 2
        pad[:, x0:x0 + img.shape[1]] = img       # 4:3 pillarbox, as real
        img = pad
        label, colour = "THERMAL", (200, 160, 255)

    # Out-of-focus blur, so focus commands have a visible effect.
    blur = int((1.0 - g.focus) * 14) | 1
    if blur > 1:
        img = cv2.GaussianBlur(img, (blur, blur), 0)

    cv2.putText(img, label, (24, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                (0, 0, 0), 5, cv2.LINE_AA)
    cv2.putText(img, label, (24, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                colour, 2, cv2.LINE_AA)
    sub = (f"yaw {g.yaw:+6.1f}  pitch {g.pitch:+6.1f}  "
           f"mode {g.mode}  focus {g.focus:.2f}")
    cv2.putText(img, sub, (24, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, sub, (24, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (230, 230, 230), 1, cv2.LINE_AA)
    if g.recording:
        cv2.circle(img, (w - 60, 48), 12, (60, 60, 230), -1)
    return img


def make_handler(pod: Pod, slot_base: int):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_a):
            pass

        def do_GET(self):
            path = self.path.strip("/")
            if path not in ("video1", "video2"):
                self.send_error(404, "Stream Not Found")
                return
            idx = slot_base + (0 if path == "video1" else 1)
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    src = pod.assignment[idx]
                    # The lens actually in use depends on zoom, not just
                    # on which slot was assigned.
                    if src in (WIDE, ZOOM):
                        src = pod.gimbal.active_lens()
                    ok, buf = cv2.imencode(
                        ".jpg", render(pod, src),
                        [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                    if not ok:
                        break
                    self.wfile.write(b"--frame\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(
                        f"Content-Length: {len(buf)}\r\n\r\n".encode())
                    self.wfile.write(buf.tobytes())
                    self.wfile.write(b"\r\n")
                    time.sleep(1 / 15.0)
            except (BrokenPipeError, ConnectionResetError):
                pass
    return Handler


def video_server(pod: Pod, host: str, port: int, slot_base: int) -> None:
    srv = ThreadingHTTPServer((host, port), make_handler(pod, slot_base))
    srv.serve_forever()


# -------------------------------------------------------------- main


def main() -> int:
    ap = argparse.ArgumentParser(description="UniPod MT11 simulator")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--sdk-port", type=int, default=37260)
    ap.add_argument("--main-port", type=int, default=8554)
    ap.add_argument("--sub-port", type=int, default=8555)
    ap.add_argument("--loss", type=float, default=0.0,
                    help="reply loss, 0.0-1.0")
    ap.add_argument("--delay", type=float, default=0.0,
                    help="added latency, ms")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--strict-empty", action="store_true",
                    help="refuse 0x11 with an empty payload instead of "
                         "corrupting the assignment")
    a = ap.parse_args()

    pod = Pod(strict_empty=a.strict_empty)
    print("UniPod MT11 simulator")
    print(f"  {pod.describe()}")

    threading.Thread(target=physics, args=(pod,), daemon=True).start()
    threading.Thread(target=sdk_server,
                     args=(pod, a.host, a.sdk_port, a.loss, a.delay),
                     daemon=True).start()

    if not a.no_video:
        for port, base, name in ((a.main_port, 0, "main"),
                                 (a.sub_port, 2, "sub ")):
            threading.Thread(target=video_server,
                             args=(pod, a.host, port, base),
                             daemon=True).start()
            print(f"  {name}     http://{a.host}:{port}/video1  and  /video2")

    print()
    print("  Ctrl+C to stop. Commands that change state are logged below.")
    print()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nstopped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
