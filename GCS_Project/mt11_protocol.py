#!/usr/bin/env python3
"""
mt11_protocol.py — the MT11 SDK, transcribed from MT11_Manual_SDK.pdf.

This is the single source of truth for the protocol. Everything else
should import from here rather than redefining constants, because the
scattered copies in the older scripts disagree with each other and with
the manual.

Verification
------------
The framing and CRC are not guesses. The manual gives a worked heartbeat
packet, 55 66 01 01 00 00 00 00 00 59 8B, and build(Cmd.HEARTBEAT,
b"\\x00") reproduces it exactly. The firmware decoder likewise reproduces
the manual's two worked examples. Run this file to see both checks.

Frame layout, all multi-byte fields LITTLE ENDIAN:

    STX      2   0x6655
    CTRL     1   bit0 need_ack, bit1 ack_pack
    Data_len 2
    SEQ      2
    CMD_ID   1
    DATA     Data_len
    CRC16    2   CRC16/XMODEM over everything before it

THE THING THAT COST US A WEEK
------------------------------
0x11 Set Video Stitching Mode accepts main_stream 0/2/3 and sub_stream
0/2 only. Wide-angle is 1 and appears ONLY in the 0x10 request enum and
the 0x11 ACK enum. Wide-angle is READ-ONLY: the pod reports it, you
cannot select it. The manual lists the three supported combinations and
wide-angle is in none of them.

So a 0x10 reply of 00 02 is main ZOOM, sub thermal. It is not "visible
light" and it is not wide. The wide sensor is reached by lowering the
zoom level until the pod switches to it and begins REPORTING
main_stream = 1. That report is the only positive confirmation the wide
camera is live.
"""

from __future__ import annotations

import socket
import struct
import time
from enum import IntEnum

STX = 0x6655
SDK_PORT = 37260
RTSP_PORT = 8554
DEFAULT_IP = "192.168.144.25"
SUBSTREAM_IP = "192.168.144.80"


class Cmd(IntEnum):
    HEARTBEAT         = 0x00   # TCP only, no ACK
    FIRMWARE_VERSION  = 0x01
    HARDWARE_ID       = 0x02
    AUTO_FOCUS        = 0x04
    MANUAL_ZOOM       = 0x05   # ACK carries current zoom
    MANUAL_FOCUS      = 0x06
    ROTATE            = 0x07
    CENTER            = 0x08
    CAMERA_STATE      = 0x0A
    TRANSMISSION_INFO = 0x0B   # pushed by the camera, unsolicited
    PHOTO_RECORD      = 0x0C   # NO ACK
    ATTITUDE          = 0x0D
    SET_ANGLE         = 0x0E
    ABSOLUTE_ZOOM     = 0x0F
    GET_STITCH_MODE   = 0x10
    SET_STITCH_MODE   = 0x11
    TEMP_AT_POINT     = 0x12
    TEMP_IN_BOX       = 0x13
    ZOOM_RANGE        = 0x16
    LASER_COORDS      = 0x17
    CURRENT_ZOOM      = 0x18
    GET_GIMBAL_MODE   = 0x19
    GET_PALETTE       = 0x1A
    SET_PALETTE       = 0x1B
    GET_THERMAL_GAIN  = 0x37
    SET_THERMAL_GAIN  = 0x38
    THERMAL_SHUTTER   = 0x4F
    FORMAT_SD         = 0x48
    TF_CARD_INFO      = 0x49


# Commands that only read. Safe to send at any time, including with the
# GCS connected.
READ_ONLY = (Cmd.FIRMWARE_VERSION, Cmd.HARDWARE_ID, Cmd.CAMERA_STATE,
             Cmd.ATTITUDE, Cmd.GET_STITCH_MODE, Cmd.ZOOM_RANGE,
             Cmd.CURRENT_ZOOM, Cmd.LASER_COORDS, Cmd.GET_GIMBAL_MODE,
             Cmd.GET_PALETTE, Cmd.GET_THERMAL_GAIN, Cmd.TF_CARD_INFO)


class Source(IntEnum):
    ZOOM         = 0
    WIDE         = 1     # read-only, never settable
    THERMAL      = 2
    ZOOM_THERMAL = 3     # main stream only
    WIDE_THERMAL = 4     # read-only
    ZOOM_WIDE    = 5     # read-only
    NO_INPUT     = 6     # sub stream only


SETTABLE_MAIN = (Source.ZOOM, Source.THERMAL, Source.ZOOM_THERMAL)
SETTABLE_SUB = (Source.ZOOM, Source.THERMAL)

SUPPORTED_COMBOS = {
    (Source.ZOOM, Source.THERMAL):         "main zoom, sub thermal",
    (Source.THERMAL, Source.ZOOM):         "main thermal, sub zoom",
    (Source.ZOOM_THERMAL, Source.THERMAL): "main zoom+thermal, sub thermal",
}

MOTION_MODE = {0: "Lock", 1: "Follow", 2: "FPV"}
MOUNTING = {0: "reserved", 1: "Normal", 2: "Upside Down"}
RECORD_STA = {0: "not recording", 1: "recording", 2: "NO TF CARD",
              3: "TF card data loss during recording"}
HDMI_CVBS = {0: "HDMI on / CVBS off", 1: "HDMI off / CVBS on",
             2: "both off"}
TRANSMISSION_INFO = {
    0: "photo captured", 1: "photo FAILED - check TF card",
    2: "HDR enabled", 3: "HDR disabled",
    4: "recording FAILED - check TF card", 5: "recording started",
    6: "recording stopped"}

# 0x0C func_type. 1 and 6-9 are listed but documented as unsupported.
FUNC_PHOTO, FUNC_RECORD = 0, 2
FUNC_MODE_LOCK, FUNC_MODE_FOLLOW, FUNC_MODE_FPV = 3, 4, 5
FUNC_ZOOM_LINKAGE = 10

# The zoom level below which the pod serves the WIDE sensor. From the
# user manual's 8K capture logic, not the SDK.
WIDE_HANDOVER = 3.3


def crc16(data: bytes) -> int:
    """CRC16/XMODEM. Verified against the manual's heartbeat packet."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 \
                else (crc << 1) & 0xFFFF
    return crc


def build(cmd_id: int, data: bytes = b"", seq: int = 0,
          need_ack: bool = True) -> bytes:
    body = struct.pack("<HBHHB", STX, 0x01 if need_ack else 0x00,
                       len(data), seq & 0xFFFF, cmd_id) + data
    return body + struct.pack("<H", crc16(body))


# ------------------------------------------------------------- encoders

def auto_focus(x: int = 0, y: int = 0) -> bytes:
    """0x04. Optical-zoom models only. NOTE: in dual-view (zoom+thermal)
    the x range is HALF the stream width, so a coordinate computed from
    the full frame will focus on the wrong half."""
    return struct.pack("<BHH", 1, x, y)


def manual_zoom(direction: int) -> bytes:
    """0x05. +1 in, 0 stop, -1 out. Always follow a train with a 0."""
    return struct.pack("<b", direction)


def manual_focus(direction: int) -> bytes:
    """0x06. +1 farther, 0 stop, -1 nearer."""
    return struct.pack("<b", direction)


def rotate(yaw: int, pitch: int) -> bytes:
    """0x07. -100..100 RATES, not positions. Send 0,0 to stop."""
    return struct.pack("<bb", max(-100, min(100, yaw)),
                       max(-100, min(100, pitch)))


def center(mode: int = 1) -> bytes:
    """0x08. 1 one-key reset, 2 centre+face down, 3 centre, 4 face down."""
    return struct.pack("<B", mode)


def set_angle(yaw_deg: float, pitch_deg: float) -> bytes:
    """0x0E. Yaw unlimited, pitch -90.0..30.0 per the SDK manual. Sent in
    tenths of a degree."""
    return struct.pack("<hh", int(round(yaw_deg * 10)),
                       int(round(max(-90.0, min(30.0, pitch_deg)) * 10)))


def absolute_zoom(level: float) -> bytes:
    """0x0F. Integer part 1..30, decimal 0..9. The ACK is a status byte,
    NOT the resulting level - use 0x18 to read the level back."""
    level = max(1.0, min(30.9, level))
    whole = int(level)
    return struct.pack("<BB", whole, int(round((level - whole) * 10)) % 10)


def set_stitch_mode(main: int, sub: int) -> bytes:
    """0x11. Refuses wide-angle rather than sending a value the pod's own
    SEND enum does not define."""
    if main not in SETTABLE_MAIN:
        raise ValueError(
            f"main_stream={main} not settable. 0x11 accepts "
            f"{[int(v) for v in SETTABLE_MAIN]} = zoom, thermal, "
            f"zoom+thermal. Wide-angle (1) is read-only; reach it by "
            f"lowering zoom below {WIDE_HANDOVER}x.")
    if sub not in SETTABLE_SUB:
        raise ValueError(
            f"sub_stream={sub} not settable. 0x11 accepts "
            f"{[int(v) for v in SETTABLE_SUB]} = zoom, thermal.")
    return struct.pack("<BB", main, sub)


def photo_record(func_type: int) -> bytes:
    """0x0C. NO ACK is returned - do not wait for one."""
    return struct.pack("<B", func_type)


def temp_at_point(x: int, y: int, enable: int = 1) -> bytes:
    return struct.pack("<HHB", x, y, enable)


def temp_in_box(x0: int, y0: int, x1: int, y1: int, mode: int = 1) -> bytes:
    """mode 0 off, 1 single, 2 continuous at 5 Hz."""
    return struct.pack("<HHHHB", x0, y0, x1, y1, mode)


# ------------------------------------------------------------- decoders

def parse_firmware(d: bytes) -> dict:
    """0x01: three uint32 - camera, gimbal, zoom.

    Each word reversed is [product_code, major, minor, patch]; 0x89 is
    the camera board, 0x8A the gimbal.

    THE MT11 HAS NO ZOOM FIRMWARE. A third word of all zeros is normal
    and is NOT a missing module. Any version also reads v0.0.0 for up to
    30 seconds after power-on while the camera initialises, so never
    interpret a zero taken during startup.
    """
    out = {}
    for name, off in (("camera", 0), ("gimbal", 4), ("zoom", 8)):
        if len(d) >= off + 4:
            b = d[off:off + 4][::-1]
            out[name] = None if not any(b) else \
                f"v{b[1]}.{b[2]}.{b[3]} (product 0x{b[0]:02X})"
    return out


def parse_hardware_id(d: bytes) -> str:
    """0x02: 12 bytes, 10-digit ASCII. First two bytes are the product
    code in hex; 8A is the MT11."""
    return d.rstrip(b"\x00").decode("ascii", "ignore")


def parse_zoom(d: bytes) -> float | None:
    """0x18 and 0x16: integer part, decimal part."""
    return d[0] + d[1] / 10.0 if len(d) >= 2 else None


def parse_zoom_multiple(d: bytes) -> float | None:
    """0x05 ACK: uint16 hybrid zoom level, divided by 10."""
    return struct.unpack_from("<H", d, 0)[0] / 10.0 if len(d) >= 2 else None


def parse_stitch_mode(d: bytes) -> dict:
    """0x10 and the 0x11 ACK: main_stream, sub_stream."""
    if len(d) < 2:
        return {}

    def name(v: int) -> str:
        try:
            return Source(v).name.lower().replace("_", "+")
        except ValueError:
            return f"?{v}"

    return {"main_raw": d[0], "sub_raw": d[1],
            "main": name(d[0]), "sub": name(d[1]),
            "combo": SUPPORTED_COMBOS.get((d[0], d[1]), "not a listed combo"),
            "wide_active": Source.WIDE in (d[0], d[1])}


def parse_camera_state(d: bytes) -> dict:
    """0x0A: reserved, hdr_sta, reserved, record_sta, gimbal_motion_mode,
    gimbal_mounting_dir, video_hdmi_or_cvbs, zoom_linkage."""
    if len(d) < 8:
        return {"raw": d.hex(" "), "short": True}
    return {"hdr": bool(d[1]),
            "record": RECORD_STA.get(d[3], f"?{d[3]}"),
            "motion_mode": MOTION_MODE.get(d[4], f"?{d[4]}"),
            "mounting": MOUNTING.get(d[5], f"?{d[5]}"),
            "video_out": HDMI_CVBS.get(d[6], f"?{d[6]}"),
            "zoom_linkage": bool(d[7])}


def parse_attitude(d: bytes) -> dict:
    """0x0D: yaw, pitch, roll, then their rates. All tenths. NED frame,
    and yaw is the magnetic encoder angle. Rotation order yaw-roll-pitch."""
    if len(d) < 12:
        return {}
    v = struct.unpack_from("<6h", d, 0)
    return {"yaw": v[0] / 10, "pitch": v[1] / 10, "roll": v[2] / 10,
            "yaw_rate": v[3] / 10, "pitch_rate": v[4] / 10,
            "roll_rate": v[5] / 10, "raw": v}


def parse_laser_coords(d: bytes) -> tuple[float, float] | None:
    """0x17: lon, lat as int32 degE7, WGS84/EGM96."""
    if len(d) < 8:
        return None
    lon, lat = struct.unpack_from("<ii", d, 0)
    return lon / 1e7, lat / 1e7


# 0x1A / 0x1B thermal palette. Twelve slots; 1 is Reserved and must not
# be offered. The user manual advertises nine palettes, the SDK exposes
# eleven usable values - the SDK is the one the pod obeys.
PALETTE = {
    0: "White Hot", 2: "Sepia", 3: "Ironbow", 4: "Rainbow", 5: "Night",
    6: "Aurora", 7: "Red Hot", 8: "Jungle", 9: "Medical",
    10: "Black Hot", 11: "Glory Hot",
}
PALETTE_RESERVED = (1,)

# 0x37 / 0x38 thermal gain. Ranges from the user manual's spec table.
THERMAL_GAIN = {0: "Low  (0..+550 C, +/-5 C)", 1: "High (-20..+150 C, +/-2 C)"}

# 0x49 TF card status.
TF_STATUS = {0: "not inserted", 1: "inserted but failed to mount",
             2: "mounted, normal", 3: "mounted, insufficient free space",
             4: "mounted read-only", 5: "mounted, read error"}

# Thermal sensor geometry. Point and box coordinates are in the thermal
# stream's own frame, not the visible stream's.
THERMAL_W, THERMAL_H = 640, 512

# 0x55 AI tracking sta codes: enabling Night Vision or AI Super-Resolution
# blocks full AI tracking and leaves only box-selection tracking.
AI_TRACK_STA = {
    0: "ok",
    1: "Night Vision is on - only box-selection tracking available",
    2: "AI Super-Resolution is on - only box-selection tracking available",
}


def set_palette(value: int) -> bytes:
    """0x1B. Rejects the Reserved slot rather than sending it."""
    if value in PALETTE_RESERVED or value not in PALETTE:
        raise ValueError(f"palette {value} is not selectable; "
                         f"valid: {sorted(PALETTE)}")
    return struct.pack("<B", value)


def set_thermal_gain(high: bool) -> bytes:
    """0x38. High gain is the fine, narrow range; low gain is the wide,
    coarse one. Switching gain changes what the pod can measure at all,
    so a target above +150 C simply will not read on high gain."""
    return struct.pack("<B", 1 if high else 0)


def parse_palette(d: bytes) -> str | None:
    if not d:
        return None
    return PALETTE.get(d[0], f"reserved/unknown ({d[0]})")


def parse_thermal_gain(d: bytes) -> str | None:
    return THERMAL_GAIN.get(d[0], f"?{d[0]}") if d else None


def parse_tf_card(d: bytes) -> str | None:
    return TF_STATUS.get(d[0], f"?{d[0]}") if d else None


def parse_temp_point(d: bytes) -> float | None:
    """0x12 ACK: temp, x, y. Temperature is divided by 100."""
    return struct.unpack_from("<H", d, 0)[0] / 100.0 if len(d) >= 2 else None


def parse_temp_box(d: bytes) -> dict | None:
    """0x13 ACK: box coords, then temp_max, temp_min, then the coordinates
    of each. Temperatures divided by 100."""
    if len(d) < 12:
        return None
    mx, mn = struct.unpack_from("<HH", d, 8)
    out = {"max": mx / 100.0, "min": mn / 100.0}
    if len(d) >= 20:
        out["max_at"] = struct.unpack_from("<HH", d, 12)
        out["min_at"] = struct.unpack_from("<HH", d, 16)
    return out


DECODERS = {
    Cmd.FIRMWARE_VERSION: parse_firmware,
    Cmd.HARDWARE_ID:      parse_hardware_id,
    Cmd.CAMERA_STATE:     parse_camera_state,
    Cmd.ATTITUDE:         parse_attitude,
    Cmd.GET_STITCH_MODE:  parse_stitch_mode,
    Cmd.SET_STITCH_MODE:  parse_stitch_mode,
    Cmd.ZOOM_RANGE:       parse_zoom,
    Cmd.CURRENT_ZOOM:     parse_zoom,
    Cmd.MANUAL_ZOOM:      parse_zoom_multiple,
    Cmd.LASER_COORDS:     parse_laser_coords,
    Cmd.GET_PALETTE:      parse_palette,
    Cmd.SET_PALETTE:      parse_palette,
    Cmd.GET_THERMAL_GAIN: parse_thermal_gain,
    Cmd.SET_THERMAL_GAIN: parse_thermal_gain,
    Cmd.TF_CARD_INFO:     parse_tf_card,
    Cmd.TEMP_AT_POINT:    parse_temp_point,
    Cmd.TEMP_IN_BOX:      parse_temp_box,
}


# --------------------------------------------------------------- client

class Pod:
    """UDP client. Same shape as mt11_logger.Pod so existing callers port
    across, but built on the verified protocol above."""

    def __init__(self, ip: str = DEFAULT_IP, port: int = SDK_PORT,
                 use_tcp: bool = False):
        self.ip, self.port, self.use_tcp = ip, port, use_tcp
        self.sock: socket.socket | None = None
        self.seq = 0

    def open(self) -> None:
        kind = socket.SOCK_STREAM if self.use_tcp else socket.SOCK_DGRAM
        self.sock = socket.socket(socket.AF_INET, kind)
        self.sock.settimeout(1.0)
        if self.use_tcp:
            self.sock.connect((self.ip, self.port))

    def close(self) -> None:
        if self.sock:
            self.sock.close()
            self.sock = None

    def __enter__(self) -> "Pod":
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def send(self, cmd_id: int, data: bytes = b"") -> None:
        frame = build(cmd_id, data, self.seq)
        self.seq = (self.seq + 1) & 0xFFFF
        if self.use_tcp:
            self.sock.sendall(frame)
        else:
            self.sock.sendto(frame, (self.ip, self.port))

    def _read_frame(self, timeout: float) -> tuple[int, bytes] | None:
        self.sock.settimeout(timeout)
        try:
            buf = self.sock.recv(1024) if self.use_tcp \
                else self.sock.recvfrom(1024)[0]
        except (socket.timeout, OSError):
            return None
        if len(buf) < 10 or buf[0] != 0x55 or buf[1] != 0x66:
            return None
        dlen = struct.unpack_from("<H", buf, 3)[0]
        total = 8 + dlen + 2
        if len(buf) < total:
            return None
        if struct.unpack_from("<H", buf, total - 2)[0] != crc16(buf[:total - 2]):
            return None                     # bad CRC, discard silently
        return buf[7], buf[8:total - 2]

    def request(self, cmd_id: int, data: bytes = b"",
                timeout: float = 0.8) -> tuple[bytes | None, float | None]:
        """Send and wait for the matching ACK. Returns (payload, rtt_ms).

        0x0C returns no ACK by design, so it is sent fire-and-forget
        rather than waiting out a timeout that will never resolve.
        """
        if self.sock is None:
            raise RuntimeError("call open() first")
        if cmd_id == Cmd.PHOTO_RECORD:
            self.send(cmd_id, data)
            return None, None
        t0 = time.perf_counter()
        self.send(cmd_id, data)
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            frame = self._read_frame(max(0.01, deadline - time.perf_counter()))
            if frame and frame[0] == cmd_id:
                return frame[1], (time.perf_counter() - t0) * 1000
        return None, None

    def ask(self, cmd_id: int, data: bytes = b"", timeout: float = 0.8):
        """request() plus the decoder for that command, when one exists."""
        payload, _ = self.request(cmd_id, data, timeout)
        if payload is None:
            return None
        fn = DECODERS.get(cmd_id)
        return fn(payload) if fn else payload

    # convenience -------------------------------------------------------

    def zoom_level(self) -> float | None:
        return self.ask(Cmd.CURRENT_ZOOM)

    def stitch_mode(self) -> dict | None:
        return self.ask(Cmd.GET_STITCH_MODE)

    def wide_is_live(self) -> bool:
        """True only when the pod itself reports the wide sensor. This is
        the one positive confirmation available - the zoom level alone
        does not prove which sensor is on air."""
        m = self.stitch_mode()
        return bool(m and m["wide_active"])


if __name__ == "__main__":
    hb = build(Cmd.HEARTBEAT, b"\x00")
    want = bytes.fromhex("556601010000000000598b")
    print(f"heartbeat  {hb.hex(' ')}")
    print(f"manual     {want.hex(' ')}")
    print(f"framing/CRC verified: {hb == want}")
    print()
    fw = parse_firmware(bytes.fromhex("01000189 0a01008a 00000000"))
    print(f"manual example -> camera {fw['camera']}, gimbal {fw['gimbal']}, "
          f"zoom {fw['zoom']}")
    print("expected       -> camera v1.0.1, gimbal v0.1.10, zoom None")
    print()
    print("stitch 00 02 ->", parse_stitch_mode(b"\x00\x02"))
    try:
        set_stitch_mode(Source.WIDE, Source.THERMAL)
    except ValueError as exc:
        print()
        print("wide-angle:", exc)