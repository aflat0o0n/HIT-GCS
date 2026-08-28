#!/usr/bin/env python3
"""
mt11_info.py — everything the pod will tell you, and nothing written.

This sends ONLY the read-only commands. It never writes an image mode,
never touches zoom or focus, and never moves the gimbal, so it is safe to
run at any time including with the GCS connected.

It also writes a report file suitable for sending to Reebot support,
which is the point of it right now: a case built on the pod's own
reported state is far stronger than a description of symptoms.

    python mt11_info.py                  # print the report
    python mt11_info.py --report r.txt   # also write it to a file
    python mt11_info.py --raw            # include raw hex for every field

What is NOT readable over this SDK, so do not read anything into its
absence:

    absolute zoom level   0x0F is a setter; its reply is an ack only
    standard zoom level   no getter at all
    which visible sensor  wide vs zoom is implied by zoom level, and the
                          pod does not report it either way

Those three gaps are why the zoom level display in UniGCS is the only
source of truth for what the visible channel is actually doing.
"""

from __future__ import annotations

import argparse
import io
import socket
import sys
import time
from datetime import datetime

from mt11_logger import (Pod, Cmd, MODES, DEFAULT_IP, SUBSTREAM_IP,
                         SDK_PORT)

RTSP_PORT = 8554

# (main, sub) sources as reported by 0x10. 0 and 2 confirmed on this pod;
# 1 is the remaining dual-view combination by elimination.
SOURCES = {0: "visible-light", 1: "dual-view?", 2: "thermal"}

# The three combinations section 4.1.3 says the MT11 supports.
KNOWN_COMBOS = {
    (0, 2): "main visible-light, sub thermal   (default)",
    (1, 2): "main dual-view, sub thermal",
    (2, 0): "main thermal, sub visible-light",
}

QUERIES = [
    (Cmd.HEARTBEAT,        b"\x00", "heartbeat"),
    (Cmd.FIRMWARE_VERSION, b"",     "firmware"),
    (Cmd.HARDWARE_ID,      b"",     "hardware id"),
    (Cmd.GIMBAL_CONFIG,    b"",     "gimbal config"),
    (Cmd.ATTITUDE,         b"",     "attitude"),
    (Cmd.GET_IMAGE_MODE,   b"",     "image mode"),
    (Cmd.MAX_ZOOM,         b"",     "max zoom"),
]


def port_open(host: str, port: int, timeout: float = 0.6) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def decode(cmd_id: int, d: bytes) -> list[str]:
    """Human-readable lines for one reply. Empty list if nothing to add."""
    if cmd_id == Cmd.FIRMWARE_VERSION and d:
        # Reebot ships gimbal and camera firmware separately and a
        # mismatch between them is a documented fault (flashing red).
        # Byte grouping here is provisional - compare against the two
        # versions the app shows rather than trusting this split.
        return [f"bytes: {d.hex(' ')}",
                "compare with Camera Firmware and Gimbal Firmware in "
                "UniGCS -> three-dot menu"]
    if cmd_id == Cmd.HARDWARE_ID and d:
        txt = d.rstrip(b"\x00").decode("ascii", "ignore")
        return [f"serial: {txt}"] if txt.isprintable() and txt else []
    if cmd_id == Cmd.MAX_ZOOM and len(d) >= 2:
        return [f"{d[0] + d[1] / 10.0:.1f}x max "
                f"(spec: 11x optical, 165x hybrid)"]
    if cmd_id == Cmd.GET_IMAGE_MODE and len(d) >= 2:
        pair = (d[0], d[1])
        out = [f"main: {SOURCES.get(d[0], f'?{d[0]}')}   "
               f"sub: {SOURCES.get(d[1], f'?{d[1]}')}"]
        out.append(KNOWN_COMBOS.get(pair, "NOT one of the three documented "
                                          "combinations"))
        return out
    if cmd_id == Cmd.ATTITUDE and len(d) >= 12:
        import struct
        y, p, r = struct.unpack_from("<3h", d, 0)
        return [f"yaw {y / 10:.1f}  pitch {p / 10:.1f}  roll {r / 10:.1f}"]
    if cmd_id == Cmd.GIMBAL_CONFIG and len(d) >= 5:
        return [f"TF card {'present' if d[2] else 'absent'}   "
                f"recording {'yes' if d[3] == 1 else 'no'}   "
                f"mode {MODES.get(d[4], f'?{d[4]}')}",
                "(field offsets vary across SIYI-family pods; provisional)"]
    return []


def build(ip: str, port: int, raw: bool) -> str:
    buf = io.StringIO()

    def out(s: str = "") -> None:
        print(s)
        buf.write(s + "\n")

    out("UniPod MT11 information report")
    out(f"generated {datetime.now():%Y-%m-%d %H:%M:%S}")
    out(f"pod {ip}:{port}")
    out("=" * 60)
    out()

    out("Network")
    for host, label in ((DEFAULT_IP, "primary"), (SUBSTREAM_IP, "secondary")):
        sdk = "open" if port_open(host, SDK_PORT) else "no response"
        rtsp = "open" if port_open(host, RTSP_PORT) else "no response"
        out(f"  {host:<16} {label:<10} sdk/{SDK_PORT} {sdk:<12} "
            f"rtsp/{RTSP_PORT} {rtsp}")
    out(f"  main stream   rtsp://{DEFAULT_IP}:{RTSP_PORT}/video1")
    out(f"  sub stream    rtsp://{DEFAULT_IP}:{RTSP_PORT}/video2")
    out(f"                rtsp://{SUBSTREAM_IP}:{RTSP_PORT}/video1")
    out()

    pod = Pod(ip, port)
    try:
        pod.open()
    except OSError as exc:
        out(f"Could not reach the pod over the SDK: {exc}")
        return buf.getvalue()

    out("Pod replies (read-only commands only)")
    for cmd_id, data, name in QUERIES:
        payload, rtt = pod.request(cmd_id, data, timeout=0.8)
        if payload is None:
            out(f"  {name:<16} 0x{cmd_id:02X}   no reply")
            continue
        head = f"  {name:<16} 0x{cmd_id:02X}"
        if rtt is not None:
            head += f"   {rtt:.0f} ms"
        out(head)
        if raw or not decode(cmd_id, payload):
            out(f"      raw {payload.hex(' ')}")
        for line in decode(cmd_id, payload):
            out(f"      {line}")
        time.sleep(0.1)
    pod.close()

    out()
    out("Not readable over this SDK")
    out("  absolute zoom level   0x0F is a setter; reply is an ack only")
    out("  standard zoom level   no getter exists")
    out("  active visible sensor  wide vs zoom is set by zoom level and")
    out("                         is not reported either way")
    out()
    out("Read these from UniGCS instead: zoom level display (top-left),")
    out("absolute zoom ratio (beside the slider), camera firmware and")
    out("gimbal firmware versions, and the status indicator on boot.")
    return buf.getvalue()


def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 read-only information")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--port", type=int, default=SDK_PORT)
    ap.add_argument("--raw", action="store_true",
                    help="include raw hex for every field")
    ap.add_argument("--report", metavar="FILE", default=None,
                    help="also write the report to a file")
    a = ap.parse_args()

    text = build(a.ip, a.port, a.raw)
    if a.report:
        with open(a.report, "w", encoding="utf-8") as fh:
            fh.write(text)
        print()
        print(f"written to {a.report}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
