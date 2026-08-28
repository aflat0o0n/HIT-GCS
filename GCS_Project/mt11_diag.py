#!/usr/bin/env python3
"""
mt11_diag.py — read-only diagnostics and a support report.

Sends only commands from mt11_protocol.READ_ONLY. Writes nothing, moves
nothing, safe with the GCS connected.

    python mt11_diag.py
    python mt11_diag.py --report r.txt
    python mt11_diag.py --watch          # live zoom + sensor, 2 Hz

Supersedes mt11_info.py, whose source labels were wrong: it called
source 0 "visible-light" when 0 is ZOOM, and guessed source 1 was
"dual-view" when 1 is WIDE-ANGLE.
"""

from __future__ import annotations

import argparse
import io
import socket
import sys
import time
from datetime import datetime

from mt11_protocol import (Pod, Cmd, Source, DEFAULT_IP, SUBSTREAM_IP,
                           SDK_PORT, RTSP_PORT, WIDE_HANDOVER,
                           parse_firmware, parse_hardware_id, parse_zoom,
                           parse_stitch_mode, parse_camera_state,
                           parse_attitude)


def port_open(host: str, port: int, timeout: float = 0.6) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def build_report(ip: str, port: int) -> str:
    buf = io.StringIO()

    def out(s: str = "") -> None:
        print(s)
        buf.write(s + "\n")

    out("UniPod MT11 diagnostic report")
    out(f"generated {datetime.now():%Y-%m-%d %H:%M:%S}")
    out("=" * 62)
    out()
    out("Network")
    for host, label in ((DEFAULT_IP, "primary"), (SUBSTREAM_IP, "secondary")):
        out(f"  {host:<16} {label:<10} "
            f"sdk {'open' if port_open(host, SDK_PORT) else 'closed':<7} "
            f"rtsp {'open' if port_open(host, RTSP_PORT) else 'closed'}")
    out(f"  main  rtsp://{DEFAULT_IP}:{RTSP_PORT}/video1")
    out(f"  sub   rtsp://{DEFAULT_IP}:{RTSP_PORT}/video2  |  "
        f"rtsp://{SUBSTREAM_IP}:{RTSP_PORT}/video1")
    out()

    pod = Pod(ip, port)
    try:
        pod.open()
    except OSError as exc:
        out(f"SDK unreachable: {exc}")
        return buf.getvalue()

    out("Identity")
    d, rtt = pod.request(Cmd.HARDWARE_ID)
    if d:
        sn = parse_hardware_id(d)
        out(f"  serial        {sn}"
            f"{'   (8A = MT11)' if sn.upper().startswith('8A') else ''}")
    d, _ = pod.request(Cmd.FIRMWARE_VERSION)
    if d:
        fw = parse_firmware(d)
        out(f"  camera fw     {fw.get('camera') or 'not reported'}")
        out(f"  gimbal fw     {fw.get('gimbal') or 'not reported'}")
        zoom_fw = fw.get("zoom") or \
            "none - NORMAL, the MT11 has no zoom firmware"
        out(f"  zoom fw       {zoom_fw}")
        out(f"  raw           {d.hex(' ')}")
        if not fw.get("camera") or not fw.get("gimbal"):
            out("  NOTE: a version reads v0.0.0 for up to 30 s after "
                "power-on. Re-read if the pod just booted.")
    out()

    out("Video sources")
    d, _ = pod.request(Cmd.GET_STITCH_MODE)
    if d:
        m = parse_stitch_mode(d)
        out(f"  main          {m['main']}")
        out(f"  sub           {m['sub']}")
        out(f"  combination   {m['combo']}")
        out(f"  raw           {d.hex(' ')}")
        out(f"  WIDE LIVE     {'YES' if m['wide_active'] else 'no'}")
    else:
        out("  no reply")
    out()

    out("Zoom")
    d, _ = pod.request(Cmd.CURRENT_ZOOM)
    level = parse_zoom(d) if d else None
    if level is None:
        out("  current       no reply")
    else:
        lens = "wide-angle" if level <= WIDE_HANDOVER else "zoom"
        out(f"  current       {level:.1f}x   -> should be served by the "
            f"{lens} camera")
    d, _ = pod.request(Cmd.ZOOM_RANGE)
    if d:
        out(f"  maximum       {parse_zoom(d):.1f}x   "
            f"(spec 11x optical / 165x hybrid)")
    out()

    out("Camera state")
    d, _ = pod.request(Cmd.CAMERA_STATE)
    if d:
        st = parse_camera_state(d)
        if st.get("short"):
            out(f"  raw {st['raw']}  (shorter than the documented 8 bytes)")
        else:
            for k in ("record", "motion_mode", "mounting", "video_out"):
                out(f"  {k:<13} {st[k]}")
            out(f"  hdr           {'on' if st['hdr'] else 'off'}")
            out(f"  zoom linkage  {'on' if st['zoom_linkage'] else 'off'}")
    out()

    out("Attitude")
    d, _ = pod.request(Cmd.ATTITUDE)
    if d:
        a = parse_attitude(d)
        out(f"  yaw {a['yaw']:+.1f}  pitch {a['pitch']:+.1f}  "
            f"roll {a['roll']:+.1f}")
        if not -120 <= a["pitch"] <= 60:
            out(f"  NOTE: pitch {a['pitch']:+.1f} is outside the -120..60 "
                f"structural limit. Either the pod is mounted inverted or "
                f"the axis mapping needs mt11_calibrate.py.")
    pod.close()

    out()
    out("How to read this")
    out("  The pod reports which sensor is live via 0x10 main_stream.")
    out("  WIDE LIVE = YES is the only positive confirmation the")
    out("  wide-angle camera is on air. Zoom level alone does not prove it.")
    return buf.getvalue()


def watch(ip: str, port: int) -> None:
    """Live zoom level and active sensor. This is what makes the handover
    visible: set zoom and watch main flip to wide-angle."""
    print("zoom level and live sensor, Ctrl+C to stop")
    print(f"{'zoom':>8}  {'main':<14} {'sub':<10} wide?")
    with Pod(ip, port) as pod:
        try:
            while True:
                level = pod.zoom_level()
                m = pod.stitch_mode() or {}
                print(f"\r{(f'{level:.1f}x' if level else '--'):>8}  "
                      f"{m.get('main', '--'):<14} {m.get('sub', '--'):<10} "
                      f"{'WIDE' if m.get('wide_active') else '':<6}",
                      end="", flush=True)
                time.sleep(0.5)
        except KeyboardInterrupt:
            print()


def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 read-only diagnostics")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--port", type=int, default=SDK_PORT)
    ap.add_argument("--report", metavar="FILE")
    ap.add_argument("--watch", action="store_true",
                    help="live zoom + active sensor")
    a = ap.parse_args()

    if a.watch:
        watch(a.ip, a.port)
        return 0

    text = build_report(a.ip, a.port)
    if a.report:
        with open(a.report, "w", encoding="utf-8") as fh:
            fh.write(text)
        print(f"\nwritten to {a.report}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
