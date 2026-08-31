#!/usr/bin/env python3
"""
mt11_scan_streams.py — find every RTSP stream the pod is serving.

No install needed: uses the OpenCV the GCS already depends on, which
bundles FFmpeg internally, so this does the same job as ffprobe without
adding a toolchain.

The MT11 is a quad-sensor pod but only one stream path has ever been
tried (/video1 on .25). Sensors are commonly split across two addresses
and several paths, so this walks the plausible combinations and reports
which ones actually open, with their resolution.

    python mt11_scan_streams.py
    python mt11_scan_streams.py --save     # write one frame per stream

A path that opens AND returns a frame is a real stream. One that opens
but never delivers a frame is usually a server accepting the connection
and then refusing the session - not a usable sensor.
"""

from __future__ import annotations

import argparse
import os
import socket
import sys
import time

HOSTS = ["192.168.144.25", "192.168.144.80"]
PATHS = ["video1", "video2", "video3", "video4",
         "main", "sub", "stream1", "stream2",
         "ch0", "ch1", "0", "1", "live", "h264", "h265"]
RTSP_PORT = 8554


def port_open(host: str, port: int, timeout: float = 0.6) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def probe(cv2, url: str, save: bool, settle: float = 6.0) -> tuple[bool, str]:
    """Open a stream and capture a REAL picture, not a warm-up frame.

    RTSP joins mid-GOP, so the decoder emits flat grey until the first
    keyframe arrives - saving the first frame that decodes captures that
    grey and tells you nothing about the sensor. This keeps reading and
    keeps the most detailed frame it sees, measured by pixel standard
    deviation: flat grey scores near zero, any real image scores high.
    """
    # TCP: a UDP session that never delivers looks identical to a wrong
    # path, and this has to distinguish the two.
    os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
        "rtsp_transport;tcp|max_delay;500000")
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    try:
        if not cap.isOpened():
            return False, "did not open"
        best, best_score, frames = None, -1.0, 0
        deadline = time.time() + settle
        while time.time() < deadline:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            frames += 1
            score = float(frame.std())
            if score > best_score:
                best, best_score = frame, score
            if best_score > 25.0 and frames > 30:
                break            # clearly a real picture; stop early
        if best is None:
            return False, "opened but no frame"
        h, w = best.shape[:2]
        quality = ("detail ok" if best_score > 25
                   else "STILL FLAT - decoder never got a keyframe")
        note = f"{w}x{h}  {frames} frames  var {best_score:5.1f}  {quality}"
        if save:
            name = url.split("//")[1].replace(":", "_")
            name = name.replace("/", "_") + ".png"
            cv2.imwrite(name, best)
            note += f"\n                 saved {name}"
        return True, note
    finally:
        cap.release()


def main() -> int:
    ap = argparse.ArgumentParser(description="Scan the pod for RTSP streams")
    ap.add_argument("--hosts", nargs="+", default=HOSTS)
    ap.add_argument("--port", type=int, default=RTSP_PORT)
    ap.add_argument("--save", action="store_true",
                    help="write one frame per working stream as a PNG")
    ap.add_argument("--settle", type=float, default=6.0,
                    help="seconds to watch each stream (default 6)")
    a = ap.parse_args()

    try:
        import cv2
    except ImportError:
        print("OpenCV is not installed here. Either:")
        print("  pip install opencv-python")
        print("or install FFmpeg and use ffprobe instead:")
        print("  winget install Gyan.FFmpeg")
        return 2

    print("Close the GCS before running this - two clients on the same")
    print("stream interfere, and a busy pod refuses the second session.")
    print()

    working = []
    for host in a.hosts:
        if not port_open(host, a.port):
            print(f"{host}:{a.port}  no response, skipping")
            continue
        print(f"{host}:{a.port}  answering")
        for path in PATHS:
            url = f"rtsp://{host}:{a.port}/{path}"
            ok, note = probe(cv2, url, a.save, a.settle)
            mark = "  <-- STREAM" if ok else ""
            print(f"    /{path:<9} {note}{mark}")
            if ok:
                working.append((url, note))
        print()

    print("=" * 58)
    if working:
        print("Streams that delivered a frame:")
        for url, note in working:
            print(f"  {url}   {note}")
        print()
        print("Open each in VLC to see which sensor it is. If one shows a")
        print("normal colour picture, that is the visible camera - put it")
        print("in the GCS camera settings and the image mode stops")
        print("mattering.")
    else:
        print("Nothing delivered a frame. Either the pod is serving only")
        print("the path already in use, or a client still has it open.")
        print("Check the GCS and any VLC windows are closed, then retry.")
    return 0


if __name__ == "__main__":
    sys.exit(main())