#!/usr/bin/env python3
"""
mt11_ctl.py — one control tool, built on the verified SDK.

Replaces mt11_zoom.py, mt11_stdzoom.py, mt11_wide.py, mt11_viewmode.py,
mt11_imagemode.py, mt11_recover.py and mt11_defaults.py, all of which
carry wrong source labels or a wrong model of how wide-angle is reached.

    python mt11_ctl.py state
    python mt11_ctl.py wide                 # go find the wide camera
    python mt11_ctl.py zoom 1.0
    python mt11_ctl.py zoom --in 20         # 20 standard-zoom pulses
    python mt11_ctl.py sources zoom thermal
    python mt11_ctl.py focus --auto
    python mt11_ctl.py sweep                # map the handover boundary
    python mt11_ctl.py defaults
    python mt11_ctl.py center               # MOVES the gimbal

Every subcommand takes --ip and --port.

The one thing to understand
---------------------------
Wide-angle CANNOT be selected. 0x11 accepts zoom, thermal and
zoom+thermal only. The wide camera is reached by lowering the zoom level
until the pod switches to it, and the pod then REPORTS main_stream =
wide. That report - not the zoom number, not the picture - is the
confirmation, and `wide` below polls for exactly it.
"""

from __future__ import annotations

import argparse
import sys
import time

from mt11_protocol import (Pod, Cmd, Source, DEFAULT_IP, SDK_PORT,
                           WIDE_HANDOVER, SETTABLE_MAIN, SETTABLE_SUB,
                           absolute_zoom, manual_zoom, manual_focus,
                           auto_focus, set_stitch_mode, center,
                           photo_record, parse_zoom, parse_stitch_mode,
                           FUNC_ZOOM_LINKAGE)

NAMES = {"zoom": Source.ZOOM, "thermal": Source.THERMAL,
         "both": Source.ZOOM_THERMAL}


def show(pod: Pod, label: str = "") -> dict:
    m = pod.stitch_mode() or {}
    level = pod.zoom_level()
    lens = ("--" if level is None else
            "wide-angle" if level <= WIDE_HANDOVER else "zoom")
    if label:
        print(f"{label}")
    print(f"  sources  main {m.get('main', '--')}, sub {m.get('sub', '--')}"
          f"   [{m.get('combo', '--')}]")
    print(f"  zoom     {'--' if level is None else f'{level:.1f}x'}"
          f"   expected sensor: {lens}")
    print(f"  WIDE     {'LIVE' if m.get('wide_active') else 'not live'}")
    return {"mode": m, "zoom": level}


def pulse_zoom(pod: Pod, direction: int, count: int, gap: float) -> None:
    """Standard zoom is a direction. The trailing stop is unconditional -
    an unstopped direction command leaves the lens travelling."""
    word = "in" if direction > 0 else "out"
    for i in range(count):
        payload, _ = pod.request(Cmd.MANUAL_ZOOM, manual_zoom(direction),
                                 timeout=0.4)
        lvl = parse_zoom(payload) if payload and len(payload) >= 2 else None
        print(f"\r  zoom {word} {i + 1}/{count}"
              f"{f'   now {lvl:.1f}x' if lvl else ''}   ",
              end="", flush=True)
        time.sleep(gap)
    pod.request(Cmd.MANUAL_ZOOM, manual_zoom(0), timeout=0.6)
    print("\n  stopped")


def cmd_state(pod: Pod, a) -> int:
    show(pod, "State")
    return 0


def cmd_wide(pod: Pod, a) -> int:
    """Walk zoom down until the pod reports the wide sensor."""
    show(pod, "Before")
    print()
    print(f"Lowering zoom toward 1.0x and watching for main_stream=wide.")
    print("Wide-angle cannot be commanded; it is reached, not selected.")
    print()

    # Standard zoom is independent of absolute zoom and has no getter, so
    # drive it out first or a high standard level will mask everything.
    print("  clearing standard zoom")
    pulse_zoom(pod, -1, a.pulses, a.gap)

    for level in (3.0, 2.5, 2.0, 1.5, 1.0):
        pod.request(Cmd.ABSOLUTE_ZOOM, absolute_zoom(level), timeout=1.0)
        time.sleep(a.settle)
        m = pod.stitch_mode() or {}
        now = pod.zoom_level()
        flag = "  <-- WIDE IS LIVE" if m.get("wide_active") else ""
        print(f"  set {level:.1f}x   reads "
              f"{'--' if now is None else f'{now:.1f}x'}   "
              f"main {m.get('main', '--')}{flag}")
        if m.get("wide_active"):
            print()
            print("The pod is reporting the wide-angle camera. Reconnect")
            print("VLC - RTSP will not resubscribe on its own.")
            return 0

    print()
    show(pod, "After")
    print()
    print("The pod never reported wide-angle. Either the handover is not")
    print("firing, or this unit does not expose wide over the stream at")
    print("all. Send `mt11_diag.py --report` to Reebot with this result.")
    return 1


def cmd_zoom(pod: Pod, a) -> int:
    if a.level is not None:
        pod.request(Cmd.ABSOLUTE_ZOOM, absolute_zoom(a.level), timeout=1.0)
        time.sleep(1.5)
    elif a.zin:
        pulse_zoom(pod, +1, a.zin, a.gap)
    elif a.out:
        pulse_zoom(pod, -1, a.out, a.gap)
    show(pod, "Now")
    return 0


def cmd_sources(pod: Pod, a) -> int:
    try:
        data = set_stitch_mode(NAMES[a.main], NAMES[a.sub])
    except (KeyError, ValueError) as exc:
        print(exc if isinstance(exc, ValueError)
              else f"unknown source; choose from {sorted(NAMES)}")
        return 2
    payload, _ = pod.request(Cmd.SET_STITCH_MODE, data, timeout=1.0)
    if payload:
        print(f"  ack {parse_stitch_mode(payload)}")
    time.sleep(1.0)
    show(pod, "Now")
    print()
    print("Reconnect VLC after a source change.")
    return 0


def cmd_focus(pod: Pod, a) -> int:
    if a.auto:
        pod.request(Cmd.AUTO_FOCUS, auto_focus(a.x, a.y), timeout=1.0)
        print(f"  auto focus at ({a.x}, {a.y})")
        print("  NOTE: in zoom+thermal dual view the x range is HALF the")
        print("  stream width, so full-frame coordinates land wrong.")
    else:
        direction = +1 if a.far else -1
        for _ in range(a.pulses):
            pod.request(Cmd.MANUAL_FOCUS, manual_focus(direction),
                        timeout=0.4)
            time.sleep(0.25)
        pod.request(Cmd.MANUAL_FOCUS, manual_focus(0), timeout=0.4)
        print(f"  focus driven {'far' if a.far else 'near'}, then stopped")
    return 0


def cmd_sweep(pod: Pod, a) -> int:
    """Map where the wide/zoom handover actually happens."""
    print("Stepping across the handover. The pod's own main_stream report")
    print("is the ground truth, so this needs no judgement by eye.")
    print()
    print(f"  {'set':>6} {'reads':>7}  {'main':<14} wide?")
    seen = []
    for level in (1.0, 1.5, 2.0, 2.5, 2.8, 3.0, 3.1, 3.2, 3.3,
                  3.4, 3.5, 4.0, 5.0):
        pod.request(Cmd.ABSOLUTE_ZOOM, absolute_zoom(level), timeout=1.0)
        time.sleep(a.settle)
        m = pod.stitch_mode() or {}
        now = pod.zoom_level()
        wide = m.get("wide_active")
        seen.append((level, wide))
        print(f"  {level:5.1f}x {('--' if now is None else f'{now:5.1f}x'):>7}"
              f"  {m.get('main', '--'):<14} {'WIDE' if wide else ''}")
    pod.request(Cmd.ABSOLUTE_ZOOM, absolute_zoom(1.0), timeout=1.0)
    print()
    live = [l for l, w in seen if w]
    if live:
        print(f"  wide-angle live from {min(live):.1f}x to {max(live):.1f}x")
        print("  Handover works. Stay below the upper bound for wide.")
    else:
        print("  The pod never reported wide-angle at any level.")
        print("  That is the finding to report - it is not a setting.")
    return 0


def cmd_defaults(pod: Pod, a) -> int:
    """Documented defaults only. There is no factory-reset command in
    this SDK and this does not go looking for one by probing opcodes."""
    show(pod, "Before")
    print()
    print("Restoring:")
    pod.request(Cmd.SET_STITCH_MODE,
                set_stitch_mode(Source.ZOOM, Source.THERMAL), timeout=1.0)
    print("  sources  main zoom, sub thermal")
    pulse_zoom(pod, -1, a.pulses, a.gap)
    pod.request(Cmd.ABSOLUTE_ZOOM, absolute_zoom(1.0), timeout=1.0)
    time.sleep(1.5)
    print("  absolute zoom 1.0x")
    pod.request(Cmd.AUTO_FOCUS, auto_focus(), timeout=1.0)
    pod.request(Cmd.MANUAL_FOCUS, manual_focus(0), timeout=0.5)
    print("  auto focus")
    print()
    show(pod, "After")
    print()
    print("Not reachable from the SDK:")
    print("  IP addresses  UniGCS three-dot -> Scan -> Reset / Reset All,")
    print("                then REBOOT before the secondary stream works")
    print("  ISP defaults  tap AUTO -> Restore Default Parameters")
    return 0


def cmd_center(pod: Pod, a) -> int:
    print("The gimbal will MOVE. Ctrl+C now if it is not clear.")
    time.sleep(2.0)
    pod.request(Cmd.CENTER, center(a.mode), timeout=1.0)
    print(f"  centre command {a.mode} sent")
    return 0


def cmd_linkage(pod: Pod, a) -> int:
    """0x0C func 10 toggles zoom linkage. It has no explicit set, only a
    toggle, so read the state from 0x0A before and after."""
    before = pod.ask(Cmd.CAMERA_STATE) or {}
    print(f"  zoom linkage before: {before.get('zoom_linkage')}")
    pod.request(Cmd.PHOTO_RECORD, photo_record(FUNC_ZOOM_LINKAGE))
    time.sleep(1.0)
    after = pod.ask(Cmd.CAMERA_STATE) or {}
    print(f"  zoom linkage after:  {after.get('zoom_linkage')}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 control")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--port", type=int, default=SDK_PORT)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("state").set_defaults(fn=cmd_state)

    p = sub.add_parser("wide", help="hunt for the wide-angle camera")
    p.add_argument("--pulses", type=int, default=25)
    p.add_argument("--gap", type=float, default=0.25)
    p.add_argument("--settle", type=float, default=2.5)
    p.set_defaults(fn=cmd_wide)

    p = sub.add_parser("zoom")
    p.add_argument("level", nargs="?", type=float, default=None)
    p.add_argument("--in", dest="zin", type=int, metavar="N")
    p.add_argument("--out", type=int, metavar="N")
    p.add_argument("--gap", type=float, default=0.25)
    p.set_defaults(fn=cmd_zoom)

    p = sub.add_parser("sources")
    p.add_argument("main", choices=sorted(NAMES))
    p.add_argument("sub", choices=["zoom", "thermal"])
    p.set_defaults(fn=cmd_sources)

    p = sub.add_parser("focus")
    p.add_argument("--auto", action="store_true")
    p.add_argument("--far", action="store_true")
    p.add_argument("--x", type=int, default=0)
    p.add_argument("--y", type=int, default=0)
    p.add_argument("--pulses", type=int, default=12)
    p.set_defaults(fn=cmd_focus)

    p = sub.add_parser("sweep", help="map the wide/zoom handover")
    p.add_argument("--settle", type=float, default=2.5)
    p.set_defaults(fn=cmd_sweep)

    p = sub.add_parser("defaults")
    p.add_argument("--pulses", type=int, default=25)
    p.add_argument("--gap", type=float, default=0.25)
    p.set_defaults(fn=cmd_defaults)

    p = sub.add_parser("center", help="MOVES the gimbal")
    p.add_argument("--mode", type=int, default=1, choices=[1, 2, 3, 4])
    p.set_defaults(fn=cmd_center)

    sub.add_parser("linkage", help="toggle zoom linkage").set_defaults(
        fn=cmd_linkage)

    a = ap.parse_args()
    pod = Pod(a.ip, a.port)
    try:
        pod.open()
    except OSError as exc:
        print(f"Could not reach the pod: {exc}")
        return 2
    try:
        return a.fn(pod, a)
    finally:
        pod.close()


if __name__ == "__main__":
    sys.exit(main())
