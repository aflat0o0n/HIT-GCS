#!/usr/bin/env python3
"""
mt11_logger.py
==============

Self-contained data acquisition tool for the Reebot/SIYI UniPod MT11.

One file. Standard library only. No Qt, no drone, no flight controller,
no datalink -- just the pod on Ethernet and this script.

    Pod  --(GH1.25-4P to RJ45)--  laptop
    laptop static IP  192.168.144.30 / 255.255.255.0
    pod               192.168.144.25 : 37260

Usage
-----
    python mt11_logger.py                     # 60 s at 10 Hz
    python mt11_logger.py --duration 0        # until Ctrl+C
    python mt11_logger.py --rate 20 --duration 600
    python mt11_logger.py --raw               # also dump every frame
    python mt11_logger.py --sweep             # see warning below

Outputs into ./mt11_logs/
    mt11_<stamp>.csv    one row per sample
    mt11_<stamp>.log    session log
    mt11_<stamp>.json   summary + raw payloads of everything that answered
    mt11_<stamp>.hex    every frame received (--raw only)

Protocol note
-------------
The 0x5566 framing and CRC16/XMODEM below are verified against published
SIYI example frames. The COMMAND IDs are from the SIYI gimbal SDK and are
NOT confirmed for the MT11 -- the pod was co-designed with SIYI and uses
SIYI's default addressing, so most should carry over, but the capability
probe exists precisely to tell you which ones really do.

>>> WARNING ON --sweep <<<
The sweep sends every ID from 0x00 to 0x3F looking for undocumented
commands (the laser rangefinder and AI tracking are MT11-specific and not
in the public SIYI SDK). Some IDs WILL command gimbal motion or change
camera state. Bench only, pod clear of obstructions.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import platform
import socket
import statistics
import struct
import sys
import time

RTSP_PORT = 8554
#DEFAULT_IP = "127.0.0.1"
DEFAULT_IP = "192.168.144.25"
SUBSTREAM_IP = "192.168.144.80"
SDK_PORT = 37260
STX = b"\x55\x66"


# ==========================================================================
# Protocol
# ==========================================================================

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


class Cmd:
    HEARTBEAT        = 0x00
    FIRMWARE_VERSION = 0x01
    HARDWARE_ID      = 0x02
    MANUAL_ZOOM      = 0x05
    MANUAL_FOCUS     = 0x06
    ROTATE           = 0x07
    CENTER           = 0x08
    GIMBAL_CONFIG    = 0x0A
    PHOTO_VIDEO      = 0x0C
    ATTITUDE         = 0x0D
    SET_ANGLE        = 0x0E
    ABSOLUTE_ZOOM    = 0x0F
    GET_IMAGE_MODE   = 0x10
    SET_IMAGE_MODE   = 0x11
    MAX_ZOOM         = 0x16


# Read-only. Safe to send at any time.
READ_ONLY = [
    (Cmd.HEARTBEAT,        b"\x00", "heartbeat"),
    (Cmd.FIRMWARE_VERSION, b"",     "firmware version"),
    (Cmd.HARDWARE_ID,      b"",     "hardware id"),
    (Cmd.GIMBAL_CONFIG,    b"",     "gimbal config"),
    (Cmd.ATTITUDE,         b"",     "gimbal attitude"),
    (Cmd.GET_IMAGE_MODE,   b"",     "image mode"),
    (Cmd.MAX_ZOOM,         b"",     "max zoom"),
]

# Changes state or moves the gimbal. Never sent automatically.
MUTATING = {Cmd.MANUAL_ZOOM, Cmd.MANUAL_FOCUS, Cmd.ROTATE, Cmd.CENTER,
            Cmd.PHOTO_VIDEO, Cmd.SET_ANGLE, Cmd.ABSOLUTE_ZOOM,
            Cmd.SET_IMAGE_MODE}

MODES = {0: "Lock", 1: "Follow", 2: "FPV"}


class Pod:
    """Minimal MT11 client: send commands, receive and decode frames."""

    def __init__(self, ip: str, port: int, use_tcp: bool = False):
        self.ip, self.port, self.use_tcp = ip, port, use_tcp
        self.sock: socket.socket | None = None
        self.rx = bytearray()
        self.seq = 0
        # decoded state
        self.yaw = self.pitch = self.roll = None
        self.yaw_rate = self.pitch_rate = self.roll_rate = None
        self.zoom = self.max_zoom = None
        self.mode = self.recording = self.sd_present = None
        self.firmware = self.hardware_id = None
        self.raw_fields = (0, 0, 0, 0, 0, 0)

    def open(self) -> None:
        if self.use_tcp:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(3.0)
            s.connect((self.ip, self.port))
        else:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect((self.ip, self.port))
        s.setblocking(False)          # so RTT measures the link, not our timeout
        self.sock = s

    def close(self) -> None:
        if self.sock:
            self.sock.close()
            self.sock = None

    def send(self, cmd_id: int, data: bytes = b"") -> None:
        body = (STX + b"\x01" + struct.pack("<H", len(data))
                + struct.pack("<H", self.seq) + bytes([cmd_id]) + data)
        self.seq = (self.seq + 1) & 0xFFFF
        self.sock.send(body + struct.pack("<H", crc16(body)))

    def drain(self) -> None:
        while True:
            try:
                chunk = self.sock.recv(4096)
            except (BlockingIOError, socket.timeout, OSError):
                return
            if not chunk:
                return
            self.rx.extend(chunk)
            if len(self.rx) > 65536:
                del self.rx[:-8192]

    def next_frame(self) -> tuple[int, bytes] | None:
        buf = self.rx
        while True:
            i = buf.find(STX)
            if i < 0:
                buf.clear()
                return None
            if i:
                del buf[:i]
            if len(buf) < 10:
                return None
            n = struct.unpack_from("<H", buf, 3)[0]
            if n > 4096:
                del buf[:2]
                continue
            total = 10 + n
            if len(buf) < total:
                return None
            frame = bytes(buf[:total])
            if struct.unpack_from("<H", frame, total - 2)[0] != crc16(frame[:-2]):
                del buf[:2]        # length field untrustworthy, skip STX only
                continue
            del buf[:total]
            return frame[7], frame[8:total - 2]

    def apply(self, cmd_id: int, d: bytes) -> None:
        if cmd_id == Cmd.ATTITUDE and len(d) >= 12:
            y, p, r, yv, pv, rv = struct.unpack_from("<6h", d, 0)
            self.raw_fields = (y, p, r, yv, pv, rv)
            self.yaw, self.pitch, self.roll = y / 10, p / 10, r / 10
            self.yaw_rate, self.pitch_rate, self.roll_rate = yv / 10, pv / 10, rv / 10
        elif cmd_id == Cmd.MAX_ZOOM and len(d) >= 2:
            self.max_zoom = d[0] + d[1] / 10
        elif cmd_id == Cmd.ABSOLUTE_ZOOM and len(d) >= 2:
            self.zoom = d[0] + d[1] / 10
        elif cmd_id == Cmd.GIMBAL_CONFIG and len(d) >= 5:
            # Offsets vary across SIYI models -- treat as provisional until
            # you have watched these change on the real pod.
            self.sd_present = bool(d[2])
            self.recording = bool(d[3] == 1)
            self.mode = MODES.get(d[4])
        elif cmd_id == Cmd.FIRMWARE_VERSION and d:
            self.firmware = d.hex()
        elif cmd_id == Cmd.HARDWARE_ID and d:
            # Real MT11 returns an ASCII serial padded with NULs.
            txt = d.rstrip(b"\x00").decode("ascii", "ignore")
            self.hardware_id = txt if txt.isprintable() and txt else d.hex()

    def request(self, cmd_id: int, data: bytes = b"",
                timeout: float = 0.6) -> tuple[bytes | None, float | None]:
        """Send and wait for the matching reply. Returns (payload, rtt_ms)."""
        self.rx.clear()
        t0 = time.perf_counter()
        try:
            self.send(cmd_id, data)
        except OSError:
            return None, None
        while time.perf_counter() - t0 < timeout:
            self.drain()
            while True:
                f = self.next_frame()
                if f is None:
                    break
                self.apply(*f)
                if f[0] == cmd_id:
                    return f[1], (time.perf_counter() - t0) * 1000
            time.sleep(0.0005)
        return None, None


# ==========================================================================
# Output helper
# ==========================================================================

class Tee:
    def __init__(self, path: str):
        self.fh = open(path, "w", encoding="utf-8")

    def __call__(self, msg: str = "") -> None:
        print(msg)
        self.fh.write(msg + "\n")
        self.fh.flush()

    def close(self) -> None:
        self.fh.close()


def rule(log: Tee, title: str) -> None:
    log("")
    log("=" * 66)
    log(f"  {title}")
    log("=" * 66)


# ==========================================================================
# Stages
# ==========================================================================

def check_connection(log: Tee, ip: str, port: int) -> dict:
    rule(log, "CONNECTION")
    info = {"target_ip": ip, "sdk_port": port,
            "host": platform.node(), "platform": platform.platform(),
            "python": sys.version.split()[0]}

    local = None
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((ip, 1))
        local = s.getsockname()[0]
        s.close()
    except OSError:
        pass
    info["local_address"] = local

    log(f"  Host           : {info['host']}")
    log(f"  Local address  : {local or 'UNRESOLVED'}")
    if local and not local.startswith("192.168.144."):
        log("  !! Not on 192.168.144.x -- packets are going out of the wrong")
        log("     interface. Set a static IP such as 192.168.144.30/24.")
    log(f"  Pod            : {ip}:{port}")

    for label, host in (("main", ip), ("sub ", SUBSTREAM_IP)):
        t0 = time.perf_counter()
        try:
            with socket.create_connection((host, RTSP_PORT), timeout=1.5):
                ms = (time.perf_counter() - t0) * 1000
                log(f"  RTSP {label}      : {host}:{RTSP_PORT}  OK ({ms:.1f} ms)")
                info[f"rtsp_{label.strip()}"] = True
        except OSError:
            log(f"  RTSP {label}      : {host}:{RTSP_PORT}  no response")
            info[f"rtsp_{label.strip()}"] = False

    log(f"  Stream URL     : rtsp://{ip}:{RTSP_PORT}/video1")
    return info


def probe(log: Tee, pod: Pod, sweep: bool) -> dict:
    rule(log, "CAPABILITY PROBE")
    log(f"  {'CMD':>5}  {'NAME':<18} {'RTT':>9}  {'LEN':>3}  PAYLOAD")
    log(f"  {'-'*5}  {'-'*18} {'-'*9}  {'-'*3}  {'-'*26}")

    out, answered = {}, []
    for cmd_id, data, name in READ_ONLY:
        payload, rtt = pod.request(cmd_id, data)
        if payload is None:
            log(f"  0x{cmd_id:02X}   {name:<18} {'--':>9}  {'--':>3}  no reply")
            out[f"0x{cmd_id:02X}"] = {"name": name, "responded": False}
            continue
        answered.append(cmd_id)
        h = payload.hex(" ")
        log(f"  0x{cmd_id:02X}   {name:<18} {rtt:8.1f}ms  {len(payload):>3}  "
            f"{h if len(h) <= 26 else h[:24] + '..'}")
        out[f"0x{cmd_id:02X}"] = {"name": name, "responded": True,
                                  "rtt_ms": round(rtt, 2), "len": len(payload),
                                  "payload_hex": payload.hex()}

    if sweep:
        log("")
        log("  Undocumented ID sweep 0x00-0x3F:")
        known = {c for c, _, _ in READ_ONLY}
        hits = 0
        for cmd_id in range(0x40):
            if cmd_id in known:
                continue
            payload, rtt = pod.request(cmd_id, b"", timeout=0.3)
            if payload is not None:
                hits += 1
                answered.append(cmd_id)
                tag = "   <-- MUTATING in SIYI SDK" if cmd_id in MUTATING else ""
                log(f"  0x{cmd_id:02X}   replied {len(payload):>3} bytes: "
                    f"{payload.hex(' ')}{tag}")
                out[f"0x{cmd_id:02X}"] = {
                    "name": "undocumented", "responded": True,
                    "rtt_ms": round(rtt, 2) if rtt else None,
                    "len": len(payload), "payload_hex": payload.hex(),
                    "mutating_in_siyi_sdk": cmd_id in MUTATING}
        if not hits:
            log("  (nothing else answered)")

    log("")
    log("  Answering IDs : "
        + (", ".join(f"0x{c:02X}" for c in sorted(set(answered))) or "NONE"))
    log("")
    log(f"  firmware      : {pod.firmware or 'unknown'}")
    log(f"  hardware id   : {pod.hardware_id or 'unknown'}")
    log(f"  max zoom      : {pod.max_zoom if pod.max_zoom is not None else 'unknown'}")
    log(f"  mode          : {pod.mode or 'unknown'}")
    log(f"  recording     : {pod.recording if pod.recording is not None else 'unknown'}")
    log(f"  SD card       : {pod.sd_present if pod.sd_present is not None else 'unknown'}")

    return {"probes": out, "answering_ids": sorted(set(answered))}


COLUMNS = ["iso_time", "t_rel_s", "yaw_deg", "pitch_deg", "roll_deg",
           "yaw_rate_dps", "pitch_rate_dps", "roll_rate_dps",
           "rtt_ms", "zoom", "mode", "recording",
           # Undecoded int16s exactly as the pod sent them. The axis mapping
           # above is a SIYI-SDK assumption and is NOT confirmed for the MT11,
           # so keep these to work out the real one.
           "f0", "f1", "f2", "f3", "f4", "f5"]


def acquire(log: Tee, pod: Pod, csv_path: str, duration: float,
            rate: float, raw_fh) -> dict:
    rule(log, "ACQUISITION")
    log(f"  Rate     : {rate:g} Hz")
    log(f"  Duration : {'until Ctrl+C' if duration <= 0 else f'{duration:g} s'}")
    log(f"  CSV      : {csv_path}")
    log("")

    period = 1.0 / rate
    t_start = time.monotonic()
    wall = dt.datetime.now().astimezone()
    sent = got = 0
    rtts, yaws, pitches, rolls, gaps = [], [], [], [], []
    last_t = None
    interrupted = False

    fh = open(csv_path, "w", newline="", encoding="utf-8")
    w = csv.writer(fh)
    w.writerow(COLUMNS)

    try:
        tick = t_start
        while duration <= 0 or (time.monotonic() - t_start) < duration:
            now = time.monotonic()
            if now < tick:
                time.sleep(min(0.002, tick - now))
                continue
            tick += period

            t0 = time.perf_counter()
            try:
                pod.send(Cmd.ATTITUDE)
            except OSError as exc:
                log(f"  !! send failed: {exc}")
                break
            sent += 1

            payload = None
            limit = t0 + min(period * 0.9, 0.5)
            while time.perf_counter() < limit:
                pod.drain()
                f = pod.next_frame()
                if f is None:
                    time.sleep(0.0005)
                    continue
                if raw_fh:
                    raw_fh.write(f"{time.monotonic()-t_start:9.3f}  "
                                 f"0x{f[0]:02X}  {f[1].hex(' ')}\n")
                pod.apply(*f)
                if f[0] == Cmd.ATTITUDE:
                    payload = f[1]
                    break
            if payload is None:
                continue

            rtt = (time.perf_counter() - t0) * 1000
            got += 1
            rtts.append(rtt)
            t_rel = time.monotonic() - t_start
            if last_t is not None:
                gaps.append(t_rel - last_t)
            last_t = t_rel
            yaws.append(pod.yaw); pitches.append(pod.pitch); rolls.append(pod.roll)

            w.writerow([
                (wall + dt.timedelta(seconds=t_rel)).isoformat(timespec="milliseconds"),
                f"{t_rel:.3f}",
                f"{pod.yaw:.1f}", f"{pod.pitch:.1f}", f"{pod.roll:.1f}",
                f"{pod.yaw_rate:.1f}", f"{pod.pitch_rate:.1f}", f"{pod.roll_rate:.1f}",
                f"{rtt:.2f}",
                "" if pod.zoom is None else f"{pod.zoom:.1f}",
                pod.mode or "",
                "" if pod.recording is None else int(pod.recording),
                *pod.raw_fields])

            if got % max(1, int(rate)) == 0:
                fh.flush()
                print(f"\r  yaw {pod.yaw:+7.1f}  pitch {pod.pitch:+7.1f}  "
                      f"roll {pod.roll:+7.1f}   rtt {rtt:5.1f} ms   "
                      f"{got}/{sent}", end="", flush=True)
    except KeyboardInterrupt:
        interrupted = True
    finally:
        print()
        fh.close()

    elapsed = time.monotonic() - t_start
    s = {"duration_s": round(elapsed, 2), "interrupted": interrupted,
         "sent": sent, "received": got,
         "reply_rate_pct": round(100 * got / sent, 1) if sent else 0.0,
         "effective_hz": round(got / elapsed, 2) if elapsed else 0.0}
    if rtts:
        o = sorted(rtts)
        s["rtt_ms"] = {"min": round(min(rtts), 2),
                       "mean": round(statistics.fmean(rtts), 2),
                       "p95": round(o[max(0, int(len(o) * 0.95) - 1)], 2),
                       "max": round(max(rtts), 2)}
    if gaps:
        s["worst_gap_s"] = round(max(gaps), 3)
        s["dropouts_over_1s"] = sum(1 for g in gaps if g > 1.0)
    if yaws:
        s["yaw_deg"] = {"min": round(min(yaws), 1), "max": round(max(yaws), 1)}
        s["pitch_deg"] = {"min": round(min(pitches), 1), "max": round(max(pitches), 1)}
        s["roll_deg"] = {"min": round(min(rolls), 1), "max": round(max(rolls), 1)}

    log("")
    log(f"  Sent {sent}, received {got} ({s['reply_rate_pct']}%), "
        f"effective {s['effective_hz']} Hz")
    if rtts:
        r = s["rtt_ms"]
        log(f"  RTT  min {r['min']} / mean {r['mean']} / p95 {r['p95']} / max {r['max']} ms")
    if gaps:
        log(f"  Worst sample gap {s['worst_gap_s']} s, "
            f"{s['dropouts_over_1s']} dropouts over 1 s")
    if yaws:
        log(f"  Yaw   {s['yaw_deg']['min']:+.1f} .. {s['yaw_deg']['max']:+.1f} deg")
        log(f"  Pitch {s['pitch_deg']['min']:+.1f} .. {s['pitch_deg']['max']:+.1f} deg")
        log(f"  Roll  {s['roll_deg']['min']:+.1f} .. {s['roll_deg']['max']:+.1f} deg")
    else:
        log("  No attitude decoded. Either 0x0D is not the attitude command on")
        log("  this pod, or its payload layout differs. Re-run with --raw and")
        log("  inspect the .hex dump.")
    return s


# ==========================================================================

def main() -> int:
    ap = argparse.ArgumentParser(description="MT11 data acquisition and logger")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--port", type=int, default=SDK_PORT)
    ap.add_argument("--tcp", action="store_true")
    ap.add_argument("--duration", type=float, default=60.0,
                    help="seconds, or 0 to run until Ctrl+C")
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--outdir", default="mt11_logs")
    ap.add_argument("--raw", action="store_true", help="dump every frame")
    ap.add_argument("--no-probe", action="store_true", help="skip capability probe")
    ap.add_argument("--sweep", action="store_true",
                    help="probe undocumented IDs -- BENCH ONLY, may move the gimbal")
    a = ap.parse_args()

    os.makedirs(a.outdir, exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(a.outdir, f"mt11_{stamp}")
    log = Tee(base + ".log")
    log(f"MT11 session {stamp}  ({dt.datetime.now().astimezone().isoformat(timespec='seconds')})")

    if a.sweep:
        log("")
        log("  !! SWEEP ENABLED -- undocumented IDs will be sent, some of which")
        log("  !! may move the gimbal or change camera state. 5 s to abort.")
        try:
            time.sleep(5)
        except KeyboardInterrupt:
            log("  aborted")
            log.close()
            return 1

    conn = check_connection(log, a.ip, a.port)
    conn["transport"] = "TCP" if a.tcp else "UDP"

    pod = Pod(a.ip, a.port, a.tcp)
    try:
        pod.open()
    except OSError as exc:
        log(f"\n  Could not open control socket: {exc}")
        log.close()
        return 2

    raw_fh = open(base + ".hex", "w", encoding="utf-8") if a.raw else None
    if raw_fh:
        raw_fh.write("# t_rel   cmd   payload\n")

    try:
        caps = {} if a.no_probe else probe(log, pod, a.sweep)
        stats = acquire(log, pod, base + ".csv", a.duration, a.rate, raw_fh)
    finally:
        if raw_fh:
            raw_fh.close()
        pod.close()

    with open(base + ".json", "w", encoding="utf-8") as fh:
        json.dump({"session": stamp, "connection": conn,
                   "capabilities": caps, "acquisition": stats}, fh, indent=2)

    rule(log, "FILES")
    for ext in (".log", ".csv", ".json") + ((".hex",) if raw_fh else ()):
        log(f"  {base}{ext}")
    log.close()
    return 0

print("pod_thread targeting", DEFAULT_IP)
if __name__ == "__main__":
    sys.exit(main())