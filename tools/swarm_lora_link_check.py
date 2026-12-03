#!/usr/bin/env python
"""Duplicate-system-ID check on a slow, lossy, bursty radio (LoRa).

Reproduces a real-hardware report (2026-12-02): three drones, each with its
OWN system ID (1, 2, 3), on one LoRa ground module (COM6, 115200). The link
carried about 3 messages a second in all. Within minutes drones 1 and 3 were
marked ID CONFLICT ("their packet counters interleave (13% backward jumps)")
and drone 2 by a single heartbeat claiming MAV_TYPE 74, and every command to
them was blocked.

Why: such a radio keeps short runs of packets with seconds of dropped output
between them, and sends runs back to back. Between two packets that reach the
GCS close together the drone's packet counter (0-255) may have moved on by
129-255, which modulo 256 reads as "backwards". The old test took that for
two senders. The new one compares the counter only between packets the
drone's own uptime clock puts < 0.5 s apart, and also looks for two uptime
clocks under one ID.

No SITL and no GUI: simulated flight controllers (pymavlink frames, real
packet counters and uptime clocks) are fed straight into SwarmEngine on a
simulated clock, so ten minutes of radio take a few seconds.

  1. LoRa model, three drones on their own IDs, 10 min: none flagged, and
     a few corrupt heartbeats (MAV_TYPE 74, sysid 2 and an unknown 9) neither
     block drone 2 nor create a phantom drone;
  2. the same three drones on a clean link and at 10 % random loss: none flagged;
  3. one drone restarts on the LoRa link: not flagged, restart reported;
  4. two flight controllers on ID 1, switched on 40 s apart:
       clean link -> flagged; LoRa link -> flagged (two uptime clocks), with
       no false RESTARTED warning first;
  5. two flight controllers on ID 1 switched on together (counters and clocks
     in step): clean and LoRa links -> flagged; 0.7 s apart -> flagged;
  6. a second flight controller with a different MAV_TYPE on the same ID,
     heartbeat after heartbeat -> flagged;
  7. (bench, 2026-12-03: "same packet numbers arrive with different contents")
     drones restarting every ~15 s, damaged repeats with valid checksums,
     repeats re-framed as MAVLink 1, link stalls with bursts: none flagged;
     two FCs switched on together on such a link: still flagged;
  8. on a slow LoRa link the GCS sends few stream requests (half-duplex radio:
     while the ground module transmits, it hears nothing).

    python tools/swarm_lora_link_check.py
"""
import collections
import heapq
import os
import random
import sys

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS"))

from pymavlink import mavutil                                   # noqa: E402

import swarm_engine                                             # noqa: E402

MAV = mavutil.mavlink
RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}", flush=True)


# ------------------------------------------------------------ simulated clock
class Clock:
    """Stands in for the time module inside swarm_engine."""
    def __init__(self):
        self.now = 1_000_000.0

    def time(self):
        return self.now

    def monotonic(self):
        return self.now

    def sleep(self, s):
        self.now += s


class _Sink:
    def __init__(self):
        self.data = b""

    def write(self, b):
        self.data += bytes(b)


class _AnyMav:
    """The GCS side of a fake link: every send is counted and dropped."""
    def __init__(self, clock):
        self.clock = clock
        self.sent = []                      # (time, method name)

    def __getattr__(self, name):
        def send(*a, **k):
            self.sent.append((self.clock.now, name))
        return send


class FakeLink:
    def __init__(self, clock, lid=1):
        self.id = lid
        self.connection = "COM6"
        self.rate = 0.0
        self._mav = _AnyMav(clock)

    def send(self, fn):
        fn(self._mav)


# ------------------------------------------------------- simulated autopilot
# About what ArduCopter sends on a telemetry port: ~38 packets a second.
RATES = [("HEARTBEAT", 1), ("ATTITUDE", 10), ("GLOBAL_POSITION_INT", 4), ("VFR_HUD", 4),
         ("SYS_STATUS", 2), ("GPS_RAW_INT", 2), ("RC_CHANNELS", 4), ("SERVO_OUTPUT_RAW", 4),
         ("EKF_STATUS_REPORT", 1), ("EXTENDED_SYS_STATE", 1), ("SYSTEM_TIME", 1),
         ("SCALED_PRESSURE", 4)]


class FC:
    def __init__(self, sysid, boot_at, seed, mav_type=MAV.MAV_TYPE_QUADROTOR, comp=1):
        self.sink = _Sink()
        self.mav = MAV.MAVLink(self.sink, srcSystem=sysid, srcComponent=comp)
        self.boot_at = boot_at
        self.type = mav_type
        self.rng = random.Random(seed)
        self.phase = {n: self.rng.random() / r for n, r in RATES}
        self.off_from = None            # (t_off, t_on): powered down in between

    def ms(self, t):
        return int((t - self.boot_at) * 1000) & 0xFFFFFFFF

    def encode(self, name, t):
        m, ms, r = self.mav, self.ms(t), self.rng
        if name == "HEARTBEAT":
            return m.heartbeat_encode(self.type, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, 81, 0, 3)
        if name == "ATTITUDE":
            return m.attitude_encode(ms, r.uniform(-.1, .1), r.uniform(-.1, .1), r.uniform(-3, 3), 0, 0, 0)
        if name == "GLOBAL_POSITION_INT":
            return m.global_position_int_encode(ms, 336750000, 729500000, 520000, r.randint(-500, 500),
                                                0, 0, 0, 9000)
        if name == "VFR_HUD":
            return m.vfr_hud_encode(0, 0, 90, 0, r.uniform(-1, 1), 0)
        if name == "SYS_STATUS":
            return m.sys_status_encode(0, 0, 0, 500, 16000 + r.randint(0, 99), 120, 80, 0, 0, 0, 0, 0, 0)
        if name == "GPS_RAW_INT":
            return m.gps_raw_int_encode(int(t * 1e6), 3, 336750000, 729500000, 520000, 80, 100, 0, 0, 14)
        if name == "RC_CHANNELS":
            return m.rc_channels_encode(ms, 16, *([1500] * 18), 255)
        if name == "SERVO_OUTPUT_RAW":
            return m.servo_output_raw_encode(int(ms * 1000) & 0xFFFFFFFF, 0, *([1000] * 8))
        if name == "EKF_STATUS_REPORT":
            return m.ekf_status_report_encode(0x1F, .1, .1, .1, .1, 0)
        if name == "EXTENDED_SYS_STATE":
            return m.extended_sys_state_encode(0, 1)
        if name == "SYSTEM_TIME":
            return m.system_time_encode(int(t * 1e6), ms)
        if name == "SCALED_PRESSURE":
            return m.scaled_pressure_encode(ms, 1013 + r.random(), 0, 2500)
        raise KeyError(name)

    def frames(self, t0, t1):
        """(send time, frame bytes) for everything sent in [t0, t1)."""
        out = []
        for name, rate in RATES:
            k = int((t0 - self.boot_at - self.phase[name]) * rate)
            while True:
                t = self.boot_at + self.phase[name] + k / rate
                k += 1
                if t < t0:
                    continue
                if t >= t1:
                    break
                if t < self.boot_at:
                    continue
                out.append((t, name))
        out.sort()
        res = []
        for t, name in out:
            self.sink.data = b""
            self.mav.send(self.encode(name, t))
            res.append((t, self.sink.data))
        return res

    def restart(self, at):
        """Power-cycle: a new boot (uptime and packet counter from zero)."""
        self.boot_at = at
        self.mav.seq = 0


def frame(sysid, comp, encode):
    """One stand-alone frame, e.g. a corrupt heartbeat that passed the CRC."""
    s = _Sink()
    mav = MAV.MAVLink(s, srcSystem=sysid, srcComponent=comp)
    mav.seq = random.Random(sysid).randint(0, 255)
    mav.send(encode(mav))
    return s.data


# -------------------------------------------------------------- radio models
class Clean:
    def __init__(self, loss=0.0, seed=1):
        self.loss, self.rng = loss, random.Random(seed)

    def process(self, frames):
        return [(t + 0.01, d) for t, _, d in frames if self.rng.random() >= self.loss]


class LoRa:
    """Transparent LoRa modules, one per drone, one channel shared by all.

    Each air module takes the flight controller's serial output into a small
    buffer (BUF bytes) and drops what does not fit. When it gets the channel
    it sends what it holds as sub-packets of up to SUB bytes, a few back to
    back, at AIR_BPS bytes a second of air time; then another module takes
    its turn. The buffer is therefore a string of short runs of consecutive
    packets with seconds of dropped output between them - and two runs sent
    back to back reach the GCS a fraction of a second apart while the drone's
    packet counter moved on by ~100-250 between them. Some sub-packets are
    lost on the air. About 3 messages a second reach the GCS from three
    drones, as on the bench."""

    def __init__(self, seed=2, air_bps=120, buf=512, sub=58, max_burst=6, loss=0.05):
        self.rng = random.Random(seed)
        self.air_bps, self.buf, self.sub = air_bps, buf, sub
        self.max_burst, self.loss = max_burst, loss

    def process(self, frames):
        rng, out = self.rng, []
        bufs = collections.defaultdict(collections.deque)
        used = collections.defaultdict(int)
        k = 0

        def admit(upto):
            nonlocal k
            while k < len(frames) and frames[k][0] <= upto:
                _, i, d = frames[k]
                k += 1
                if used[i] + len(d) <= self.buf:
                    bufs[i].append(d)
                    used[i] += len(d)

        t = frames[0][0] if frames else 0.0
        while k < len(frames) or any(bufs.values()):
            admit(t)
            ready = [i for i in bufs if bufs[i]]
            if not ready:
                t = frames[k][0]
                continue
            i = rng.choice(ready)
            for _ in range(rng.randint(1, self.max_burst)):
                chunk, size = [], 0
                while bufs[i] and size + len(bufs[i][0]) <= self.sub:
                    d = bufs[i].popleft()
                    used[i] -= len(d)
                    chunk.append(d)
                    size += len(d)
                if not chunk:
                    if bufs[i]:                     # a frame bigger than a sub-packet
                        d = bufs[i].popleft()
                        used[i] -= len(d)
                        chunk, size = [d], len(d)
                    else:
                        break
                t += (size + 12) / self.air_bps
                admit(t)
                if rng.random() >= self.loss:
                    out.extend((t, d) for d in chunk)
            t += rng.uniform(0.05, 0.3)             # listen-before-talk gap
        return out


class Damaging:
    """Wraps a radio. Now and then a frame also arrives a second time a
    little later with a few payload bytes changed and a fresh, valid
    checksum: what a bridge that rebuilds MAVLink frames does with a packet
    damaged on the air (seen as 'type 74' heartbeats on the bench). The
    drone's uptime bytes are left as they were."""

    def __init__(self, inner, p=0.05, seed=12):
        self.inner, self.p, self.rng = inner, p, random.Random(seed)

    def damage(self, data):
        b = bytearray(data)
        if len(b) < 14 or b[0] != 0xFD:
            return None
        n = b[1]
        if n <= 5:
            return None
        i = 10 + self.rng.randint(4, n - 1)              # not the first 4 (uptime) bytes
        b[i] ^= 1 << self.rng.randint(0, 7)
        msgid = b[7] | b[8] << 8 | b[9] << 16
        crc = mavutil.x25crc(bytes(b[1:10 + n]))
        crc.accumulate(bytes([MAV.mavlink_map[msgid].crc_extra]))
        b[10 + n:12 + n] = crc.crc.to_bytes(2, "little")
        return bytes(b)

    def process(self, frames):
        out = self.inner.process(frames)
        extra = []
        for t, d in out:
            if self.rng.random() < self.p:
                bad = self.damage(d)
                if bad is not None:
                    extra.append((t + self.rng.uniform(0.05, 2.0), bad))
        return sorted(out + extra, key=lambda x: x[0])


class Reframing:
    """Wraps a radio. Some frames also arrive again as MAVLink 1 with the
    same packet number and contents: a repeat, framed differently."""

    def __init__(self, inner, p=0.1, seed=13):
        self.inner, self.p, self.rng = inner, p, random.Random(seed)
        self.rx = MAV.MAVLink(None)

    def process(self, frames):
        out = self.inner.process(frames)
        extra = []
        for t, d in out:
            if self.rng.random() >= self.p:
                continue
            msgs = self.rx.parse_buffer(d) or []
            if not msgs:
                continue
            m = msgs[0]
            sink = _Sink()
            mav = MAV.MAVLink(sink, srcSystem=m.get_srcSystem(), srcComponent=m.get_srcComponent())
            mav.seq = m.get_seq()
            mav.send(m, force_mavlink1=True)
            extra.append((t + 0.3, sink.data))
        return sorted(out + extra, key=lambda x: x[0])


class Reordering:
    """Wraps a radio. Now and then two neighbouring frames swap places."""

    def __init__(self, inner, p=0.03, seed=14):
        self.inner, self.p, self.rng = inner, p, random.Random(seed)

    def process(self, frames):
        out = self.inner.process(frames)
        for k in range(len(out) - 1):
            if self.rng.random() < self.p:
                (t1, d1), (t2, d2) = out[k], out[k + 1]
                out[k], out[k + 1] = (t1, d2), (t2, d1)
        return out


class Stalling:
    """Wraps a radio. Every `every` s the ground module holds everything for
    `hold` s, then lets it all out at once (all drones LINK LOST together,
    as on the bench on 2026-12-03)."""

    def __init__(self, inner, every=13.0, hold=6.0):
        self.inner, self.every, self.hold = inner, every, hold

    def process(self, frames):
        out = []
        for t, d in self.inner.process(frames):
            ph = t % self.every
            out.append((t - ph + self.hold if ph < self.hold else t, d))
        return sorted(out, key=lambda x: x[0])


# ------------------------------------------------------------------ runner
def run(fcs, radio, seconds, extra=(), events=()):
    """Feed `seconds` of the flight controllers' output through the radio
    into a fresh SwarmEngine. extra: (time, frame bytes) injected as is.
    events: (time, callable(clock)) run at that simulated time."""
    clock = Clock()
    real_time = swarm_engine.time
    swarm_engine.time = clock
    try:
        eng = swarm_engine.SwarmEngine()
        link = FakeLink(clock)
        eng.links[link.id] = link
        rx = MAV.MAVLink(None)
        rx.robust_parsing = True
        heap, n, sent = [], 0, []
        t0 = clock.now
        evs = sorted((t0 + t, i, f) for i, (t, f) in enumerate(events))
        step = 1.0
        t = t0
        while t < t0 + seconds:
            while evs and evs[0][0] <= t:
                evs.pop(0)[2](t)
            for i, fc in enumerate(fcs):
                if fc.off_from and fc.off_from[0] <= t < fc.off_from[1]:
                    continue
                sent.extend((ts, i, data) for ts, data in fc.frames(t, t + step))
            t += step
        sent.sort(key=lambda x: x[0])
        for at, data in radio.process(sent):
            heapq.heappush(heap, (at, n, data))
            n += 1
        for ts, data in extra:
            heapq.heappush(heap, (t0 + ts, n, data))
            n += 1
        delivered = 0
        mark = (t0, 0)
        while heap:
            at, _, data = heapq.heappop(heap)
            if at > t0 + seconds:
                break
            clock.now = max(clock.now, at)
            if clock.now - mark[0] >= 2.0:          # like SwarmLink.rate
                link.rate = (delivered - mark[1]) / (clock.now - mark[0])
                mark = (clock.now, delivered)
            for msg in rx.parse_buffer(data) or []:
                delivered += 1
                eng._on_message(link, msg)
        flagged = {sid for sid, v in eng.vehicles.items() if v["conflict"]}
        why = [f"after {e['time'] - t0:.0f} s: {e['text']}" for e in eng.events
               if e["severity"] == "error" and "flight controller" in e["text"]
               and ("TWO" in e["text"] or "second" in e["text"])]
        return eng, flagged, why, delivered / seconds
    finally:
        swarm_engine.time = real_time


def three(boots=(0, 7, 13)):
    return [FC(i + 1, 1_000_000.0 - 600 + b, seed=i) for i, b in enumerate(boots)]


def main():
    # 1. LoRa, three drones on their own IDs (the bench of 2026-12-02)
    bad_hb = lambda mav: mav.heartbeat_encode(74, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, 81, 0, 3)  # noqa: E731
    extra = [(100, frame(2, 1, bad_hb)), (250, frame(2, 1, bad_hb)), (300, frame(9, 1, bad_hb))]
    eng, flagged, why, rate = run(three(), LoRa(), 600, extra=extra)
    check("LoRa model carries a few messages a second, like the bench", 1.5 <= rate <= 6,
          f"{rate:.1f} msg/s")
    check("LoRa, 3 drones on their own IDs, 10 min: no ID CONFLICT", not flagged,
          f"flagged {sorted(flagged)}: {why[:1]}")
    check("all three drones joined", sorted(eng.vehicles) == [1, 2, 3], sorted(eng.vehicles))
    check("corrupt heartbeats (MAV_TYPE 74) make no phantom drone", 9 not in eng.vehicles)
    for seed in (3, 4, 5):
        _, flagged, why, _ = run(three(), LoRa(seed=seed, air_bps=90), 600)
        check(f"LoRa (seed {seed}, slower air rate), 10 min: no ID CONFLICT", not flagged,
              f"flagged {sorted(flagged)}")

    # 2. clean and 10 % loss
    _, flagged, why, _ = run(three(), Clean(), 300)
    check("clean link, 3 drones, 5 min: no ID CONFLICT", not flagged, why[:1])
    _, flagged, why, _ = run(three(), Clean(loss=0.10), 300)
    check("10 % loss, 3 drones, 5 min: no ID CONFLICT", not flagged, why[:1])

    # 3. a restart on the LoRa link
    fcs = three()

    def power_cycle(t):
        fcs[2].off_from = (t, t + 12)
        fcs[2].restart(t + 12)
    eng, flagged, why, _ = run(fcs, LoRa(seed=6), 400, events=[(120, power_cycle)])
    check("LoRa, drone 3 restarts: no ID CONFLICT", not flagged, why[:1])
    restarts = [e["text"] for e in eng.events if "RESTARTED" in e["text"]]
    check("... and its restart is still reported", restarts and restarts[0].startswith("Drone 3"),
          restarts[:1])

    # 4. two FCs on ID 1, switched on 40 s apart
    def pair(gap, seed=0):
        return [FC(1, 1_000_000.0 - 600, seed=seed), FC(1, 1_000_000.0 - 600 + gap, seed=seed + 7)]
    eng, flagged, why, _ = run(pair(40), Clean(), 30)
    check("two FCs on ID 1 (40 s apart), clean link: flagged within 30 s", flagged == {1}, why[:1])
    eng, flagged, why, _ = run(pair(40), LoRa(seed=7), 240)
    check("two FCs on ID 1 (40 s apart), LoRa link: flagged within 4 min", flagged == {1},
          (why or ["-"])[0][:160])

    warned = [e["text"] for e in eng.events if "RESTARTED" in e["text"]]
    check("... without a false 'RESTARTED' warning on the way", not warned, warned[:1])

    # 5. switched on together: counters and clocks in step
    eng, flagged, why, _ = run(pair(0.0), Clean(), 30)
    check("two FCs on ID 1 switched on together, clean link: flagged within 30 s", flagged == {1},
          (why or ["-"])[0][:160])
    eng, flagged, why, _ = run(pair(0.0), LoRa(seed=8), 300)
    check("two FCs on ID 1 switched on together, LoRa link: flagged within 5 min", flagged == {1},
          (why or ["-"])[0][:160])
    eng, flagged, why, _ = run(pair(0.7), Clean(), 60)
    check("two FCs on ID 1 switched on 0.7 s apart, clean link: flagged within 60 s",
          flagged == {1}, (why or ["-"])[0][:160])

    # 6. a different airframe type on the same ID, heartbeat after heartbeat
    fcs = three()
    fcs.append(FC(2, 1_000_000.0 - 300, seed=11, mav_type=MAV.MAV_TYPE_HEXAROTOR))
    eng, flagged, why, _ = run(fcs, Clean(), 30)
    check("a second FC (hexarotor) on ID 2: flagged", 2 in flagged, (why or ["-"])[0][:160])

    # 7. (2026-12-03 bench) drones restarting, damaged / re-framed repeats,
    #    stalls: none of these is a second flight controller
    def restart_loop(fc, first, every, off):
        def cycle(t):
            fc.off_from = (t, t + off)
            fc.restart(t + off)
        return [(first + k * every, cycle) for k in range(int(600 / every))]
    for name, radio in (("clean", Clean()), ("LoRa", LoRa(seed=9))):
        fcs = three()
        evs = restart_loop(fcs[0], 20, 14, 3) + restart_loop(fcs[2], 25, 17, 4)
        _, flagged, why, _ = run(fcs, radio, 300, events=evs)
        check(f"{name}: drones 1 and 3 restarting every ~15 s: no ID CONFLICT", not flagged,
              (why or ["-"])[0][:200])
    for name, radio in (("clean", Clean()), ("LoRa", LoRa(seed=10))):
        _, flagged, why, _ = run(three(), Damaging(radio), 300)
        check(f"{name}: damaged repeats with valid checksums: no ID CONFLICT", not flagged,
              (why or ["-"])[0][:200])
    _, flagged, why, _ = run(three(), Reframing(Clean()), 120)
    check("repeats re-framed as MAVLink 1: no ID CONFLICT", not flagged, (why or ["-"])[0][:200])
    for name, radio in (("clean", Clean()), ("LoRa", LoRa(seed=11))):
        _, flagged, why, _ = run(three(), Stalling(Damaging(radio)), 300)
        check(f"{name}: link stalls 6 s in every 13 s, then bursts: no ID CONFLICT", not flagged,
              (why or ["-"])[0][:200])
    _, flagged, why, _ = run(three(), Reordering(Damaging(Clean())), 300)
    check("clean: 3 % of neighbouring frames swapped: no ID CONFLICT", not flagged,
          (why or ["-"])[0][:200])
    eng, flagged, why, _ = run(pair(0.0), Damaging(Clean()), 30)
    t_twin = float(why[0].split()[1]) if why else 99
    check("... and two FCs switched on together are still flagged on that link, within 5 s",
          flagged == {1} and t_twin <= 5, (why or ["-"])[0][:200])

    # 8. what the GCS sends on a slow half-duplex radio
    eng, _, _, rate = run(three(), LoRa(seed=2), 300)
    link = eng.links[1]
    reqs = [t for t, name in link._mav.sent if name == "command_long_send" and t > 1_000_000.0 + 60]
    per_min = len(reqs) / 4.0
    check("LoRa: stream requests after the first minute are few (<= 12 a minute for 3 drones)",
          per_min <= 12, f"{per_min:.0f} a minute")

    ok = sum(RESULTS)
    print(f"\n{ok}/{len(RESULTS)} passed")
    return 0 if ok == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
