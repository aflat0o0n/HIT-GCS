#!/usr/bin/env python
"""Keeping the drones apart, end to end, on three ArduCopter SITL drones
standing 3 m apart on the ground.

Two radio links, like a real mix: drone 1 alone on link A, drones 2 and 3
sharing link B (2 % of the MAVLink messages dropped each way). A referee
link per drone (SITL SERIAL1), never used by the GCS, records what each
drone really does - and every ADS-B traffic message that reached it.

  1. Connect; staggered RTL altitudes; the SPACING section is there.
  2. On-board avoidance: AVD_* / ADSB_TYPE written to every drone, read back.
  3. Take off 20 / 25 / 30 m: the drones stand 3 m apart, so it is STAGED,
     highest first (D3, D2, D1), each once the one before is 5 m up.
  4. ADS-B traffic: drone 1 hears drones 2 and 3; drones 2 and 3 (one
     shared link) hear drone 1 only - never themselves, never each other.
  5. Spread out, line, 15 m: each at its nearest station, its own height.
  6. Keep distance, a drone sent onto another (both holding): the higher
     ID gives way, the other is not moved, they never get close.
  7. A mission drone (D1, Auto) flies through a holding drone (D2): D2
     moves out of its track, D1 never stops.
  8. Two missions head-on (D1, D2, Auto, same height): D2 (higher ID)
     waits / moves aside, then resumes its mission; both finish.
  9. Keep distance OFF, traffic on: two drones head-on - the drones'
     own avoidance (AVOID_ADSB) separates them in height.
 10. RTL ALL: everyone lands at home.

    QT_QPA_PLATFORM=offscreen SITL=/path/to/arducopter PARM=/path/to/copter.parm \\
        python tools/swarm_spacing_flight.py
"""
import json
import math
import os
import random
import select
import shutil
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_spacing_flight"))
shutil.rmtree(WORK, ignore_errors=True)
os.makedirs(WORK)
os.environ["GCS_LOG_DIR"] = os.path.join(WORK, "flight_logs")
os.environ["OUT_DIR"] = os.path.join(WORK, "_plan_check_unused")
sys.path.insert(0, HERE)

import swarm_plan_check as spc                                  # noqa: E402
from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402
from swarm_ack_check import frames                              # noqa: E402

import swarm_spacing as sg                                      # noqa: E402

g = spc.g
LOC, DRONES = spc.LOC, spc.DRONES
GROUND_GAP = 3.0
spc.HOMES.update({s: LOC.ll((s - 1) * GROUND_GAP, 0.0) for s in DRONES})
SHOTS = os.path.join(WORK, "shots")
os.makedirs(SHOTS)
LOSS = float(os.environ.get("LOSS", "0.02"))
pump, wait_for, check, phase, now = spc.pump, spc.wait_for, spc.check, spc.phase, spc.now


class Link(threading.Thread):
    """One radio link: these drones on one UDP stream, LOSS dropped each way."""
    daemon = True

    def __init__(self, tcp_ports, udp_port, seed):
        super().__init__()
        self.rng = random.Random(seed)
        self.tcp, self.buf = [], {}
        for p in tcp_ports:
            s = socket.create_connection(("127.0.0.1", p), timeout=10)
            s.setblocking(False)
            self.tcp.append(s)
            self.buf[s] = b""
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.udp.setblocking(False)
        self.gcs = ("127.0.0.1", udp_port)

    def _keep(self, fs):
        return b"".join(f for f in fs if self.rng.random() >= LOSS)

    def run(self):
        while True:
            r, _, _ = select.select(self.tcp + [self.udp], [], [], 0.5)
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        fs, _ = frames(data)
                        for t in self.tcp:
                            out = self._keep(fs)
                            if out:
                                t.sendall(out)
                    else:
                        data = s.recv(65535)
                        if not data:
                            continue
                        fs, self.buf[s] = frames(self.buf[s] + data)
                        out = self._keep(fs)
                        if out:
                            self.udp.sendto(out, self.gcs)
                except (BlockingIOError, ConnectionRefusedError):
                    pass


class Ref(threading.Thread):
    """SITL SERIAL1: mode, armed, position, texts, and the ADS-B traffic
    the drone holds (its own traffic list, asked for at 2 Hz: ArduPilot
    does not pass ADS-B traffic on to its other links)."""
    daemon = True

    def __init__(self, sid, port):
        super().__init__()
        self.sid, self.port = sid, port
        self.s = {"mode": None, "armed": None, "alt": None, "lat": None, "lon": None}
        self.modes, self.texts, self.reached = [], [], []
        self.icao = {}                       # ICAO -> count heard from the GCS (254)
        self.lock = threading.Lock()

    def run(self):
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.port}", source_system=200)
        m.wait_heartbeat(timeout=60)
        m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 10, 1)
        hb = [0.0]
        while True:
            if time.time() - hb[0] > 1.0:
                # The drone's OWN traffic list (ADSB_VEHICLE sent by the drone
                # itself), twice a second: what really reached it.
                hb[0] = time.time()
                m.mav.heartbeat_send(18, 8, 0, 0, 0)
                m.mav.command_long_send(self.sid, 1, 511, 0, 246, 500000, 0, 0, 0, 0, 0)
            x = m.recv_match(blocking=True, timeout=0.2)
            if x is None:
                continue
            t = x.get_type()
            if t == "HEARTBEAT" and x.get_srcComponent() == 1 and x.type != 6 and x.get_srcSystem() == self.sid:
                mode, armed = m.flightmode, bool(x.base_mode & 128)
                if mode != self.s["mode"]:
                    self.modes.append((now(), mode))
                self.s["mode"], self.s["armed"] = mode, armed
            elif t == "GLOBAL_POSITION_INT" and x.get_srcSystem() == self.sid:
                self.s.update(alt=x.relative_alt / 1000.0, lat=x.lat / 1e7, lon=x.lon / 1e7)
            elif t == "ADSB_VEHICLE" and x.get_srcSystem() in (254, self.sid):
                with self.lock:
                    self.icao[x.ICAO_address] = self.icao.get(x.ICAO_address, 0) + 1
            elif t == "MISSION_ITEM_REACHED":
                if not self.reached or self.reached[-1][1] != x.seq:
                    self.reached.append((now(), x.seq))
            elif t == "STATUSTEXT":
                self.texts.append((now(), x.text))


def en(r):
    return LOC.en(r.s["lat"], r.s["lon"])


def main():
    for i, sid in enumerate(DRONES):
        spc.start_sitl(i, sid)
    time.sleep(7)
    ref = {sid: Ref(sid, 5761 + 10 * i) for i, sid in enumerate(DRONES)}
    for r in ref.values():
        r.start()
    app = QApplication(sys.argv)                                # noqa: F841
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    QMessageBox.warning = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    QMessageBox.exec = lambda box: 0
    win = g.GroundControlStation()
    win.resize(1600, 940)
    win.show()
    pump(2)
    win._switch_tab(4)
    sw = win._swarm_window
    sw.resize(1600, 940)
    pump(2)
    eng = sw.thread.engine
    shots = []

    def shot(name, caption):
        sw.map_view.page().runJavaScript("window.swarm && swarm.fit();")
        pump(1.5)
        p = os.path.join(SHOTS, f"{len(shots) + 1:02d}_{name}.png")
        sw.grab().save(p)
        shots.append({"file": os.path.basename(p), "caption": caption, "t": now()})

    def V(s):
        return sw._vehicle(s) or {}

    def log():
        return sw.log.toPlainText()

    def gap(a, b):
        ea, na = en(ref[a])
        eb, nb = en(ref[b])
        return math.hypot(ea - eb, na - nb), abs(ref[a].s["alt"] - ref[b].s["alt"])

    def watch_pairs(cond, t, pairs, min_v=3.0):
        """Wait for cond, recording each pair's closest horizontal gap while
        within min_v in height, and closest 3-D gap."""
        close = {p: (1e9, 1e9) for p in pairs}
        end = time.time() + t
        ok = False
        while time.time() < end:
            for p in pairs:
                dh, dv = gap(*p)
                h, d3 = close[p]
                close[p] = (min(h, dh if dv < min_v else 1e9), min(d3, math.hypot(dh, dv)))
            if cond():
                ok = True
                break
            pump(0.25)
        return ok, {f"D{a}-D{b}": (round(h, 1) if h < 1e8 else None, round(d3, 1))
                    for (a, b), (h, d3) in close.items()}

    def goto_en(s, e, n, alt):
        lat, lon = LOC.ll(e, n)
        return eng.goto(s, lat, lon, alt)

    def at(s, e, n, alt, tol=2.0):
        ee, nn = en(ref[s])
        return math.hypot(ee - e, nn - n) < tol and abs(ref[s].s["alt"] - alt) < 1.5

    def kd_events(t0):
        return [l for l in log().splitlines() if "Keep distance" in l and l not in t0]

    # 1 -----------------------------------------------------------------
    phase("1. Connect: drone 1 alone on link A, drones 2 and 3 share link B")
    la = Link([5762], 14595, 3)
    lb = Link([5772, 5782], 14596, 4)
    la.start()
    lb.start()
    sw.add_link("udpin:0.0.0.0:14595")
    pump(1)
    sw.add_link("udpin:0.0.0.0:14596")
    ok = wait_for(lambda: sorted(v["sysid"] for v in sw.snap["vehicles"]) == [1, 2, 3], 90)
    check("1. three drones, on two links", ok, {v["sysid"]: v["link_id"] for v in sw.snap["vehicles"]})
    ok = wait_for(lambda: all(V(s).get("ekf_ok") and (V(s).get("gps_fix") or 0) >= 3 and V(s).get("home")
                              for s in DRONES), 120)
    check("1. GPS, EKF and home on all three", ok)
    d, a, b = sg.closest_ground_pair([V(s) for s in DRONES])
    check("1. the drones stand close together on the ground", d is not None and d < 4.0,
          f"D{a}-D{b} {d:.1f} m" if d else None)
    sw.rtl_base.setValue(30)
    sw.rtl_step.setValue(5)
    sw.write_rtl_altitudes()
    wait_for(lambda: sum(1 for l in log().splitlines() if "RTL altitude" in l and "accepted" in l) >= 3, 60)
    check("1. the SPACING section is in the Swarm window",
          sw.keep_dist.isChecked() and sw.send_traffic.isChecked() and sw.spread_spacing.value() == 15
          and sw.spread_pattern.count() == 2)
    for name, val in (("WP_SPD", 5.0), ("WPNAV_SPEED", 500.0)):
        for s in DRONES:
            eng.param_set(s, name, val, tries=1)
    # 2 -----------------------------------------------------------------
    phase("2. On-board avoidance")
    sw.apply_avoidance()
    ok = wait_for(lambda: sum(1 for l in log().splitlines() if "on-board avoidance on" in l) >= 3, 90)
    back = {s: {n: eng.param_get(s, n) for n, _ in sg.AVOIDANCE_PARAMS} for s in DRONES}
    want = dict(sg.AVOIDANCE_PARAMS)
    okp = all(back[s][n] is not None and abs(back[s][n] - want[n]) < 1e-3 for s in DRONES for n in want)
    check("2. On-board avoidance: every AVD_* / ADSB_TYPE value read back from every drone", ok and okp,
          {s: {n: v for n, v in back[s].items() if v is None or abs(v - want[n]) > 1e-3} for s in DRONES})
    # 3 -----------------------------------------------------------------
    phase("3. Staged take-off")
    sw._select_all(True)
    pump(0.5)
    sw.group("guided")
    wait_for(lambda: all(ref[s].s["mode"] == "GUIDED" for s in DRONES), 15)
    armed = False
    for _ in range(10):
        sw.group("arm")
        if wait_for(lambda: all(ref[s].s["armed"] for s in DRONES), 6):
            armed = True
            break
        pump(3)
    check("3. armed", armed)
    wait_for(lambda: all(V(s).get("armed") for s in DRONES), 10)
    sw.group("takeoff")
    first, others_at = {}, {}
    end = time.time() + 120
    while time.time() < end:
        for s in DRONES:
            if s not in first and (ref[s].s["alt"] or 0) > 0.5:
                first[s] = time.time()
                others_at[s] = {o: round(ref[o].s["alt"] or 0, 1) for o in DRONES if o != s}
        if all((ref[s].s["alt"] or 0) > 17 + 5 * (s - 1) for s in DRONES):
            break
        pump(0.2)
    order = sorted(first, key=first.get)
    check("3. the GCS chose a STAGED take-off (drones closer than 8 m on the ground)",
          "Staged take-off" in log() and "highest first" in log())
    check("3. order: highest first - D3 (30 m), D2 (25 m), D1 (20 m)", order == [3, 2, 1], order)
    okc = all(others_at[s][p] >= 4.0 for s, p in ((2, 3), (1, 2)) if s in others_at)
    check("3. each drone left the ground only once the one before was ~5 m up", okc and len(first) == 3,
          {f"D{s} lifted off with": others_at.get(s) for s in (2, 1)})
    check("3. all three at 20 / 25 / 30 m", all((ref[s].s["alt"] or 0) > 17 + 5 * (s - 1) for s in DRONES),
          {s: round(ref[s].s["alt"] or 0, 1) for s in DRONES})
    re_armed = [l for l in log().splitlines() if "disarmed itself while waiting" in l]
    check("3. a drone that disarmed itself while waiting its turn was armed again (or none did)",
          all(ref[s].s["armed"] for s in DRONES), re_armed[:2])
    pump(3)
    shot("staged", "Staged take-off done: three drones that stood 3 m apart, at 20 / 25 / 30 m.")
    # 4 -----------------------------------------------------------------
    phase("4. ADS-B traffic for the drones' own avoidance")
    for r in ref.values():
        with r.lock:
            r.icao.clear()
    pump(8)
    heard = {s: {k - sg.ICAO_BASE: n for k, n in ref[s].icao.items()} for s in DRONES}
    check("4. drone 1 (alone on link A) hears drones 2 and 3", set(heard[1]) == {2, 3}, heard[1])
    check("4. drones 2 and 3 (one shared link) hear drone 1 only - never themselves or each other",
          set(heard[2]) == {1} and set(heard[3]) == {1}, {2: heard[2], 3: heard[3]})
    check("4. the GCS is sending traffic", eng.spacing_status()["traffic_sent"] > 20,
          eng.spacing_status()["traffic_sent"])
    check("4. the log says drones 2 and 3 cannot be told about each other",
          "drones 2, 3 share link" in log(), [l for l in log().splitlines() if "share link" in l][:1])
    # 5 -----------------------------------------------------------------
    phase("5. Spread out: line, 15 m")
    sw.spread_pattern.setCurrentIndex(sw.spread_pattern.findData("line"))
    sw.spread_spacing.setValue(15)
    vs = [V(s) for s in DRONES]
    plan = sg.spread_plan(vs, 15, "line")
    sw.spread_out()
    ok = wait_for(lambda: all(at(s, *LOC.en(*plan[s]), 20 + 5 * (s - 1), 1.0) for s in DRONES), 60)
    pump(2)
    gaps = {f"D{a}-D{b}": round(gap(a, b)[0], 1) for a, b in ((1, 2), (2, 3), (1, 3))}
    check("5. each drone at its station, at its own height", ok,
          {s: (tuple(round(x, 1) for x in en(ref[s])), round(ref[s].s["alt"], 1)) for s in DRONES})
    check("5. neighbours 15 m apart in a line (14-16 m), ends 30 m", 14 <= gaps["D1-D2"] <= 16
          and 14 <= gaps["D2-D3"] <= 16 and 28 <= gaps["D1-D3"] <= 32, gaps)
    pump(2)
    shot("spread", "Spread out: a line, 15 m between neighbours, each at its own height.")
    # Isolate the GCS guard from the drones' own avoidance for 6-8.
    sw.send_traffic.setChecked(False)
    pump(8)
    # 6 -----------------------------------------------------------------
    phase("6. Keep distance: a drone sent onto another")
    t0 = set(log().splitlines())
    p1 = en(ref[1])
    goto_en(2, p1[0], p1[1], 20)                    # the operator's mistake: D2 onto D1, same height
    ok, close = watch_pairs(lambda: bool([l for l in kd_events(t0) if "drone 2 MOVES" in l]) and
                            gap(1, 2)[0] > 15, 40, [(1, 2)])
    pump(4)
    d1_moved = math.hypot(en(ref[1])[0] - p1[0], en(ref[1])[1] - p1[1])
    ev = kd_events(t0)
    check("6. the higher ID (D2) gave way and moved out of the way", ok and any("drone 2 MOVES" in l for l in ev),
          ev[:2])
    check("6. D1 (same priority, lower ID) was not moved", d1_moved < 2.0 and ref[1].s["mode"] == "GUIDED",
          f"{d1_moved:.1f} m, {ref[1].s['mode']}")
    check("6. they never came closer than 6 m (sideways, within 3 m in height)",
          close["D1-D2"][0] is None or close["D1-D2"][0] > 6.0, close)
    shot("crowd", "Keep distance: D2 sent onto D1 stops and moves aside; D1 stays.")
    # 7 -----------------------------------------------------------------
    phase("7. A mission flies through a holding drone")
    for s, (e, n, h) in {1: (-40, 0, 25), 2: (0, 0, 25), 3: (0, 40, 30)}.items():
        goto_en(s, e, n, h)
    ok = wait_for(lambda: at(1, -40, 0, 25, 3) and at(2, 0, 0, 25, 3) and at(3, 0, 40, 30, 3), 90)
    pump(4)
    check("7. set up: D1 40 m west of D2, same height (25 m); D3 out of the way", ok,
          {s: (tuple(round(x, 1) for x in en(ref[s])), round(ref[s].s["alt"], 1)) for s in DRONES})
    wps = [dict(zip(("lat", "lon"), LOC.ll(e, 0)), alt=25, command=16, frame=3) for e in (0.0, 45.0)]
    up = eng.mission_upload(1, wps)
    ref[1].reached.clear()
    t0 = set(log().splitlines())
    m0 = len(ref[1].modes)
    eng.action(1, "auto")
    ok, close = watch_pairs(lambda: any(q >= 2 for _, q in ref[1].reached), 60, [(1, 2)])
    ev = kd_events(t0)
    d1_modes = [m for _, m in ref[1].modes[m0:]]
    check("7. D1's mission finished, D1 in AUTO all the way (it did not have to stop)",
          up.get("accepted") and ok and d1_modes == ["AUTO"], d1_modes)
    check("7. D2 (holding) moved out of D1's track", any("drone 2 MOVES" in l for l in ev), ev[:2])
    check("7. they never came closer than 6 m (sideways, within 3 m in height)",
          close["D1-D2"][0] is None or close["D1-D2"][0] > 6.0, close)
    eng.action(1, "guided")
    shot("mission_through", "A mission (D1) flew through where D2 was holding: D2 stepped aside.")
    # 8 -----------------------------------------------------------------
    phase("8. Two missions head-on")
    # set up without crossing at one height: D2 climbs to 35 m first
    e2, n2 = en(ref[2])
    goto_en(2, e2, n2, 35)
    wait_for(lambda: abs(ref[2].s["alt"] - 35) < 1.0, 30)
    goto_en(1, -35, 0, 25)
    goto_en(2, 35, 0, 35)
    wait_for(lambda: at(1, -35, 0, 25, 3) and at(2, 35, 0, 35, 3), 90)
    goto_en(2, 35, 0, 25)
    ok = wait_for(lambda: at(1, -35, 0, 25, 3) and at(2, 35, 0, 25, 3), 60)
    pump(4)
    check("8. set up: D1 and D2 70 m apart, same height, facing each other", ok)
    up1 = eng.mission_upload(1, [dict(zip(("lat", "lon"), LOC.ll(e, 0)), alt=25, command=16, frame=3)
                                 for e in (0.0, 40.0)])
    up2 = eng.mission_upload(2, [dict(zip(("lat", "lon"), LOC.ll(e, 0)), alt=25, command=16, frame=3)
                                 for e in (0.0, -40.0)])
    for s in (1, 2):
        ref[s].reached.clear()
    t0 = set(log().splitlines())
    m0 = {s: len(ref[s].modes) for s in (1, 2)}
    eng.action(1, "auto")
    eng.action(2, "auto")
    ok, close = watch_pairs(lambda: all(any(q >= 2 for _, q in ref[s].reached) for s in (1, 2)), 120, [(1, 2)])
    ev = kd_events(t0)
    modes = {s: [m for _, m in ref[s].modes[m0[s]:]] for s in (1, 2)}
    check("8. both missions finished", up1.get("accepted") and up2.get("accepted") and ok,
          {s: sorted({q for _, q in ref[s].reached}) for s in (1, 2)})
    check("8. D1 (lower ID) kept flying its mission (AUTO all the way)", modes[1] == ["AUTO"], modes[1])
    check("8. D2 (higher ID) gave way - waited (BRAKE) and/or moved aside - then RESUMED its mission",
          modes[2][:1] == ["AUTO"] and modes[2][-1:] == ["AUTO"] and len(modes[2]) >= 3
          and any("resumed" in l for l in ev), (modes[2], [l for l in ev if "drone 2" in l][:3]))
    check("8. they never came closer than 6 m (sideways, within 3 m in height)",
          close["D1-D2"][0] is None or close["D1-D2"][0] > 6.0, close)
    shot("missions", "Two missions head-on: D2 gave way and resumed; both finished.")
    for s in (1, 2):
        eng.action(s, "guided")
    # 9 -----------------------------------------------------------------
    phase("9. Keep distance OFF: the drones' own avoidance")
    # D1 is now 40 m east and D2 40 m west, both at 25 m: fly them back
    # head-on, on missions (after avoiding, a drone returns to its mode:
    # AUTO carries on with the mission).
    sw.keep_dist.setChecked(False)
    sw.send_traffic.setChecked(True)
    pump(6)
    up1 = eng.mission_upload(1, [dict(zip(("lat", "lon"), LOC.ll(e, 0)), alt=25, command=16, frame=3)
                                 for e in (0.0, -40.0)])
    up2 = eng.mission_upload(2, [dict(zip(("lat", "lon"), LOC.ll(e, 0)), alt=25, command=16, frame=3)
                                 for e in (0.0, 40.0)])
    for s in (1, 2):
        ref[s].reached.clear()
    m0 = {s: len(ref[s].modes) for s in (1, 2)}
    t0 = set(log().splitlines())
    eng.action(1, "auto")
    eng.action(2, "auto")
    ok, close = watch_pairs(lambda: all(any(q >= 2 for _, q in ref[s].reached) for s in (1, 2)), 120,
                            [(1, 2)], min_v=2.0)
    modes = {s: [m for _, m in ref[s].modes[m0[s]:]] for s in (1, 2)}
    avoided = [s for s in (1, 2) if "AVOID_ADSB" in modes[s]]
    check("9. head-on with keep distance OFF: the drones' own avoidance took over (AVOID_ADSB)",
          up1.get("accepted") and up2.get("accepted") and avoided, modes)
    check("9. ... and separated them in height: never within 2 m in height while closer than 6 m sideways",
          close["D1-D2"][0] is None or close["D1-D2"][0] > 6.0, close)
    check("9. keep distance stayed out of it (off)", not kd_events(t0), kd_events(t0)[:2])
    check("9. after avoiding, both carried on and finished their missions", ok and all(m[-1:] == ["AUTO"]
                                                                                       for m in modes.values()),
          {s: sorted({q for _, q in ref[s].reached}) for s in (1, 2)})
    shot("avoid_adsb", "Keep distance off: the drones' own avoidance separated a head-on pair in height.")
    for s in (1, 2):
        eng.action(s, "guided")
    sw.keep_dist.setChecked(True)
    # 10 ----------------------------------------------------------------
    phase("10. RTL ALL")
    m0 = {s: len(ref[s].modes) for s in DRONES}
    sw.group("rtl", everyone=True)
    down = wait_for(lambda: all(ref[s].s["armed"] is False for s in DRONES), 300, 1)
    dist = {}
    for s in DRONES:
        e, n = en(ref[s])
        he, hn = LOC.en(*spc.HOMES[s])
        dist[s] = round(math.hypot(e - he, n - hn), 1)
    check("10. RTL ALL: everyone landed at home", down and all(x < 3 for x in dist.values()), dist)
    rtl_modes = {s: [m for _, m in ref[s].modes[m0[s]:]] for s in DRONES}
    check("10. landing at homes 3 m apart: no traffic near home, so no avoidance fighting the landing",
          all("AVOID_ADSB" not in m for m in rtl_modes.values()), rtl_modes)
    check("10. keep distance never commanded a returning drone",
          not [l for l in log().splitlines() if "Keep distance" in l and ("RTL" in l.split("Keep distance")[1][:60])
               and ("MOVES" in l or "WAITS" in l)])
    errs = [l for l in log().splitlines() if "internal error" in l]
    check("no internal error in keep distance / traffic", not errs, errs[:2])
    phase("end")
    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(log())
    with open(os.path.join(WORK, "results.json"), "w") as f:
        json.dump({"results": spc.RESULTS, "timeline": spc.TIMELINE, "shots": shots,
                   "modes": {s: ref[s].modes for s in DRONES},
                   "texts": {s: ref[s].texts for s in DRONES}}, f, indent=1, default=str)
    sw._force_close = True
    win.close()
    failed = [r for r in spc.RESULTS if not r["ok"]]
    print(f"\nspacing flight: {len(spc.RESULTS) - len(failed)}/{len(spc.RESULTS)} checks passed; "
          f"results in {WORK}", flush=True)
    return len(failed)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for p in spc.PROCS:
            p.terminate()
    os._exit(rc)
