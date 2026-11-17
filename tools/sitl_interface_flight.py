#!/usr/bin/env python
"""Fly a full test sortie on real ArduPilot SITL through the VTOL or the Copter
interface, and record what the GCS showed against what the vehicle did.

One run per airframe:

    VEHICLE=vtol    ArduPlane QuadPlane SITL  (--model quadplane)
    VEHICLE=copter  ArduCopter SITL           (--model quad)

Vehicle side (the GCS connects to SERIAL2 = TCP 5762, as with Mission
Planner's SITL; this script's observer takes SERIAL1 = TCP 5761):

    ./arduplane  --model quadplane --home 33.675,72.95,520,0 \\
        --defaults quadplane.parm --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2
    ./arducopter --model quad --home 33.675,72.95,520,0 \\
        --defaults copter.parm --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2

The sortie, every step through the GCS's own controls:

  1. Connect; automatic detection must open this airframe's interface.
  2. Preview lock: select the OTHER interface by hand, then try its mode
     buttons, Arm, and the worker queue directly. The observer must see no
     mode change and no arming. AUTO restores the interface.
  3. Plan screen: load a plan, Write it, Read it back, compare.
  4. Guided mode button, Arm (header button), Takeoff (Actions pane).
  5. Right-click Go-to to a point, flown in GUIDED.
  6. Hold: QLoiter (VTOL) / Loiter then Brake (Copter) from the panes.
  7. Auto mode button: fly the uploaded plan to its last waypoint.
  8. QRTL (VTOL) / RTL (Copter) action: return, land, disarm.

Ground truth comes from a second MAVLink link (TCP 5761) that the GCS never
uses. Results, screenshots and the full sample log go to $OUT_DIR.

    QT_QPA_PLATFORM=offscreen VEHICLE=copter python tools/sitl_interface_flight.py
"""
import json
import math
import os
import statistics
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
VEHICLE = os.environ.get("VEHICLE", "vtol")
assert VEHICLE in ("vtol", "copter"), VEHICLE
OTHER = "copter" if VEHICLE == "vtol" else "vtol"
OUT = os.path.abspath(os.environ.get("OUT_DIR", f"sitl_{VEHICLE}_flight"))
SHOTS = os.path.join(OUT, "shots")
os.makedirs(SHOTS, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")

from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

GCS_PORT = int(os.environ.get("GCS_PORT", "5762"))
OBSERVER = os.environ.get("OBSERVER", "tcp:127.0.0.1:5761")
HOME = (33.675, 72.95)
CFG = {
    "vtol": dict(
        plan=os.path.join(HERE, "plans", "taxila_circuit.json"),
        takeoff_alt=40.0, goto=(33.6774, 72.9530), goto_radius=90.0,
        wp_radius=90.0, guided="GUIDED", hold=["QLOITER"],
        auto="AUTO", home_action="QRTL",
        preview_modes=["GUIDED", "LAND", "STABILIZE"],
        expect_glyph="vtol"),
    "copter": dict(
        plan=os.path.join(HERE, "plans", "taxila_copter_box.json"),
        takeoff_alt=25.0, goto=(33.6762, 72.9514), goto_radius=6.0,
        wp_radius=6.0, guided="GUIDED", hold=["LOITER", "BRAKE"],
        auto="AUTO", home_action="RTL",
        preview_modes=["QLAND", "QHOVER", "QLOITER"],
        expect_glyph="copter"),
}[VEHICLE]

T0 = time.time()
CHECKS, TIMELINE, DIALOGS, SAMPLES, PHASES = [], [], [], [], []


def now():
    return round(time.time() - T0, 1)


def note(msg):
    TIMELINE.append({"t": now(), "msg": msg})
    print(f"[{now():6.1f}s] {msg}", flush=True)


def check(name, ok, detail=""):
    CHECKS.append({"t": now(), "name": name, "pass": bool(ok),
                   "detail": str(detail)})
    print(f"[{now():6.1f}s] [{'PASS' if ok else 'FAIL'}] {name}"
          f"{'  -- ' + str(detail) if detail else ''}", flush=True)
    return ok


def haversine(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin(math.radians(lat2 - lat1) / 2) ** 2 + math.cos(p1)
         * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 2 * r * math.asin(math.sqrt(min(1.0, a)))


class Observer(threading.Thread):
    """Ground truth from the vehicle, on a link the GCS never touches."""
    daemon = True

    def __init__(self):
        super().__init__()
        self.state = {"mode": None, "armed": None, "seq": None, "lat": None,
                      "lon": None, "alt": None, "vtol": None, "climb": None,
                      "throttle": None, "airspeed": None, "landed": None}
        self.events, self.track = [], []
        self.rc = None
        self.ready = threading.Event()
        self._stop = threading.Event()

    def ev(self, text):
        self.events.append({"t": now(), "event": text})

    def run(self):
        from pymavlink import mavutil
        m = mavutil.mavlink_connection(OBSERVER, source_system=200)
        m.wait_heartbeat(timeout=60)
        # Ask for the streams this observer needs on its own port.
        m.mav.request_data_stream_send(m.target_system, m.target_component,
                                       0, 5, 1)
        rc = m.recv_match(type="RC_CHANNELS", blocking=True, timeout=10)
        if rc is not None:
            self.rc = [getattr(rc, f"chan{i}_raw") for i in range(1, 9)]
        self.ready.set()
        self.ev("observer attached")
        while not self._stop.is_set():
            msg = m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            k = msg.get_type()
            st = self.state
            if k == "HEARTBEAT" and msg.get_srcComponent() == 1 \
                    and msg.type != 6:
                mode, armed = m.flightmode, bool(msg.base_mode & 128)
                if mode != st["mode"]:
                    self.ev(f"mode {mode}")
                    st["mode"] = mode
                if armed != st["armed"]:
                    self.ev("ARMED" if armed else "DISARMED")
                    st["armed"] = armed
            elif k == "MISSION_CURRENT" and msg.seq != st["seq"]:
                self.ev(f"mission seq {msg.seq}")
                st["seq"] = msg.seq
            elif k == "GLOBAL_POSITION_INT":
                st["lat"], st["lon"] = msg.lat / 1e7, msg.lon / 1e7
                st["alt"] = msg.relative_alt / 1000.0
                self.track.append([now(), st["lat"], st["lon"],
                                   round(st["alt"], 1)])
            elif k == "VFR_HUD":
                st["climb"], st["throttle"] = msg.climb, msg.throttle
                st["airspeed"] = msg.airspeed
            elif k == "EXTENDED_SYS_STATE":
                if msg.vtol_state != st["vtol"]:
                    self.ev(f"vtol_state {msg.vtol_state}")
                    st["vtol"] = msg.vtol_state
                st["landed"] = msg.landed_state
            elif k == "STATUSTEXT":
                self.ev(f"STATUSTEXT: {msg.text}")

    def stop(self):
        self._stop.set()


class Sticks(threading.Thread):
    """The pilot's RC transmitter, fed to SITL's RC input (UDP 5501).

    Loiter / QLoiter / AltHold / PosHold are pilot-assisted: the throttle
    stick commands climb rate, and SITL with no transmitter holds it at
    minimum - so those modes descend to the ground. A pilot flying them
    holds the stick at centre. Every channel is sent at the value SITL
    already had (read from RC_CHANNELS), so no mode switch moves; only the
    throttle changes, and only when the sortie says so."""
    daemon = True

    def __init__(self, pwm):
        super().__init__()
        self.pwm = list(pwm[:8])
        self._stop = threading.Event()

    def throttle(self, value, why=""):
        self.pwm[2] = int(value)
        note(f"RC throttle stick -> {value}{' (' + why + ')' if why else ''}")

    def run(self):
        import socket
        import struct
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        while not self._stop.is_set():
            sock.sendto(struct.pack("<8H", *self.pwm), ("127.0.0.1", 5501))
            time.sleep(0.05)

    def stop(self):
        self._stop.set()


def pump(seconds):
    loop = QEventLoop()
    QTimer.singleShot(int(seconds * 1000), loop.quit)
    loop.exec()


def wait_for(cond, timeout, step=0.5):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        pump(step)
    return bool(cond())


def main():
    with open(CFG["plan"]) as f:
        plan = json.load(f)
    obs = Observer()
    obs.start()
    if not obs.ready.wait(60):
        print("observer could not attach to SITL on", OBSERVER)
        return 99

    sticks = None
    if obs.rc and os.environ.get("RC_STICKS", "1") == "1":
        sticks = Sticks(obs.rc)
        sticks.start()
        note(f"RC transmitter attached: {obs.rc}")

    app = QApplication(sys.argv)

    # Confirmations: answer Yes the way an operator would, keep the text.
    def answer(kind):
        def _f(parent, title, text, *a, **k):
            DIALOGS.append({"t": now(), "kind": kind, "title": title,
                            "text": text})
            note(f"DIALOG [{title}] {' / '.join(text.splitlines())[:150]}")
            return QMessageBox.StandardButton.Yes
        return staticmethod(_f)
    for kind in ("question", "warning", "information"):
        setattr(QMessageBox, kind, answer(kind))

    win = g.GroundControlStation()
    win.resize(1600, 950)
    win.show()
    shot_n = [0]

    def shot(name):
        shot_n[0] += 1
        fn = f"{shot_n[0]:02d}_{name}.png"
        win.grab().save(os.path.join(SHOTS, fn))
        TIMELINE.append({"t": now(), "shot": fn})

    # ---- 1-second sampler: GCS display vs vehicle truth ----------------
    probe = ("(function(){var i=document.querySelector('.drone-rot img');"
             "return i?i.getAttribute('src'):null;})()")
    glyph = {"src": None}

    def sample():
        o = dict(obs.state)
        box = win.flight_boxes[win.selected_interface].value_labels
        SAMPLES.append({
            "t": now(), "phase": PHASES[-1]["name"] if PHASES else "",
            "gcs": {"alt": win.drone_alt, "lat": win.drone_lat,
                    "lon": win.drone_lon, "mode": win.current_mode_name,
                    "armed": win.armed, "iface": win.selected_interface,
                    "detected": win.detected_vehicle_type,
                    "mismatch": win.interface_mismatch(),
                    "strip": {k: v.text() for k, v in box.items()},
                    "hud_profile": win.horizon_widget.profile,
                    "map_glyph": glyph["src"]},
            "veh": o})
        if win.map_ready:
            win.map_view.page().runJavaScript(
                probe, lambda v: glyph.__setitem__("src", v))
    timer = QTimer()
    timer.timeout.connect(sample)
    timer.start(1000)

    def phase(name):
        if PHASES:
            PHASES[-1]["end"] = now()
        PHASES.append({"name": name, "start": now()})
        note(f"===== {name} =====")

    def vstate(k):
        return obs.state.get(k)

    # ---- 1. connect + automatic detection -------------------------------
    phase("connect")
    pump(3)
    win.conn_type_combo.setCurrentIndex(1)
    win.ip_edit.setText("127.0.0.1")
    win.port_edit.setText(str(GCS_PORT))
    win.toggle_connection()
    check("vehicle identified by the GCS",
          wait_for(lambda: win.detected_vehicle_type is not None, 40),
          f"detected={win.detected_vehicle_type} "
          f"family={win.detected_vehicle_family} id={win.detected_vehicle_id}")
    check(f"automatic mode opened the {VEHICLE.upper()} interface",
          win.selection_mode == "auto" and win.selected_interface == VEHICLE
          and not win.interface_mismatch(),
          f"mode={win.selection_mode} iface={win.selected_interface}")
    wait_for(lambda: win.drone_lat is not None, 30)
    pump(3)
    check("map icon is the connected airframe",
          wait_for(lambda: (glyph["src"] or "").endswith(
              CFG["expect_glyph"] + ".svg"), 10), glyph["src"])
    check("horizon drawn for this airframe",
          win.horizon_widget.profile == VEHICLE, win.horizon_widget.profile)
    shot("connected_auto_interface")

    # ---- 2. preview lock --------------------------------------------------
    phase("preview lock")
    mode0, armed0 = vstate("mode"), vstate("armed")
    win.vehicle_buttons[OTHER].click()
    pump(1)
    check(f"manual {OTHER.upper()} selection is a locked preview",
          win.selection_mode == "manual" and win.selected_interface == OTHER
          and win.interface_mismatch()
          and not win.interface_banner.isHidden()
          and not any(b.isEnabled() for bs in
                      win.mode_buttons_by_profile[OTHER].values() for b in bs)
          and not win.arm_btn.isEnabled(),
          win.interface_banner.text())
    shot(f"{OTHER}_preview_locked")
    other_modes = g.VEHICLE_PROFILES[OTHER]["modes"]
    tried = []
    for name in CFG["preview_modes"]:
        btn = win.mode_buttons_by_profile[OTHER].get(name, [None])[0]
        if btn is not None:
            btn.click()                         # disabled: no-op
        win.set_flight_mode(name, OTHER)        # as a stale signal would
        win.mav_thread.queue_set_mode(other_modes[name], interface=OTHER)
        tried.append(f"{name}={other_modes[name]}")
    win.send_arm()
    win.send_takeoff(OTHER)
    win.mav_thread.queue_arm(True, interface=OTHER)
    win.mav_thread.queue_takeoff(20, interface=OTHER)
    pump(6)
    check("no preview command changed the vehicle (observer)",
          vstate("mode") == mode0 and vstate("armed") == armed0,
          f"tried {', '.join(tried)}, Arm, Takeoff; vehicle mode "
          f"{mode0}->{vstate('mode')}, armed {armed0}->{vstate('armed')}")
    win.vehicle_auto_btn.click()
    pump(1)
    check("AUTO restores the matching interface",
          win.selection_mode == "auto" and win.selected_interface == VEHICLE
          and not win.interface_mismatch())

    # ---- 3. mission upload + read-back ---------------------------------
    phase("mission upload")
    win.open_mission_planner()
    pump(4)
    mp = win.mission_planner_window
    mp.file_path_edit.setText(CFG["plan"])
    mp.load_mission_file()
    pump(1)
    mp.write_mission()
    wait_for(lambda: any(w in mp.status_label.text().lower()
                         for w in ("successful", "rejected", "failed")), 30)
    pump(2)
    note(f"write: {mp.status_label.text()}")
    mp.waypoints = []
    mp.read_mission()
    wait_for(lambda: len(mp.waypoints) >= len(plan), 30)
    got = [w for w in mp.waypoints if g.waypoint_on_path(w)]
    match = len(got) == len(plan) and all(
        abs(a["lat"] - b["lat"]) < 1e-6 and abs(a["lon"] - b["lon"]) < 1e-6
        and abs(a["alt"] - b["alt"]) < 0.5 for a, b in zip(got, plan))
    check("mission written and read back identical", match,
          f"{len(got)}/{len(plan)} positioned items; {mp.status_label.text()}")
    shot("plan_readback")
    mp.hide()
    pump(1)

    # ---- 4. guided, arm, takeoff -----------------------------------------
    phase("arm + takeoff")
    def press_mode(name, profile=VEHICLE):
        btn = win.mode_buttons_by_profile[profile][name][0]
        check(f"'{btn.text().strip()}' button enabled", btn.isEnabled())
        btn.click()
        return wait_for(lambda: vstate("mode") == name, 15)
    check(f"{CFG['guided']} via mode button", press_mode(CFG["guided"]),
          vstate("mode"))
    armed = False
    for attempt in range(1, 25):
        win.arm_btn.click()
        if wait_for(lambda: vstate("armed") is True, 6):
            armed = True
            break
        note(f"arm attempt {attempt} not accepted yet (pre-arm still settling)")
        pump(4)
    check("armed from the header Arm button", armed,
          f"after {attempt} attempt(s)")
    shot("armed")
    tk_btn, tk_edit = win.takeoff_buttons[VEHICLE]
    tk_edit.setText(f"{CFG['takeoff_alt']:.0f}")
    tk_btn.click()
    t_to = time.time()
    climbed = wait_for(lambda: (vstate("alt") or 0) >= CFG["takeoff_alt"] * 0.92,
                       120)
    check(f"takeoff to {CFG['takeoff_alt']:.0f} m", climbed,
          f"alt {vstate('alt'):.1f} m after {time.time() - t_to:.0f} s")
    if sticks is not None:
        sticks.throttle(1500, "pilot centres the stick once airborne")
    if VEHICLE == "copter":
        strip = win.flight_boxes["copter"].value_labels
        check("copter strip shows VS and Throttle in flight",
              strip["VS"].text() != "--" and strip["Throttle"].text() != "--",
              f"VS={strip['VS'].text()} Throttle={strip['Throttle'].text()}")
    shot("takeoff_complete")

    # ---- 5. go-to --------------------------------------------------------
    phase("go-to")
    tlat, tlon = CFG["goto"]
    win._send_goto(tlat, tlon)
    t_g = time.time()
    arrived = wait_for(lambda: vstate("lat") is not None and haversine(
        vstate("lat"), vstate("lon"), tlat, tlon) <= CFG["goto_radius"], 180)
    d = haversine(vstate("lat"), vstate("lon"), tlat, tlon)
    check("right-click Go-to reached the point", arrived,
          f"{d:.0f} m from target after {time.time() - t_g:.0f} s, "
          f"mode {vstate('mode')}")
    pump(5 if VEHICLE == "copter" else 10)
    shot("goto_arrived")

    # ---- 6. hold modes ----------------------------------------------------
    phase("hold")
    for name in CFG["hold"]:
        p = win.mode_buttons_by_profile[VEHICLE][name][0]
        ok = press_mode(name)
        check(f"{name} engaged from the pane", ok, vstate("mode"))
        a0 = (vstate("lat"), vstate("lon"), vstate("alt"))
        pump(8)
        drift = haversine(a0[0], a0[1], vstate("lat"), vstate("lon"))
        note(f"{name}: drift {drift:.1f} m, alt {a0[2]:.1f}->{vstate('alt'):.1f}")
        check(f"{name} holds altitude (within 3 m over 8 s)",
              abs(vstate("alt") - a0[2]) <= 3.0,
              f"{a0[2]:.1f} -> {vstate('alt'):.1f} m, drift {drift:.1f} m")
        hl = "background-color: " + g.HIT_RED in p.styleSheet()
        check(f"{name} button lit as the active mode", hl)
    shot("hold")

    # ---- 7. auto mission ---------------------------------------------------
    phase("auto mission")
    check("AUTO engaged from the pane", press_mode(CFG["auto"]), vstate("mode"))
    reached, t_a = 0, time.time()
    while reached < len(plan) and time.time() - t_a < 600:
        wp = plan[reached]
        if vstate("lat") is not None and haversine(
                vstate("lat"), vstate("lon"), wp["lat"], wp["lon"]) \
                <= CFG["wp_radius"]:
            reached += 1
            note(f"waypoint {reached}/{len(plan)} reached "
                 f"(seq {vstate('seq')}, alt {vstate('alt'):.1f} m)")
            if reached in (1, len(plan)):
                shot(f"auto_wp{reached}")
        pump(0.5)
    check("AUTO mission flown to its last waypoint", reached == len(plan),
          f"{reached}/{len(plan)} in {time.time() - t_a:.0f} s")

    # ---- 8. return + land --------------------------------------------------
    phase("return + land")
    act = CFG["home_action"]
    btn = win.mode_buttons_by_profile[VEHICLE][act][0]
    if sticks is not None:
        sticks.throttle(1000, "pilot lowers the stick for the landing")
    check(f"{act} action button enabled", btn.isEnabled())
    btn.click()
    check(f"{act} engaged", wait_for(lambda: vstate("mode") == act, 15),
          vstate("mode"))
    pump(8)
    shot("returning")
    t_l = time.time()
    landed = wait_for(lambda: vstate("armed") is False, 420)
    dh = haversine(vstate("lat"), vstate("lon"), *HOME)
    check("landed and disarmed", landed,
          f"after {time.time() - t_l:.0f} s, {dh:.1f} m from home, "
          f"alt {vstate('alt'):.1f} m")
    check("landed near home",
          dh <= (5.0 if VEHICLE == "copter" else 25.0), f"{dh:.1f} m")
    pump(4)
    check("GCS shows DISARMED", win.armed is False, win.armed)
    shot("landed")
    phase("done")
    PHASES[-1]["end"] = now()

    # ---- telemetry fidelity --------------------------------------------
    alt_err, pos_err, mode_agree, n_mode = [], [], 0, 0
    for s in SAMPLES:
        gg, v = s["gcs"], s["veh"]
        if isinstance(gg["alt"], (int, float)) and v["alt"] is not None:
            alt_err.append(abs(gg["alt"] - v["alt"]))
        if gg["lat"] is not None and v["lat"] is not None:
            pos_err.append(haversine(gg["lat"], gg["lon"], v["lat"], v["lon"]))
        if gg["mode"] and v["mode"]:
            n_mode += 1
            mode_agree += gg["mode"] == v["mode"]
    fid = {
        "samples": len(SAMPLES),
        "alt_err_median_m": round(statistics.median(alt_err), 2) if alt_err else None,
        "alt_err_max_m": round(max(alt_err), 2) if alt_err else None,
        "pos_err_median_m": round(statistics.median(pos_err), 2) if pos_err else None,
        "pos_err_max_m": round(max(pos_err), 2) if pos_err else None,
        "mode_agreement_pct": round(100 * mode_agree / n_mode, 1) if n_mode else None,
        "max_alt_m": round(max((s["veh"]["alt"] or 0) for s in SAMPLES), 1),
    }
    check("GCS altitude tracks the vehicle (median < 1 m)",
          fid["alt_err_median_m"] is not None and fid["alt_err_median_m"] < 1.0,
          fid)
    check("GCS mode matches the vehicle in >= 95% of samples",
          (fid["mode_agreement_pct"] or 0) >= 95, fid["mode_agreement_pct"])

    timer.stop()
    obs.stop()
    if sticks is not None:
        sticks.stop()
    win.toggle_connection()
    pump(1)
    log = [list(r) for r in (list(getattr(win, "_pending_log", []))
                             + list(getattr(win, "_log_records", [])))]
    out = {"vehicle": VEHICLE, "plan": plan, "plan_path": CFG["plan"],
           "checks": CHECKS, "timeline": TIMELINE, "phases": PHASES,
           "dialogs": DIALOGS, "fidelity": fid, "samples": SAMPLES,
           "vehicle_events": obs.events, "vehicle_track": obs.track,
           "app_log": log}
    with open(os.path.join(OUT, "result.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    failed = [c for c in CHECKS if not c["pass"]]
    print(f"\n{VEHICLE}: {len(CHECKS) - len(failed)}/{len(CHECKS)} checks "
          f"passed; results in {OUT}", flush=True)
    win.close()
    return len(failed)


if __name__ == "__main__":
    sys.exit(main())
