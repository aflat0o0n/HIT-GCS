#!/usr/bin/env python
"""Functional test of the GCS's Copter interface on real ArduCopter SITL.

Where tools/sitl_interface_flight.py flies one sortie, this exercises every
Copter control and safeguard the GCS has, each checked against a second
MAVLink link (TCP 5761) that the GCS never uses:

  A. Link: detection, interface, map icon, every telemetry field against the
     vehicle; a forced link drop must reconnect and keep a manual selection.
  B. Interface lock: every VTOL mode, action, Takeoff and Arm from a VTOL
     preview must leave the copter untouched.
  C. Ground guards: Go-to while disarmed, Takeoff to 0 / 150 / "abc" m, and
     Disarm while disarmed must send nothing.
  D. Parameters: full read, a verified write and its restore; the ArduPlane
     Fail Safe page must refuse to write to a copter.
  E. Mission and home: Write, Read back, Clear on Vehicle, re-Write; Set Home
     to a new point and back.
  F. Arm / Disarm: arm from the header, then Disarm from the header on the
     ground.
  G. Every mode button in flight: Guided + Takeoff, AltHold, Loiter, PosHold,
     Stabilize, Brake, right-click Go-to, Auto (full mission), Smart RTL,
     Land (lands where it is), re-arm + Takeoff, RTL (lands at home).
  H. Telemetry fidelity across the whole run.

Vehicle side:

    ./arducopter -w --model quad --home 33.675,72.95,520,0 --defaults copter.parm \\
        --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2

    QT_QPA_PLATFORM=offscreen python tools/copter_function_test.py

Results (result.json), screenshots and the GCS log go to $OUT_DIR. The exit
status is the number of failed checks.
"""
import json
import math
import os
import socket
import statistics
import struct
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.abspath(os.environ.get("OUT_DIR", "copter_function_test"))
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
PLAN = os.path.join(HERE, "plans", "taxila_copter_box.json")
GOTO = (33.6762, 72.9514)
PARAM = ("WP_SPD", 12.0)        # waypoint speed, m/s (WPNAV_SPEED before 4.7)
BAD_PARAM = "WPNAV_SPEED"       # gone in ArduCopter 4.7: a write must FAIL

T0 = time.time()
CHECKS, TIMELINE, DIALOGS, SAMPLES, PHASES = [], [], [], [], []


def now():
    return round(time.time() - T0, 1)


def note(msg):
    TIMELINE.append({"t": now(), "msg": msg})
    print(f"[{now():6.1f}s] {msg}", flush=True)


def check(area, name, ok, detail=""):
    CHECKS.append({"t": now(), "area": area, "name": name, "pass": bool(ok),
                   "detail": str(detail)})
    print(f"[{now():6.1f}s] [{'PASS' if ok else 'FAIL'}] {area}: {name}"
          f"{'  -- ' + str(detail) if detail else ''}", flush=True)
    return ok


def haversine(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin(math.radians(lat2 - lat1) / 2) ** 2 + math.cos(p1)
         * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 2 * r * math.asin(math.sqrt(min(1.0, a)))


class Observer(threading.Thread):
    """Ground truth from the vehicle, on a link the GCS never touches.
    Also answers parameter, mission-count and home queries for the checks."""
    daemon = True

    def __init__(self):
        super().__init__()
        self.state = {"mode": None, "armed": None, "seq": None, "lat": None,
                      "lon": None, "alt": None, "climb": None, "throttle": None,
                      "heading": None, "gs": None, "batt_pct": None,
                      "batt_v": None, "batt_a": None, "sats": None,
                      "hdop": None, "home": None, "landed": None}
        self.events, self.track = [], []
        self.params, self.mission_count = {}, None
        self.rc = None
        self.m = None
        self.ready = threading.Event()
        self._stop = threading.Event()

    def ev(self, text):
        self.events.append({"t": now(), "event": text})

    def run(self):
        from pymavlink import mavutil
        m = self.m = mavutil.mavlink_connection(OBSERVER, source_system=200)
        m.wait_heartbeat(timeout=60)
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
            k, st = msg.get_type(), self.state
            if k == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.type != 6:
                mode, armed = m.flightmode, bool(msg.base_mode & 128)
                if mode != st["mode"]:
                    self.ev(f"mode {mode}")
                    st["mode"] = mode
                if armed != st["armed"]:
                    self.ev("ARMED" if armed else "DISARMED")
                    st["armed"] = armed
            elif k == "MISSION_CURRENT" and msg.seq != st["seq"]:
                st["seq"] = msg.seq
            elif k == "GLOBAL_POSITION_INT":
                st["lat"], st["lon"] = msg.lat / 1e7, msg.lon / 1e7
                st["alt"] = msg.relative_alt / 1000.0
                self.track.append([now(), st["lat"], st["lon"], round(st["alt"], 1)])
            elif k == "VFR_HUD":
                st["climb"], st["throttle"] = msg.climb, msg.throttle
                st["heading"], st["gs"] = msg.heading, msg.groundspeed
            elif k == "SYS_STATUS":
                st["batt_pct"] = msg.battery_remaining
                st["batt_v"] = msg.voltage_battery / 1000.0
                st["batt_a"] = msg.current_battery / 100.0
            elif k == "GPS_RAW_INT":
                st["sats"], st["hdop"] = msg.satellites_visible, msg.eph / 100.0
            elif k == "EXTENDED_SYS_STATE":
                st["landed"] = msg.landed_state
            elif k == "HOME_POSITION":
                st["home"] = (msg.latitude / 1e7, msg.longitude / 1e7,
                              msg.altitude / 1000.0)
            elif k == "PARAM_VALUE":
                self.params[msg.param_id] = msg.param_value
            elif k == "MISSION_COUNT":
                self.mission_count = msg.count
            elif k == "STATUSTEXT":
                self.ev(f"STATUSTEXT: {msg.text}")

    # queries (sent from the test thread; answers land in run())
    def ask_param(self, name):
        self.params.pop(name, None)
        self.m.mav.param_request_read_send(self.m.target_system,
                                           self.m.target_component,
                                           name.encode(), -1)

    def ask_mission_count(self):
        self.mission_count = None
        self.m.mav.mission_request_list_send(self.m.target_system,
                                             self.m.target_component)

    def ask_home(self):
        from pymavlink import mavutil
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
            mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)

    def stop(self):
        self._stop.set()


class Sticks(threading.Thread):
    """The pilot's RC transmitter on SITL's RC input (UDP 5501). Every
    channel stays at SITL's own value; only the throttle moves."""
    daemon = True

    def __init__(self, pwm):
        super().__init__()
        self.pwm = list(pwm[:8])
        self._stop = threading.Event()

    def throttle(self, value, why=""):
        self.pwm[2] = int(value)
        note(f"RC throttle stick -> {value}{' (' + why + ')' if why else ''}")

    def run(self):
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


def wait_for(cond, timeout, step=0.3):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        pump(step)
    return bool(cond())


def main():
    with open(PLAN) as f:
        plan = json.load(f)
    obs = Observer()
    obs.start()
    if not obs.ready.wait(60):
        print("observer could not attach to SITL on", OBSERVER)
        return 99
    sticks = Sticks(obs.rc or [1500, 1500, 1000, 1500, 1800, 1000, 1000, 1800])
    sticks.start()
    note(f"RC transmitter attached: {sticks.pwm}")

    app = QApplication(sys.argv)

    def answer(kind):
        def _f(parent, title, text, *a, **k):
            DIALOGS.append({"t": now(), "kind": kind, "title": title, "text": text})
            note(f"DIALOG [{title}] {' / '.join(x for x in text.splitlines() if x.strip())[:160]}")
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

    def phase(name):
        if PHASES:
            PHASES[-1]["end"] = now()
        PHASES.append({"name": name, "start": now()})
        note(f"===== {name} =====")

    def v(k):
        return obs.state.get(k)

    strip = win.flight_boxes["copter"].value_labels

    def sample():
        o = dict(obs.state)
        o.pop("home", None)
        SAMPLES.append({
            "t": now(), "phase": PHASES[-1]["name"] if PHASES else "",
            "gcs": {"alt": win.drone_alt, "lat": win.drone_lat,
                    "lon": win.drone_lon, "hdg": win.drone_heading,
                    "mode": win.current_mode_name, "armed": win.armed,
                    "climb": win.horizon_widget.climb,
                    "strip": {k: lab.text() for k, lab in strip.items()},
                    "sats": win.last_gps_sats, "hdop": win.last_hdop,
                    "batt": win.last_battery, "iface": win.selected_interface,
                    "detected": win.detected_vehicle_type},
            "veh": o})
    timer = QTimer()
    timer.timeout.connect(sample)
    timer.start(1000)

    def status():
        return win.statusBar().currentMessage()

    def press_mode(name):
        btn = win.mode_buttons_by_profile["copter"][name][0]
        if not btn.isEnabled():
            return False
        btn.click()
        return wait_for(lambda: v("mode") == name, 15)

    def hold_test(name, secs=8.0, alt_tol=2.0, drift_tol=None):
        ok_mode = press_mode(name)
        a0 = (v("lat"), v("lon"), v("alt"))
        pump(secs)
        dalt = abs(v("alt") - a0[2])
        drift = haversine(a0[0], a0[1], v("lat"), v("lon"))
        lit = ("background-color: " + g.HIT_RED) in \
            win.mode_buttons_by_profile["copter"][name][0].styleSheet()
        ok = ok_mode and dalt <= alt_tol and (drift_tol is None or drift <= drift_tol)
        check("G. Modes in flight", f"{name}: engaged, button lit, holds",
              ok and lit, f"mode {v('mode')}, alt {a0[2]:.1f}->{v('alt'):.1f} m, "
              f"drift {drift:.1f} m in {secs:.0f} s, lit={lit}")
        return ok

    # ================================================================ A
    phase("A. Link and telemetry")
    pump(3)
    win.conn_type_combo.setCurrentIndex(1)
    win.ip_edit.setText("127.0.0.1")
    win.port_edit.setText(str(GCS_PORT))
    win.toggle_connection()
    check("A. Link", "connects and identifies a Copter",
          wait_for(lambda: win.detected_vehicle_type == "copter", 40),
          f"family={win.detected_vehicle_family} id={win.detected_vehicle_id}")
    check("A. Link", "automatic mode opens the Copter interface",
          win.selection_mode == "auto" and win.selected_interface == "copter"
          and not win.interface_mismatch())
    wait_for(lambda: win.drone_lat is not None and v("batt_pct") is not None, 30)
    pump(4)
    glyph = {"src": None}
    win.map_view.page().runJavaScript(
        "(function(){var i=document.querySelector('.drone-rot img');"
        "return i?i.getAttribute('src'):null;})()",
        lambda s: glyph.__setitem__("src", s))
    pump(1)
    check("A. Link", "map icon is the copter", (glyph["src"] or "").endswith("copter.svg"),
          glyph["src"])
    want = ["GS", "VS", "Throttle", "To WP", "To Home", "Battery", "Volts", "Current"]
    check("A. Telemetry", "top strip has the Copter fields",
          list(strip) == want, list(strip))
    check("A. Telemetry", "battery % matches the vehicle",
          strip["Battery"].text() == f"{v('batt_pct')} %",
          f"GCS {strip['Battery'].text()} / vehicle {v('batt_pct')} %")
    check("A. Telemetry", "volts match the vehicle",
          abs(float(strip["Volts"].text().split()[0]) - v("batt_v")) < 0.15,
          f"GCS {strip['Volts'].text()} / vehicle {v('batt_v'):.2f} V")
    check("A. Telemetry", "satellites and HDOP match the vehicle",
          win.last_gps_sats == v("sats") and abs((win.last_hdop or 99) - v("hdop")) < 0.15,
          f"GCS {win.last_gps_sats} sats, HDOP {win.last_hdop} / vehicle "
          f"{v('sats')}, {v('hdop')}")
    check("A. Telemetry", "position matches the vehicle (< 1 m)",
          haversine(win.drone_lat, win.drone_lon, v("lat"), v("lon")) < 1.0,
          f"{haversine(win.drone_lat, win.drone_lon, v('lat'), v('lon')):.2f} m")
    check("A. Telemetry", "flight mode shown = vehicle mode",
          win.current_mode_name == v("mode"), f"{win.current_mode_name} / {v('mode')}")
    shot("connected")

    # link drop: manual Copter selection must survive a reconnect
    win.vehicle_buttons["copter"].click()
    pump(0.5)
    note("forcing a link drop: closing the GCS's MAVLink socket")
    try:
        win.mav_thread.bridge.master.close()
    except Exception as e:
        note(f"socket close raised {e}")
    dropped = wait_for(lambda: win.detected_vehicle_type is None, 20)
    back = wait_for(lambda: win.detected_vehicle_type == "copter"
                    and win.connect_btn.text() == "Disconnect"
                    and "Connected" in win.connect_status_label.text(), 60)
    check("A. Link", "dropped link is detected and re-dialled by itself",
          dropped and back, f"dropped={dropped} back={back}, "
          f"link line '{win.connect_status_label.text().strip()}'")
    check("A. Link", "manual selection kept for the same vehicle after reconnect",
          win.selection_mode == "manual" and win.selected_interface == "copter")
    win.vehicle_auto_btn.click()
    pump(1)

    # ================================================================ B
    phase("B. Interface lock")
    mode0, armed0 = v("mode"), v("armed")
    win.vehicle_buttons["vtol"].click()
    pump(1)
    vb = win.mode_buttons_by_profile["vtol"]
    check("B. Lock", "VTOL preview disables every VTOL control and Arm",
          win.interface_mismatch() and not win.arm_btn.isEnabled()
          and not any(b.isEnabled() for bs in vb.values() for b in bs)
          and not any(w.isEnabled() for w in win.takeoff_buttons["vtol"])
          and not win.interface_banner.isHidden(), win.interface_banner.text())
    shot("vtol_preview")
    tried = []
    for name, num in g.FLIGHT_MODE_NUMBERS.items():
        if name not in vb:
            continue
        vb[name][0].click()
        win.set_flight_mode(name, "vtol")
        win.mav_thread.queue_set_mode(num, interface="vtol")
        tried.append(f"{name}={num}")
    win.send_arm()
    win.send_takeoff("vtol")
    win._send_goto(*GOTO)
    win.mav_thread.queue_arm(True, interface="vtol")
    win.mav_thread.queue_takeoff(20, interface="vtol")
    win.mav_thread.queue_goto(GOTO[0], GOTO[1], 20, interface="vtol")
    pump(6)
    check("B. Lock", f"{len(tried)} VTOL modes, Arm, Takeoff, Go-to: vehicle untouched",
          v("mode") == mode0 and v("armed") == armed0,
          f"{', '.join(tried)}; vehicle {mode0}->{v('mode')}, armed {armed0}->{v('armed')}")
    refused = [r for r in win._log_records if "refused" in r[2] or "blocked" in r[2]] \
        if hasattr(win, "_log_records") else \
        [r for r in getattr(win, "_pending_log", []) if "refused" in r[2] or "blocked" in r[2]]
    check("B. Lock", "each blocked command is logged", len(refused) >= len(tried) + 3,
          f"{len(refused)} 'blocked'/'refused' log lines")
    win.vehicle_auto_btn.click()
    pump(1)
    check("B. Lock", "AUTO restores the Copter interface",
          win.selected_interface == "copter" and not win.interface_mismatch())

    # ================================================================ C
    phase("C. Ground guards")
    mode0 = v("mode")
    win._send_goto(*GOTO)
    pump(1)
    check("C. Guards", "Go-to while disarmed is refused",
          "not armed" in status().lower() and v("mode") == mode0, status())
    edit = win.takeoff_alt_edits["copter"]
    for bad, expect in (("0", "between 1 and 120"), ("150", "between 1 and 120"),
                        ("abc", "invalid takeoff altitude")):
        edit.setText(bad)
        n_dlg = len(DIALOGS)
        win.send_takeoff("copter")
        pump(0.5)
        check("C. Guards", f"Takeoff to '{bad}' m is rejected",
              expect in status().lower() and len(DIALOGS) == n_dlg
              and v("mode") == mode0, status())
    edit.setText("20")
    win.send_disarm()
    pump(0.5)
    check("C. Guards", "Disarm while disarmed sends nothing",
          "already disarmed" in status().lower(), status())

    # ================================================================ D
    phase("D. Parameters")
    win._switch_tab(2)                  # Parameter window; auto-loads all
    t_p = time.time()
    seen = {"n": -1, "since": time.time()}

    def settled():
        n = len(win.last_known_params)
        if n != seen["n"]:
            seen["n"], seen["since"] = n, time.time()
        return n > 500 and time.time() - seen["since"] > 3
    loaded = wait_for(settled, 120, 1)
    check("D. Parameters", "full parameter read", loaded,
          f"{len(win.last_known_params)} parameters in {time.time() - t_p:.0f} s")
    obs.ask_param(PARAM[0])
    wait_for(lambda: PARAM[0] in obs.params, 10)
    orig = obs.params.get(PARAM[0])
    check("D. Parameters", f"{PARAM[0]} read matches the vehicle",
          orig is not None and abs(win.last_known_params.get(PARAM[0], -1) - orig) < 1e-3,
          f"GCS {win.last_known_params.get(PARAM[0])} / vehicle {orig}")
    if orig is None:
        check("D. Parameters", f"{PARAM[0]} write and restore", False,
              f"{PARAM[0]} not found on this firmware - write skipped")
        orig = PARAM[1]
    win.pending_params = {PARAM[0]: PARAM[1]}
    win.write_pending_parameters()
    obs_val = lambda: obs.params.get(PARAM[0])   # noqa: E731
    pump(3)
    obs.ask_param(PARAM[0])
    wait_for(lambda: obs_val() is not None, 10)
    check("D. Parameters", f"write {PARAM[0]} = {PARAM[1]:g} reaches the vehicle",
          obs_val() is not None and abs(obs_val() - PARAM[1]) < 1e-3
          and not win.pending_params,
          f"vehicle now {obs_val()}; '{status()}'")
    win.pending_params = {PARAM[0]: orig}
    win.write_pending_parameters()
    pump(3)
    obs.ask_param(PARAM[0])
    wait_for(lambda: obs_val() is not None, 10)
    check("D. Parameters", f"restore {PARAM[0]} = {orig:g}",
          obs_val() is not None and abs(obs_val() - orig) < 1e-3, f"vehicle {obs_val()}")
    # a parameter the firmware does not have must be reported as FAILED
    n_dlg = len(DIALOGS)
    win.pending_params = {BAD_PARAM: 750.0}
    win.write_pending_parameters()
    wait_for(lambda: any(d["title"] == "Some Parameters Were Not Written"
                         for d in DIALOGS[n_dlg:]), 20)
    bad = [d for d in DIALOGS[n_dlg:] if d["title"] == "Some Parameters Were Not Written"]
    check("D. Parameters", f"writing a parameter the firmware lacks ({BAD_PARAM}) "
          "is reported as failed", bool(bad) and BAD_PARAM in win.pending_params,
          (bad[0]["text"].replace("\n", " / ")[:160] if bad else "no failure dialog"))
    win.pending_params.clear()
    win._update_pending_label()
    for w_ in list(getattr(win, "_tool_windows", {}).values()):
        w_.hide()
    # ArduPlane Fail Safe page must not write to a copter
    obs.ask_param("BATT_FS_LOW_ACT")
    wait_for(lambda: "BATT_FS_LOW_ACT" in obs.params, 10)
    act0 = obs.params.get("BATT_FS_LOW_ACT")
    page = g.FailSafePage(win)
    page.staged = {"BATT_FS_LOW_ACT": 4.0}       # Plane "QLand" = Copter "SmartRTL or Land"
    page.write()
    pump(3)
    obs.ask_param("BATT_FS_LOW_ACT")
    wait_for(lambda: "BATT_FS_LOW_ACT" in obs.params, 10)
    check("D. Parameters", "Fail Safe (ArduPlane) page refuses to write to a copter",
          "not a vtol" in page.status_label.text().lower()
          and obs.params.get("BATT_FS_LOW_ACT") == act0,
          f"page: '{page.status_label.text()}'; vehicle BATT_FS_LOW_ACT stays {act0}")
    page.deleteLater()

    # ================================================================ E
    phase("E. Mission and home")
    win.open_mission_planner()
    pump(4)
    mp = win.mission_planner_window
    mp.file_path_edit.setText(PLAN)
    mp.load_mission_file()
    pump(1)
    mp.write_mission()
    wait_for(lambda: any(w in mp.status_label.text().lower()
                         for w in ("successful", "rejected", "failed")), 30)
    obs.ask_mission_count()
    wait_for(lambda: obs.mission_count is not None, 10)
    check("E. Mission", "Write: vehicle holds the plan",
          "successful" in mp.status_label.text().lower()
          and obs.mission_count == len(plan) + 1,
          f"'{mp.status_label.text()}'; vehicle count {obs.mission_count} (incl. home)")
    mp.waypoints = []
    mp.read_mission()
    wait_for(lambda: len(mp.waypoints) >= len(plan), 30)
    got = [w for w in mp.waypoints if g.waypoint_on_path(w)]
    same = len(got) == len(plan) and all(
        abs(a["lat"] - b["lat"]) < 1e-6 and abs(a["lon"] - b["lon"]) < 1e-6
        and abs(a["alt"] - b["alt"]) < 0.5 for a, b in zip(got, plan))
    check("E. Mission", "Read back matches the plan", same,
          f"{len(got)}/{len(plan)} items")
    mp.clear_mission_on_vehicle()
    pump(3)
    obs.ask_mission_count()
    wait_for(lambda: obs.mission_count is not None, 10)
    check("E. Mission", "Clear on Vehicle empties the vehicle and both maps",
          obs.mission_count in (0, 1) and not mp.waypoints,
          f"vehicle count {obs.mission_count}; plan rows {len(mp.waypoints)}")
    mp.file_path_edit.setText(PLAN)
    mp.load_mission_file()
    mp.write_mission()
    wait_for(lambda: "successful" in mp.status_label.text().lower(), 30)
    obs.ask_mission_count()
    wait_for(lambda: obs.mission_count is not None, 10)
    check("E. Mission", "re-Write restores the mission",
          obs.mission_count == len(plan) + 1, f"vehicle count {obs.mission_count}")
    # Set Home to a point 50 m north, then back
    obs.ask_home()
    wait_for(lambda: v("home") is not None, 10)
    home0 = v("home")
    new = (home0[0] + 50 / 111320.0, home0[1], home0[2])
    mp.home_lat_edit.setText(f"{new[0]:.7f}")
    mp.home_lon_edit.setText(f"{new[1]:.7f}")
    mp.home_alt_edit.setText(f"{new[2]:.2f}")
    n_dlg = len(DIALOGS)
    mp.send_home_to_vehicle()
    pump(3)
    obs.state["home"] = None
    obs.ask_home()
    wait_for(lambda: v("home") is not None, 10)
    moved = v("home")
    check("E. Home", "Set Home moves the vehicle's home 50 m north",
          moved is not None and abs(haversine(moved[0], moved[1], home0[0], home0[1]) - 50) < 1.5
          and abs(moved[2] - home0[2]) < 0.5,
          f"{haversine(moved[0], moved[1], home0[0], home0[1]):.1f} m, alt {moved[2]:.2f} m AMSL")
    dlg = DIALOGS[n_dlg]["text"] if len(DIALOGS) > n_dlg else ""
    check("E. Home", "Set Home dialog names the altitude correctly",
          "above home" not in dlg, dlg.replace("\n", " / "))
    mp.home_lat_edit.setText(f"{home0[0]:.7f}")
    mp.home_lon_edit.setText(f"{home0[1]:.7f}")
    mp.home_alt_edit.setText(f"{home0[2]:.2f}")
    mp.send_home_to_vehicle()
    pump(3)
    obs.state["home"] = None
    obs.ask_home()
    wait_for(lambda: v("home") is not None, 10)
    check("E. Home", "Set Home back to the original",
          haversine(v("home")[0], v("home")[1], home0[0], home0[1]) < 0.5,
          f"{haversine(v('home')[0], v('home')[1], home0[0], home0[1]):.2f} m off")
    shot("plan")
    mp.hide()
    pump(1)

    # ================================================================ F
    phase("F. Arm and Disarm")
    check("F. Arm", "Guided from the modes pane", press_mode("GUIDED"), v("mode"))
    armed = False
    for attempt in range(1, 25):
        win.arm_btn.click()
        if wait_for(lambda: v("armed") is True, 6):
            armed = True
            break
        pump(3)
    check("F. Arm", "Arm from the header", armed, f"after {attempt} attempt(s)")
    wait_for(lambda: win.armed is True, 5)
    check("F. Arm", "header button turns to Disarm, horizon says ARMED",
          win.arm_btn.text() == "Disarm" and win.horizon_widget.armed is True)
    win.arm_btn.click()                       # Disarm on the ground
    check("F. Arm", "Disarm from the header on the ground",
          wait_for(lambda: v("armed") is False, 6), f"vehicle armed={v('armed')}")
    shot("disarmed_again")

    # ================================================================ G
    phase("G. Modes in flight")
    for attempt in range(1, 10):
        win.arm_btn.click()
        if wait_for(lambda: v("armed") is True, 6):
            break
    edit.setText("20")
    win.takeoff_buttons["copter"][0].click()
    t_to = time.time()
    climbed = wait_for(lambda: (v("alt") or 0) >= 18.4, 90)
    check("G. Modes in flight", "Takeoff to 20 m (Actions pane)", climbed,
          f"{v('alt'):.1f} m after {time.time() - t_to:.0f} s")
    sticks.throttle(1500, "pilot centres the stick once airborne")
    pump(3)
    shot("airborne")
    hold_test("ALT_HOLD", 8, alt_tol=2.0)
    hold_test("LOITER", 8, alt_tol=2.0, drift_tol=2.0)
    hold_test("POSHOLD", 8, alt_tol=2.0, drift_tol=3.0)
    hold_test("STABILIZE", 4, alt_tol=8.0)        # manual throttle: loose band
    ok = press_mode("BRAKE")
    a0 = (v("lat"), v("lon"), v("alt"))
    pump(5)
    check("G. Modes in flight", "Brake (Actions pane) stops and holds", ok
          and abs(v("alt") - a0[2]) <= 2.0
          and haversine(a0[0], a0[1], v("lat"), v("lon")) <= 3.0,
          f"alt {a0[2]:.1f}->{v('alt'):.1f} m")
    win._send_goto(*GOTO)
    t_g = time.time()
    arrived = wait_for(lambda: haversine(v("lat"), v("lon"), *GOTO) <= 3.0, 90)
    check("G. Modes in flight", "right-click Go-to flies there in Guided",
          arrived and v("mode") == "GUIDED",
          f"{haversine(v('lat'), v('lon'), *GOTO):.1f} m from target after "
          f"{time.time() - t_g:.0f} s")
    shot("goto")
    check("G. Modes in flight", "Auto (modes pane) starts the mission", press_mode("AUTO"),
          v("mode"))
    reached, t_a = 0, time.time()
    while reached < len(plan) and time.time() - t_a < 300:
        wp = plan[reached]
        if haversine(v("lat"), v("lon"), wp["lat"], wp["lon"]) <= 5.0:
            reached += 1
            note(f"waypoint {reached}/{len(plan)} (alt {v('alt'):.1f} m)")
        pump(0.4)
    check("G. Modes in flight", "Auto flies every waypoint", reached == len(plan),
          f"{reached}/{len(plan)} in {time.time() - t_a:.0f} s")
    shot("auto_done")
    # Smart RTL retraces the recorded path backwards, so from the last
    # waypoint its first leg is back toward the one before it - which on
    # this box is AWAY from home. Check it closes on that waypoint.
    prev = (plan[-2]["lat"], plan[-2]["lon"])
    p0 = haversine(v("lat"), v("lon"), *prev)
    d0 = haversine(v("lat"), v("lon"), *HOME)
    ok = press_mode("SMART_RTL")
    pump(12)
    p1 = haversine(v("lat"), v("lon"), *prev)
    d1 = haversine(v("lat"), v("lon"), *HOME)
    check("G. Modes in flight", "Smart RTL retraces the flown path (back toward WP3)",
          ok and v("mode") == "SMART_RTL" and p1 < p0 - 20,
          f"to WP{len(plan) - 1}: {p0:.0f} -> {p1:.0f} m in 12 s "
          f"(to home {d0:.0f} -> {d1:.0f} m)")
    press_mode("BRAKE")
    pump(3)
    land_pt = (v("lat"), v("lon"))
    sticks.throttle(1000, "pilot lowers the stick for the landing")
    btn = win.mode_buttons_by_profile["copter"]["LAND"][0]
    btn.click()
    eng = wait_for(lambda: v("mode") == "LAND", 10)
    landed = wait_for(lambda: v("armed") is False, 120)
    dl = haversine(v("lat"), v("lon"), *land_pt)
    check("G. Modes in flight", "Land (Actions pane) lands where it is and disarms",
          eng and landed and dl <= 3.0, f"{dl:.1f} m from where Land was pressed, "
          f"{haversine(v('lat'), v('lon'), *HOME):.0f} m from home")
    shot("landed_away")
    # re-arm away from home, take off, RTL home
    press_mode("GUIDED")
    for attempt in range(1, 10):
        win.arm_btn.click()
        if wait_for(lambda: v("armed") is True, 6):
            break
    edit.setText("15")
    win.takeoff_buttons["copter"][0].click()
    re_up = wait_for(lambda: (v("alt") or 0) >= 13.8, 60)
    check("G. Modes in flight", "re-arm and Takeoff again after a landing", re_up,
          f"{v('alt'):.1f} m")
    sticks.throttle(1500, "airborne")
    pump(2)
    sticks.throttle(1000, "landing next")
    win.mode_buttons_by_profile["copter"]["RTL"][0].click()
    eng = wait_for(lambda: v("mode") == "RTL", 10)
    t_r = time.time()
    home_down = wait_for(lambda: v("armed") is False, 180)
    dh = haversine(v("lat"), v("lon"), *HOME)
    check("G. Modes in flight", "RTL (Actions pane) returns, lands at home, disarms",
          eng and home_down and dh <= 3.0,
          f"{dh:.1f} m from home after {time.time() - t_r:.0f} s")
    pump(4)
    check("G. Modes in flight", "GCS shows DISARMED after landing",
          win.armed is False and win.arm_btn.text() == "Arm")
    shot("home")
    phase("done")
    PHASES[-1]["end"] = now()

    # ================================================================ H
    alt_e, pos_e, hdg_e, vs_e = [], [], [], []
    mode_ok = n_mode = thr_ok = n_thr = 0
    for s in SAMPLES:
        gg, o = s["gcs"], s["veh"]
        if isinstance(gg["alt"], (int, float)) and o["alt"] is not None:
            alt_e.append(abs(gg["alt"] - o["alt"]))
        if gg["lat"] is not None and o["lat"] is not None:
            pos_e.append(haversine(gg["lat"], gg["lon"], o["lat"], o["lon"]))
        if isinstance(gg["hdg"], (int, float)) and o["heading"] is not None:
            d = abs(gg["hdg"] - o["heading"]) % 360
            hdg_e.append(min(d, 360 - d))
        if isinstance(gg["climb"], (int, float)) and o["climb"] is not None:
            vs_e.append(abs(gg["climb"] - o["climb"]))
        if gg["mode"] and o["mode"]:
            n_mode += 1
            mode_ok += gg["mode"] == o["mode"]
        t = gg["strip"].get("Throttle", "--")
        if t != "--" and o["throttle"] is not None:
            n_thr += 1
            thr_ok += abs(int(t.split()[0]) - o["throttle"]) <= 3

    def stat(xs):
        return (round(statistics.median(xs), 2), round(max(xs), 2)) if xs else (None, None)
    fid = {"samples": len(SAMPLES), "alt_err_m": stat(alt_e), "pos_err_m": stat(pos_e),
           "hdg_err_deg": stat(hdg_e), "vs_err_ms": stat(vs_e),
           "mode_agree_pct": round(100 * mode_ok / max(1, n_mode), 1),
           "throttle_agree_pct": round(100 * thr_ok / max(1, n_thr), 1)}
    def under(pair, lim):
        return pair[0] is not None and pair[0] < lim
    check("H. Fidelity", "altitude: median error < 0.5 m", under(fid["alt_err_m"], 0.5),
          fid["alt_err_m"])
    check("H. Fidelity", "position: median error < 1 m", under(fid["pos_err_m"], 1.0),
          fid["pos_err_m"])
    check("H. Fidelity", "heading: median error < 3 deg", under(fid["hdg_err_deg"], 3.0),
          fid["hdg_err_deg"])
    check("H. Fidelity", "vertical speed: median error < 0.3 m/s",
          under(fid["vs_err_ms"], 0.3), fid["vs_err_ms"])
    check("H. Fidelity", "flight mode matches in >= 95% of samples",
          fid["mode_agree_pct"] >= 95, fid["mode_agree_pct"])
    check("H. Fidelity", "throttle within 3% in >= 95% of samples",
          fid["throttle_agree_pct"] >= 95, fid["throttle_agree_pct"])

    timer.stop()
    obs.stop()
    sticks.stop()
    win.toggle_connection()
    pump(1)
    log = [list(r) for r in (list(getattr(win, "_pending_log", []))
                             + list(getattr(win, "_log_records", [])))]
    out = {"plan": plan, "checks": CHECKS, "timeline": TIMELINE, "phases": PHASES,
           "dialogs": DIALOGS, "fidelity": fid, "samples": SAMPLES,
           "vehicle_events": obs.events, "vehicle_track": obs.track, "app_log": log}
    with open(os.path.join(OUT, "result.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    failed = [c for c in CHECKS if not c["pass"]]
    print(f"\ncopter function test: {len(CHECKS) - len(failed)}/{len(CHECKS)} "
          f"checks passed; results in {OUT}", flush=True)
    win.close()
    return len(failed)


if __name__ == "__main__":
    sys.exit(main())
