#!/usr/bin/env python
"""Fly real ArduPlane QuadPlane SITL out of Taxila and trip a fail-safe that was
set through the GCS's Settings > Fail Safe page.

    SCENARIO=battery python tools/failsafe_sitl_flight.py
    SCENARIO=radio   python tools/failsafe_sitl_flight.py
    SCENARIO=gcs     python tools/failsafe_sitl_flight.py

One scenario per run, each against a FRESH SITL:

    ./arduplane -w --model quadplane --home 33.675,72.95,520,0 \\
        --defaults quadplane.parm,failsafe_test.parm \\
        --serial0 tcp:0 --serial1 tcp:2

failsafe_test.parm holds one line, "BATT_MONITOR 4": SITL ships with no
battery monitor, and without one the battery fail-safe can never fire - the
same is true of a real aircraft.

What a run does:
  1. An observer attaches to SERIAL0 (tcp:5760). It is ground truth: a link
     the GCS never touches, which never sends a heartbeat (so it cannot stand
     in for the GCS in the GCS fail-safe).
  2. The real GCS window connects on SERIAL1 (tcp:5762, its default), opens
     Settings > Fail Safe and sets the scenario's values with real clicks and
     keystrokes, then Write. The observer reads every value back over its own
     link.
  3. The GCS uploads a mission - VTOL take-off at home, then out to a loiter
     point ~1.6 km north-east - switches to AUTO and arms.
  4. Once the aircraft is loitering out there, the scenario's failure is
     injected (SIM_BATT_VOLTAGE / SIM_RC_FAIL / the GCS disconnecting).
  5. Pass = the vehicle reports the fail-safe, changes to RTL by itself and
     comes back to within RETURN_M of home.

Screenshots and a JSON report go to $OUT_DIR (default ./failsafe_flight).
Needs an X display with a window manager and xdotool, like
tools/settings_failsafe_check.py.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
TOOLS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TOOLS)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
os.environ.setdefault("QT_SCALE_FACTOR", "1.2")

from PyQt6.QtCore import QTimer, QPoint                          # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox            # noqa: E402
from pymavlink import mavutil                                    # noqa: E402
import gcs_frontend_pyqt6 as g                                   # noqa: E402

SCENARIO = os.environ.get("SCENARIO", "battery")
OBSERVER = os.environ.get("OBSERVER", "tcp:127.0.0.1:5760")
OUT = os.path.abspath(os.environ.get("OUT_DIR", f"failsafe_flight_{SCENARIO}"))
os.makedirs(OUT, exist_ok=True)

HOME = (33.675, 72.95)                 # Taxila, the GCS's map centre
FAR = (33.6880, 72.9580)               # loiter point ~1.6 km north-east
RETURN_M = 300                         # "back home": inside this radius
MAV = mavutil.mavlink
T0 = time.time()
LOG = {"scenario": SCENARIO, "steps": [], "checks": []}


def say(msg):
    LOG["steps"].append({"t": round(time.time() - T0, 1), "msg": msg})
    print(f"[{time.time() - T0:6.1f}s] {msg}", flush=True)


def check(name, ok, detail):
    LOG["checks"].append({"name": name, "ok": bool(ok), "detail": detail})
    print(f"{'PASS' if ok else 'FAIL'} {name}: {detail}", flush=True)
    return ok


def metres(a, b):
    r = 6371000.0
    p1, p2 = math.radians(a[0]), math.radians(b[0])
    dp, dl = p2 - p1, math.radians(b[1] - a[1])
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(h))


class Observer(threading.Thread):
    """Ground truth from the vehicle on a link the GCS never uses."""
    daemon = True

    def __init__(self):
        super().__init__()
        self.m = mavutil.mavlink_connection(OBSERVER, source_system=77)
        self.mode = None
        self.armed = None
        self.seq = None
        self.pos = None
        self.alt = None
        self.events = []
        self.track = []
        self.params = {}

    def run(self):
        while True:
            msg = self.m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = round(time.time() - T0, 1)
            kind = msg.get_type()
            if kind == "HEARTBEAT" and msg.get_srcSystem() == 1 \
                    and msg.get_srcComponent() == 1:
                mode = self.m.flightmode
                armed = bool(msg.base_mode & 128)
                if mode != self.mode:
                    self.events.append((t, f"mode {mode}"))
                    say(f"observer: mode {mode}")
                    self.mode = mode
                if armed != self.armed:
                    self.events.append((t, "ARMED" if armed else "DISARMED"))
                    self.armed = armed
            elif kind == "GLOBAL_POSITION_INT":
                self.pos = (msg.lat / 1e7, msg.lon / 1e7)
                self.alt = msg.relative_alt / 1000.0
                self.track.append([t, *self.pos, round(self.alt, 1)])
            elif kind == "MISSION_CURRENT":
                self.seq = msg.seq
            elif kind == "PARAM_VALUE":
                self.params[msg.param_id] = msg.param_value
            elif kind == "STATUSTEXT":
                self.events.append((t, f"TEXT {msg.text}"))
                say(f"observer: vehicle says '{msg.text}'")

    def start_streams(self):
        self.m.wait_heartbeat(timeout=60)
        self.m.mav.request_data_stream_send(
            1, 1, MAV.MAV_DATA_STREAM_ALL, 4, 1)

    def param(self, name, timeout=5):
        self.params.pop(name, None)
        self.m.mav.param_request_read_send(1, 1, name.encode(), -1)
        end = time.time() + timeout
        while time.time() < end and name not in self.params:
            time.sleep(0.1)
        return self.params.get(name)

    def set_param(self, name, value):
        self.m.mav.param_set_send(1, 1, name.encode(), float(value),
                                  MAV.MAV_PARAM_TYPE_REAL32)
        end = time.time() + 5
        while time.time() < end:
            v = self.param(name, 1)
            if v is not None and abs(v - value) < 1e-3:
                return True
        return False

    def dist_home(self):
        return metres(self.pos, HOME) if self.pos else None

    def texts_since(self, t):
        return [e for (tt, e) in self.events if tt >= t and e.startswith("TEXT")]


# What each scenario sets on the page, how it is tripped, and what the
# vehicle must say. Values are what the page should leave on the vehicle.
SCENARIOS = {
    "battery": {
        "page": {"BATT_LOW_VOLT": 11.0, "BATT_LOW_TIMER": 5,
                 "BATT_FS_LOW_ACT": 1},          # RTL
        "inject": ("SIM_BATT_VOLTAGE", 10.5),
        "expect_text": "battery",
        "react_s": 40,
    },
    "radio": {
        "page": {"THR_FAILSAFE": 1, "THR_FS_VALUE": 950,
                 "FS_LONG_ACTN": 1},             # Long = RTL
        "inject": ("SIM_RC_FAIL", 1),            # receiver stops sending
        "expect_text": "failsafe",
        "react_s": 40,
    },
    "gcs": {
        "page": {"FS_GCS_ENABL": 1, "FS_LONG_ACTN": 1},
        # written by the page alongside, so the aircraft accepts this GCS
        "also": {"MAV_GCS_SYSID": 254, "MAV_GCS_SYSID_HI": 255},
        "inject": "disconnect",                  # the GCS goes away
        "expect_text": "failsafe",
        "react_s": 60,
    },
}


def main():
    sc = SCENARIOS[SCENARIO]
    say(f"scenario {SCENARIO}: page values {sc['page']}")
    obs = Observer()
    obs.start_streams()
    obs.start()
    say("observer attached on " + OBSERVER)

    app = QApplication(sys.argv)
    win = g.GroundControlStation()
    win.resize(1300, 820)
    win.show()

    def pump(sec):
        end = time.time() + sec
        while time.time() < end:
            app.processEvents()
            time.sleep(0.02)

    def answer_yes():
        w = app.activeModalWidget()
        if isinstance(w, QMessageBox):
            say(f"dialog '{w.windowTitle()}' -> Yes")
            w.button(QMessageBox.StandardButton.Yes).click()
    timer = QTimer()
    timer.timeout.connect(answer_yes)
    timer.start(200)

    pump(4)
    dpr = win.devicePixelRatio()
    subprocess.run(["xdotool", "windowactivate", "--sync", str(int(win.winId()))])

    def gpt(widget, pos=None):
        p = widget.mapToGlobal(pos if pos is not None else widget.rect().center())
        return int(p.x() * dpr), int(p.y() * dpr)

    def xclick(x, y):
        subprocess.run(["xdotool", "mousemove", str(x), str(y), "click", "1"])
        pump(0.6)

    def xkey(k):
        subprocess.run(["xdotool", "key", k])
        pump(0.5)

    shots = {"n": 0}

    def shot(name):
        pump(0.8)
        shots["n"] += 1
        path = os.path.join(OUT, f"{shots['n']:02d}_{name}.png")
        app.primaryScreen().grabWindow(0).save(path)
        say(f"screenshot {os.path.basename(path)}")

    def wait_for(cond, sec, step=0.3):
        end = time.time() + sec
        while time.time() < end:
            if cond():
                return True
            pump(step)
        return cond()

    # ---- 1. GPS and EKF ready, then the GCS connects ----------------------
    wait_for(lambda: any("is using GPS" in e for _, e in obs.events), 90)
    pump(5)
    say(f"GCS connects to {win.ip_edit.text()}:{win.port_edit.text()}")
    win.toggle_connection()
    if not check("gcs connected", wait_for(
            lambda: win.connect_btn.text() == "Disconnect", 30),
            f"Connect button reads '{win.connect_btn.text()}'"):
        return finish(obs)
    pump(3)

    # ---- 2. set the scenario's values on the Fail Safe page ---------------
    xclick(*gpt(win.settings_btn))
    ov = win._settings_overlay
    fs = ov.failsafe_page
    wait_for(lambda: not fs.status_label.text().startswith("Reading"), 20)
    check("page read the vehicle", all(n in fs.vehicle for n in fs.PARAMS),
          f"values on open: { {n: fs.vehicle.get(n) for n in fs.PARAMS} }")
    shot("failsafe_page_vehicle_values")

    def type_into(spin, text):
        xclick(*gpt(spin))
        xkey("ctrl+a")
        subprocess.run(["xdotool", "type", "--delay", "40", text])
        pump(0.3)
        xkey("Return")

    def pick(combo, value):
        # real click to open the list, then walk to the entry with the keyboard
        xclick(*gpt(combo))
        xkey("Home")
        for _ in range(combo.findData(int(value))):
            xkey("Down")
        xkey("Return")

    def tick_to(name, on):
        cb = fs.checks[name]
        if cb.isChecked() != on:
            xclick(*gpt(cb, QPoint(8, cb.height() // 2)))

    for name, value in sc["page"].items():
        if name == "BATT_LOW_VOLT":
            type_into(fs.low_volt, f"{value:.1f}")
        elif name == "BATT_LOW_TIMER":
            type_into(fs.low_timer, str(value))
        elif name == "THR_FS_VALUE":
            type_into(fs.fs_pwm, str(value))
        elif name == "BATT_FS_LOW_ACT":
            pick(fs.batt_action, value)
        elif name == "THR_FAILSAFE":
            pick(fs.radio_action, value)
        else:
            tick_to(name, bool(value))
    say(f"staged on the page: {fs.staged}")
    shot("failsafe_page_staged")
    if fs.staged or fs.id_staged:
        xclick(*gpt(fs.write_btn))
        wait_for(lambda: not fs.staged and not fs.id_staged, 20)
    t_written = round(time.time() - T0, 1)
    say(f"page status: '{fs.status_label.text()}'")
    shot("failsafe_page_written")
    want = {**sc["page"], **sc.get("also", {})}
    readback = {n: obs.param(n) for n in want}
    check("vehicle holds the page's values (observer read-back)",
          all(readback[n] is not None and abs(readback[n] - v) < 1e-3
              for n, v in want.items()),
          f"observer reads {readback}")
    if SCENARIO == "gcs":
        pump(10)
        false_alarm = [e for e in obs.texts_since(t_written) if "GCS" in e]
        check("no false GCS fail-safe while the GCS is connected",
              not false_alarm and obs.mode != "RTL",
              f"10 s after enabling: mode {obs.mode}, GCS messages {false_alarm}")
    xkey("Escape")

    # ---- 3. fly out -------------------------------------------------------
    plan = [
        {"lat": HOME[0], "lon": HOME[1], "alt": 40.0,
         "command": MAV.MAV_CMD_NAV_VTOL_TAKEOFF, "frame": 3,
         "param1": 0, "param2": 0, "param3": 0, "param4": 0},
        {"lat": FAR[0], "lon": FAR[1], "alt": 100.0,
         "command": MAV.MAV_CMD_NAV_WAYPOINT, "frame": 3,
         "param1": 0, "param2": 0, "param3": 0, "param4": 0},
        {"lat": FAR[0], "lon": FAR[1], "alt": 100.0,
         "command": MAV.MAV_CMD_NAV_LOITER_UNLIM, "frame": 3,
         "param1": 0, "param2": 0, "param3": 0, "param4": 0},
    ]
    say("GCS uploads the mission: VTOL takeoff 40 m, out to "
        f"{FAR[0]}, {FAR[1]} at 100 m, loiter")
    win.mav_thread.queue_mission_upload(plan)
    pump(6)
    win.mav_thread.queue_set_mode(g.FLIGHT_MODE_NUMBERS["AUTO"])
    pump(2)
    win.mav_thread.queue_arm(True)
    if not check("armed in AUTO", wait_for(lambda: obs.armed and obs.mode == "AUTO", 30),
                 f"mode {obs.mode}, armed {obs.armed}"):
        return finish(obs)
    say(f"taking off from home {HOME}")
    # The GCS adds a waypoint after a positioned take-off (expand_takeoff_legs),
    # so the far legs are items 3 and up rather than 2 and up.
    out = wait_for(lambda: (obs.dist_home() or 0) > 1300 and (obs.seq or 0) >= 3, 300, 1)
    if not check("flying far from home", out,
                 f"{obs.dist_home():.0f} m from home, mission item {obs.seq}, "
                 f"{obs.alt:.0f} m up"):
        return finish(obs)
    pump(5)
    shot("loitering_far_from_home")

    # ---- 4. inject the failure ------------------------------------------
    t_inject = round(time.time() - T0, 1)
    far_m = obs.dist_home()
    if sc["inject"] == "disconnect":
        say("GCS disconnects - the aircraft no longer hears from the GCS")
        win.toggle_connection()
    else:
        name, value = sc["inject"]
        say(f"inject failure: {name} = {value}")
        obs.set_param(name, value)

    # ---- 5. the vehicle must react by itself ------------------------------
    reacted = wait_for(lambda: obs.mode in ("RTL", "QRTL"), sc["react_s"], 0.5)
    t_rtl = round(time.time() - T0, 1)
    texts = obs.texts_since(t_inject)
    check("vehicle switched to RTL by itself", reacted,
          f"mode {obs.mode} {t_rtl - t_inject:.0f} s after the failure, "
          f"{far_m:.0f} m from home")
    check("vehicle reported the fail-safe",
          any(sc["expect_text"] in e.lower() for e in texts),
          f"messages after the failure: {texts[:6]}")
    if not reacted:
        return finish(obs)
    if sc["inject"] == "disconnect":
        # back on, only so the map can be photographed; the reaction above
        # already happened with the GCS gone
        win.toggle_connection()
        wait_for(lambda: win.connect_btn.text() == "Disconnect", 30)
    pump(10)
    shot("returning_home")
    home = wait_for(lambda: (obs.dist_home() or 1e9) < RETURN_M, 240, 1)
    check("aircraft came back home", home,
          f"{obs.dist_home():.0f} m from home, mode {obs.mode}, "
          f"{obs.alt:.0f} m up")
    pump(5)
    shot("back_over_home")
    finish(obs)


def finish(obs):
    LOG["events"] = obs.events
    LOG["track"] = obs.track[::4]
    with open(os.path.join(OUT, "report.json"), "w") as f:
        json.dump(LOG, f, indent=1)
    ok = all(c["ok"] for c in LOG["checks"]) and LOG["checks"]
    print("RESULT", SCENARIO, "PASS" if ok else "FAIL", flush=True)
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
