#!/usr/bin/env python
"""Fly the complete plan on real ArduPlane SITL and screenshot every step.

This is `mission_flight_check.py` taken through to the end of the sortie. That
tool proved the operator flow up to a forced QRTL on a wall-clock timer; this
one flies the plan itself - it advances through the waypoint list by watching
the aircraft's position, only calls the mission finished when the last leg has
actually been flown, and then lands and waits for disarm.

Two things it records that the earlier tool did not:

  * a screenshot per **named step**, not only a periodic frame, so the report
    can show what the operator saw at Write, at Arm, at Takeoff, at each
    waypoint, and at touchdown;
  * ground truth from a **second MAVLink connection** (SITL SERIAL1, TCP 5761)
    that never touches the GCS. Mission sequence, mode and armed state come
    from the vehicle directly, so "the GCS says it flew the mission" and "the
    vehicle flew the mission" are two independent statements.

Vehicle side, as in docs/development/testing-with-sitl.md:

    ./arduplane --model quadplane --home 33.675,72.95,520,0 \\
        --defaults quadplane.parm --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2

Then:

    xvfb-run -a -s "-screen 0 1920x1200x24" python tools/vtol_full_flight.py

    PLAN=tools/plans/taxila_circuit.json  the mission to fly
    OUT_DIR=...                           where samples, shots and log go
    TAKEOFF_ALT=50                        takeoff altitude typed into the GUI
    WP_RADIUS_M=80                        how close counts as reaching a leg
    MAX_FLIGHT_S=600                      give up on the mission after this
"""
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.abspath(os.environ.get("OUT_DIR", "full_flight"))
SHOTS = os.path.join(OUT, "shots")
os.makedirs(SHOTS, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

from PyQt6.QtCore import QTimer                                  # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox            # noqa: E402

import gcs_frontend_pyqt6 as g                                   # noqa: E402

PLAN = os.path.abspath(os.environ.get(
    "PLAN", os.path.join(HERE, "plans", "taxila_circuit.json")))
TAKEOFF_ALT = os.environ.get("TAKEOFF_ALT", "50")
WP_RADIUS_M = float(os.environ.get("WP_RADIUS_M", "80"))
MAX_FLIGHT_S = float(os.environ.get("MAX_FLIGHT_S", "600"))
OBSERVER = os.environ.get("OBSERVER", "tcp:127.0.0.1:5761")

# Same probe mission_flight_check.py uses: read the marker out of the live
# Leaflet page rather than trusting the Python side.
PROBE = """
(function () {
  var el = document.querySelector('.drone-rot');
  var img = el ? el.querySelector('img') : null;
  var ll = (typeof marker !== 'undefined' && marker) ? marker.getLatLng() : null;
  return JSON.stringify({
    lat: ll ? ll.lat : null, lon: ll ? ll.lng : null,
    rot: el ? el.style.transform : null,
    imgloaded: img ? (img.complete && img.naturalWidth > 0) : null,
    trackpts: (typeof pathPoints !== 'undefined') ? pathPoints.length : null,
    missionwp: (typeof missionMarkers !== 'undefined') ? missionMarkers.length : null
  });
})()
"""

SAMPLES = []
STEPS = []
T0 = time.time()


def note(msg):
    STEPS.append({"t": round(time.time() - T0, 1), "msg": msg})
    print(f"[{time.time() - T0:6.1f}s] STEP  {msg}", flush=True)


def haversine(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = (math.sin(dp / 2) ** 2 +
         math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2)
    return 2 * r * math.asin(math.sqrt(a))


class Observer(threading.Thread):
    """Ground truth straight from the vehicle, on a link the GCS never uses."""

    daemon = True

    def __init__(self):
        super().__init__()
        self.state = {"mode": None, "armed": None, "seq": None,
                      "lat": None, "lon": None, "alt": None,
                      "vtol": None, "connected": False}
        self.events = []
        self.track = []
        self._stop = threading.Event()

    def run(self):
        from pymavlink import mavutil
        try:
            m = mavutil.mavlink_connection(OBSERVER)
            m.wait_heartbeat(timeout=30)
        except Exception as e:                       # observer is optional
            self.events.append({"t": 0, "event": f"observer failed: {e}"})
            return
        self.state["connected"] = True
        self.events.append({"t": round(time.time() - T0, 1),
                            "event": "observer attached"})
        while not self._stop.is_set():
            msg = m.recv_match(blocking=True, timeout=2)
            if msg is None:
                continue
            t = round(time.time() - T0, 1)
            kind = msg.get_type()
            if kind == "HEARTBEAT" and msg.get_srcComponent() == 1:
                mode = m.flightmode
                armed = bool(msg.base_mode & 128)
                if mode != self.state["mode"]:
                    self.events.append({"t": t, "event": f"mode {mode}"})
                    self.state["mode"] = mode
                if armed != self.state["armed"]:
                    self.events.append(
                        {"t": t, "event": "ARMED" if armed else "DISARMED"})
                    self.state["armed"] = armed
            elif kind == "MISSION_CURRENT":
                if msg.seq != self.state["seq"]:
                    self.events.append({"t": t, "event": f"mission seq {msg.seq}"})
                    self.state["seq"] = msg.seq
            elif kind == "GLOBAL_POSITION_INT":
                self.state["lat"] = msg.lat / 1e7
                self.state["lon"] = msg.lon / 1e7
                self.state["alt"] = msg.relative_alt / 1000.0
                self.track.append([t, self.state["lat"], self.state["lon"],
                                   round(self.state["alt"], 1)])
            elif kind == "EXTENDED_SYS_STATE":
                if msg.vtol_state != self.state["vtol"]:
                    self.events.append(
                        {"t": t, "event": f"vtol_state {msg.vtol_state}"})
                    self.state["vtol"] = msg.vtol_state
            elif kind == "STATUSTEXT":
                self.events.append({"t": t,
                                    "event": f"STATUSTEXT: {msg.text}"})

    def stop(self):
        self._stop.set()


def main():
    with open(PLAN) as f:
        plan = json.load(f)
    print(f"plan: {len(plan)} waypoints from {PLAN}", flush=True)

    obs = Observer()
    obs.start()

    os.environ.setdefault("QT_SCALE_FACTOR", str(g.UI_SCALE))
    app = QApplication(sys.argv)
    win = g.GroundControlStation()
    win.show()

    shot_n = {"i": 0}

    def shot(name):
        shot_n["i"] += 1
        path = os.path.join(SHOTS, f"{shot_n['i']:02d}_{name}.png")
        app.primaryScreen().grabWindow(0).save(path)
        STEPS.append({"t": round(time.time() - T0, 1),
                      "shot": os.path.basename(path)})
        print(f"[{time.time() - T0:6.1f}s] SHOT  {os.path.basename(path)}",
              flush=True)

    def at(ms, fn):
        QTimer.singleShot(ms, fn)

    def answer_dialog(accept=True):
        """Click Yes on whatever confirmation is up, after photographing it -
        the dialog text is part of what the operator is shown."""
        def _go():
            w = app.activeModalWidget()
            if isinstance(w, QMessageBox):
                text = " / ".join(x for x in
                                  (w.text() or "").splitlines() if x.strip())
                STEPS.append({"t": round(time.time() - T0, 1),
                              "dialog": text})
                print(f"[{time.time() - T0:6.1f}s] DIALOG {text[:160]}",
                      flush=True)
                shot("dialog")
                btn = (w.button(QMessageBox.StandardButton.Yes) if accept
                       else w.button(QMessageBox.StandardButton.No))
                if btn is not None:
                    btn.click()
        QTimer.singleShot(500, _go)

    # ------------------------------------------------------------------ steps
    at(4000, lambda: shot("app_started"))

    def connect():
        note(f"Connect ({win.conn_type_combo.currentText()} "
             f"{win.ip_edit.text()}:{win.port_edit.text()})")
        win.toggle_connection()
    at(6000, connect)
    at(16000, lambda: shot("connected_telemetry"))

    def plan_window():
        note("open Plan window")
        win.open_mission_planner()
    at(20000, plan_window)
    at(23000, lambda: shot("plan_window_empty"))

    def load_plan():
        mp = win.mission_planner_window
        mp.file_path_edit.setText(PLAN)
        mp.load_mission_file()
        note(f"Load Mission -> {mp.status_label.text()}")
    at(25000, load_plan)
    at(28000, lambda: shot("plan_loaded"))

    def write_plan():
        note("Write mission to vehicle")
        answer_dialog()
        win.mission_planner_window.write_mission()
    at(30000, write_plan)

    def after_write():
        note(f"write status: {win.mission_planner_window.status_label.text()}")
        shot("mission_written")
    at(40000, after_write)

    def read_back():
        note("Read mission back from vehicle")
        win.mission_planner_window.read_mission()
    at(44000, read_back)

    def report_readback():
        mp = win.mission_planner_window
        got = list(mp.waypoints)
        ok = len(got) == len(plan) and all(
            abs(a["lat"] - b["lat"]) < 1e-6 and abs(a["lon"] - b["lon"]) < 1e-6
            and abs(a["alt"] - b["alt"]) < 0.5
            for a, b in zip(got, plan))
        note(f"readback: {len(got)}/{len(plan)} waypoints, "
             f"match={ok} - {mp.status_label.text()}")
        STEPS.append({"t": round(time.time() - T0, 1),
                      "readback": got, "match": ok})
        shot("mission_readback")
        # Put the Plan window away so the flight is flown on the Data screen,
        # the way an operator would.
        win.mission_planner_window.hide()
    at(52000, report_readback)

    def arm():
        note(f"Arm (mode={win.current_mode_name}, "
             f"sats={getattr(win, 'gps_sats', '?')})")
        answer_dialog()
        win.toggle_arm()
    at(58000, arm)
    at(64000, lambda: (note(f"armed={win.armed}"), shot("armed")))

    def takeoff():
        note(f"Takeoff to {TAKEOFF_ALT} m "
             f"(armed={win.armed}, mode={win.current_mode_name})")
        win.takeoff_alt_edit.setText(TAKEOFF_ALT)
        answer_dialog()
        win.send_takeoff()
    at(68000, takeoff)
    at(76000, lambda: shot("takeoff_climb"))

    # ------------------------------------------------------- flight tracking
    fs = {"auto": False, "leg": 0, "done": False, "qrtl_at": None,
          "landed": False, "start": None, "climb_shot": False}
    target_alt = float(TAKEOFF_ALT)

    def fly():
        alt = win.drone_alt
        lat, lon = win.drone_lat, win.drone_lon
        now = time.time()

        # climb complete -> hand the plan to the vehicle
        if not fs["auto"]:
            if isinstance(alt, (int, float)) and alt >= target_alt * 0.9:
                fs["auto"] = True
                fs["start"] = now
                note(f"AUTO - climb reached {alt:.1f} m, flying the plan")
                win.mav_thread.queue_set_mode(g.FLIGHT_MODE_NUMBERS["AUTO"])
                QTimer.singleShot(2000, lambda: shot("auto_engaged"))
            return

        if fs["done"]:
            # QRTL commanded: watch it down and screenshot the landing
            if not fs["landed"] and win.armed is False:
                fs["landed"] = True
                note(f"DISARMED after landing (alt {alt}, "
                     f"mode {win.current_mode_name})")
                shot("landed_disarmed")
                QTimer.singleShot(4000, finish)
            return

        # advance through the plan by where the aircraft actually is
        if isinstance(lat, (int, float)) and fs["leg"] < len(plan):
            wp = plan[fs["leg"]]
            d = haversine(lat, lon, wp["lat"], wp["lon"])
            if d <= WP_RADIUS_M:
                fs["leg"] += 1
                note(f"waypoint {fs['leg']}/{len(plan)} reached "
                     f"({d:.0f} m, alt {alt:.1f} m, seq={obs.state['seq']})")
                shot(f"waypoint_{fs['leg']}")

        if fs["leg"] >= len(plan):
            fs["done"] = True
            note("plan complete - all waypoints flown; commanding QRTL "
                 "(the plan has no landing item)")
            win.mav_thread.queue_set_mode(g.FLIGHT_MODE_NUMBERS["QRTL"])
            QTimer.singleShot(3000, lambda: shot("qrtl_commanded"))
            return

        if fs["start"] and now - fs["start"] > MAX_FLIGHT_S:
            fs["done"] = True
            note(f"TIMEOUT after {MAX_FLIGHT_S:.0f} s in AUTO at leg "
                 f"{fs['leg']}/{len(plan)} - commanding QRTL")
            shot("flight_timeout")
            win.mav_thread.queue_set_mode(g.FLIGHT_MODE_NUMBERS["QRTL"])

    ft = QTimer()
    ft.timeout.connect(fly)
    ft.start(1000)

    # ------------------------------------------------------------- sampling
    def sample():
        n = len(SAMPLES) + 1
        row = {"n": n, "t": round(time.time() - T0, 1),
               "lat": win.drone_lat, "lon": win.drone_lon,
               "hdg": win.drone_heading, "alt": win.drone_alt,
               "mode": win.current_mode_name, "armed": win.armed,
               "vtol": getattr(win.horizon_widget, "vtol_state", None),
               "leg": fs["leg"],
               "veh": dict(obs.state)}
        SAMPLES.append(row)

        def got(js):
            try:
                row["map"] = json.loads(js) if js else None
            except ValueError:
                row["map"] = js
            m = row.get("map") or {}
            v = row["veh"]
            lat = "None" if row["lat"] is None else f"{row['lat']:.6f}"
            mlat = m.get("lat")
            mlat = "None" if mlat is None else f"{mlat:.6f}"
            print(f"[{row['t']:6.1f}s] gcs={row['mode']}/{row['armed']} "
                  f"alt={row['alt']} veh_lat={lat} map_lat={mlat} "
                  f"trk={m.get('trackpts')} wp={m.get('missionwp')} | "
                  f"VEHICLE {v['mode']}/{v['armed']} seq={v['seq']} "
                  f"alt={v['alt']}", flush=True)

        if win.map_ready:
            win.map_view.page().runJavaScript(PROBE, got)
        else:
            got(None)

    st = QTimer()
    st.timeout.connect(sample)
    st.start(3000)

    def finish():
        shot("final")
        obs.stop()
        out = {
            "plan": plan, "plan_path": PLAN,
            "steps": STEPS, "samples": SAMPLES,
            "vehicle_events": obs.events,
            "vehicle_track": obs.track,
            # The Log tab buffers into _pending_log until its window is
            # first opened, so read both or a run that never opened it
            # looks like it logged nothing.
            "app_log": [list(r) for r in
                        (list(getattr(win, "_pending_log", [])) +
                         list(getattr(win, "_log_records", [])))],
        }
        with open(os.path.join(OUT, "full_flight.json"), "w") as f:
            json.dump(out, f, indent=1)
        note(f"wrote full_flight.json ({len(SAMPLES)} samples, "
             f"{shot_n['i']} shots)")
        app.quit()

    # hard stop, whatever happened
    at(int(float(os.environ.get("RUN_MS", "900000"))), finish)
    app.exec()


if __name__ == "__main__":
    main()
