#!/usr/bin/env python
"""Fly a real mission on real ArduPlane SITL, through the GCS's own UI.

Unlike vtol_sim.py, this talks to the genuine ArduPlane firmware - the same
code Mission Planner's SITL runs - so mission upload, mode changes and flight
behaviour are the vehicle's, not a script's. Get a SITL binary with:

    curl -o arduplane \\
      https://firmware.ardupilot.org/Plane/stable/SITL_x86_64_linux_gnu/arduplane
    curl -O https://raw.githubusercontent.com/ArduPilot/ardupilot/master/\\
Tools/autotest/default_params/quadplane.parm
    printf 'Q_GUIDED_MODE 1\\nQ_RTL_MODE 1\\n' >> quadplane.parm
    chmod +x arduplane
    ./arduplane --model quadplane --home 33.675,72.95,520,0 \\
        --defaults quadplane.parm --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2

SERIAL2 lands on TCP 5762, the port Mission Planner's SITL exposes and the one
the GCS's Connect defaults point at.

This then drives the operator flow by pressing the app's actual controls, with
the modal confirmations answered the way an operator would:

  Connect -> Plan window -> Load Mission -> Write -> Read back
          -> GUIDED -> Arm -> Takeoff (VTOL) -> AUTO -> fly the plan -> QRTL

Every 3 s it samples the marker straight out of the Leaflet page and the
vehicle state out of the app, and screenshots the display.

    PLAN=tools/plans/taxila_circuit.json  the mission to fly
    OUT_DIR=...                           where samples and shots go
    RUN_MS / QRTL_MS                      run length, when to force QRTL
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.abspath(os.environ.get("OUT_DIR", "mission_run"))
SHOTS = os.path.join(OUT, "shots")
os.makedirs(SHOTS, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

from PyQt6.QtCore import QTimer                                  # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox            # noqa: E402

import gcs_frontend_pyqt6 as g                                   # noqa: E402

PLAN = os.path.abspath(os.environ.get(
    "PLAN", os.path.join(HERE, "plans", "taxila_circuit.json")))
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
LOG = []


def note(msg):
    LOG.append(msg)
    print(f"[step] {msg}", flush=True)


def answer_dialog(app, accept=True):
    """Click Yes on whatever confirmation is up - the operator's answer."""
    def _go():
        w = app.activeModalWidget()
        if isinstance(w, QMessageBox):
            btn = (w.button(QMessageBox.StandardButton.Yes) if accept
                   else w.button(QMessageBox.StandardButton.No))
            if btn is not None:
                btn.click()
                note(f"confirmed dialog: {w.text().splitlines()[0][:60]}")
    QTimer.singleShot(400, _go)


def main():
    os.environ.setdefault("QT_SCALE_FACTOR", str(g.UI_SCALE))
    app = QApplication(sys.argv)
    win = g.GroundControlStation()
    win.show()

    def at(ms, fn):
        QTimer.singleShot(ms, fn)

    # ---- connect to SITL on the Mission Planner port
    def connect():
        # CONN_PORT points the GCS at tools/flaky_link.py instead of straight
        # at SITL, so the link can be cut mid-flight.
        if os.environ.get("CONN_PORT"):
            win.port_edit.setText(os.environ["CONN_PORT"])
        note(f"Connect ({win.conn_type_combo.currentText()} "
             f"{win.ip_edit.text()}:{win.port_edit.text()})")
        win.toggle_connection()
    at(6000, connect)

    # ---- load the plan into the Plan window and write it to the vehicle
    def plan_window():
        note("open Plan window")
        win.open_mission_planner()
    at(20000, plan_window)

    def load_plan():
        mp = win.mission_planner_window
        mp.file_path_edit.setText(PLAN)
        mp.load_mission_file()
        note(f"Load Mission -> {mp.status_label.text()}")
    at(24000, load_plan)

    def write_plan():
        mp = win.mission_planner_window
        answer_dialog(app)
        mp.write_mission()
        note("Write pressed")
    at(28000, write_plan)

    def read_back():
        mp = win.mission_planner_window
        mp.read_mission()
        note("Read pressed (verifying what the vehicle stored)")
    at(40000, read_back)

    def report_readback():
        mp = win.mission_planner_window
        note(f"readback: {len(mp.waypoints)} wp - {mp.status_label.text()}")
    at(48000, report_readback)

    # ---- arm, VTOL takeoff, then AUTO to fly the plan
    # No mode button here on purpose: Takeoff switches to GUIDED itself, so
    # this exercises the operator flow of arm-then-takeoff straight from
    # whatever mode the vehicle booted in.
    def arm():
        note(f"Arm (mode={win.current_mode_name})")
        answer_dialog(app)
        win.toggle_arm()
    at(58000, arm)

    def takeoff():
        note(f"Takeoff pressed (armed={win.armed}, mode={win.current_mode_name})")
        # No altitude set here and no answer_dialog: Takeoff no longer asks,
        # and it sends a zero altitude - the GCS commands no climb height.
        win.send_takeoff()
    at(66000, takeoff)

    state = {"auto": False}

    def maybe_auto():
        """Switch to AUTO once the VTOL climb has reached height."""
        if state["auto"]:
            return
        alt = win.drone_alt
        if isinstance(alt, (int, float)) and alt >= 45:
            state["auto"] = True
            note(f"AUTO - climb reached {alt:.1f} m, flying the plan")
            win.mav_thread.queue_set_mode(g.FLIGHT_MODE_NUMBERS["AUTO"])
    climb_timer = QTimer()
    climb_timer.timeout.connect(maybe_auto)
    climb_timer.start(2000)

    def qrtl():
        note(f"QRTL (alt {win.drone_alt}, mode {win.current_mode_name})")
        win.mav_thread.queue_set_mode(g.FLIGHT_MODE_NUMBERS["QRTL"])
    at(int(os.environ.get("QRTL_MS", "300000")), qrtl)

    # ---- sampling
    def sample():
        n = len(SAMPLES) + 1
        shot = os.path.join(SHOTS, f"t{n:03d}.png")
        app.primaryScreen().grabWindow(0).save(shot)
        row = {"n": n, "t": n * 3, "lat": win.drone_lat, "lon": win.drone_lon,
               "hdg": win.drone_heading, "alt": win.drone_alt,
               "mode": win.current_mode_name, "armed": win.armed,
               "shot": os.path.basename(shot)}
        SAMPLES.append(row)

        def got(js):
            try:
                row["map"] = json.loads(js) if js else None
            except ValueError:
                row["map"] = js
            m = row.get("map") or {}
            lat = "None" if row["lat"] is None else f"{row['lat']:.6f}"
            lon = "None" if row["lon"] is None else f"{row['lon']:.6f}"
            print(f"[t+{row['t']:3d}s] {row['mode']} armed={row['armed']} "
                  f"alt={row['alt']} veh=({lat},{lon}) "
                  f"map=({m.get('lat')},{m.get('lon')}) {m.get('rot')} "
                  f"wp={m.get('missionwp')} trk={m.get('trackpts')}", flush=True)

        if win.map_ready:
            win.map_view.page().runJavaScript(PROBE, got)
        else:
            got(None)

    t = QTimer()
    t.timeout.connect(sample)
    t.start(3000)

    def finish():
        json.dump({"samples": SAMPLES, "log": LOG},
                  open(os.path.join(OUT, "mission_run.json"), "w"), indent=1)
        note(f"wrote mission_run.json ({len(SAMPLES)} samples)")
        app.quit()
    at(int(os.environ.get("RUN_MS", "360000")), finish)
    app.exec()


if __name__ == "__main__":
    main()
