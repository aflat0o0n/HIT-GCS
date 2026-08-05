#!/usr/bin/env python
"""Fly the simulator and check the map marker actually follows the vehicle.

Runs the real GroundControlStation window, presses Connect (its defaults are
already Network TCP 127.0.0.1:5762), and every 3 s reads back, out of the live
Leaflet page rather than out of the Python side:

  * the marker's lat/lon             - is it moving?
  * the .drone-rot transform         - is it rotating to the heading?
  * the <img> naturalWidth/complete  - did assets/vtol.svg really load?
  * the track polyline length        - is the flight path being drawn?

Screenshots of the display go next to the samples, and halfway through the
Plan window is opened so its second marker is checked too.

    python tools/vtol_sim.py &                  # the simulated quadplane
    python tools/map_marker_flight_check.py     # this, against it

On a headless box, wrap it: xvfb-run -a -s "-screen 0 1920x1200x24" python ...

Options come from the environment:
    OUT_DIR   where samples.json and shots/ go   (default ./marker_check)
    RUN_MS    how long to run                    (default 132000, the sortie)
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

OUT = os.path.abspath(os.environ.get("OUT_DIR", "marker_check"))
SHOTS = os.path.join(OUT, "shots")
os.makedirs(SHOTS, exist_ok=True)

from PyQt6.QtCore import QTimer                      # noqa: E402
from PyQt6.QtWidgets import QApplication             # noqa: E402

import gcs_frontend_pyqt6 as g                       # noqa: E402

# Read straight from the page: the Python side believing the aircraft moved
# proves nothing about what the operator is looking at.
PROBE = """
(function () {
  var el = document.querySelector('.drone-rot');
  var img = el ? el.querySelector('img') : null;
  var ll = (typeof MARKER !== 'undefined' && MARKER) ? MARKER.getLatLng() : null;
  return JSON.stringify({
    lat: ll ? ll.lat : null,
    lon: ll ? ll.lng : null,
    rot: el ? el.style.transform : null,
    onscreen: !!el,
    imgsrc: img ? img.getAttribute('src') : null,
    imgloaded: img ? (img.complete && img.naturalWidth > 0) : null,
    imgnat: img ? img.naturalWidth : null,
    trackpts: (typeof pathPoints !== 'undefined') ? pathPoints.length : null
  });
})()
"""
DATA_PROBE = PROBE.replace("MARKER", "marker")
PLAN_PROBE = PROBE.replace("MARKER", "droneMarker")

SAMPLES = []


def main():
    os.environ.setdefault("QT_SCALE_FACTOR", str(g.UI_SCALE))
    app = QApplication(sys.argv)
    win = g.GroundControlStation()
    win.show()

    def connect():
        # The defaults are already Network (TCP) 127.0.0.1:5762 - i.e. Mission
        # Planner's SITL. Override them to test the UDP-forward topology.
        if os.environ.get("CONN_TYPE"):
            win.conn_type_combo.setCurrentIndex(int(os.environ["CONN_TYPE"]))
        if os.environ.get("CONN_IP"):
            win.ip_edit.setText(os.environ["CONN_IP"])
        if os.environ.get("CONN_PORT"):
            win.port_edit.setText(os.environ["CONN_PORT"])
        print(f"[gui] map_ready={win.map_ready} - pressing Connect "
              f"({win.conn_type_combo.currentText()} "
              f"{win.ip_edit.text()}:{win.port_edit.text()})", flush=True)
        win.toggle_connection()

    QTimer.singleShot(6000, connect)
    QTimer.singleShot(48000, win.open_mission_planner)

    def sample():
        n = len(SAMPLES) + 1
        shot = os.path.join(SHOTS, f"t{n:02d}.png")
        app.primaryScreen().grabWindow(0).save(shot)
        row = {"n": n, "t": n * 3, "app_lat": win.drone_lat,
               "app_lon": win.drone_lon, "app_hdg": win.drone_heading,
               "app_alt": win.drone_alt, "mode": win.current_mode_name,
               "armed": win.armed, "shot": os.path.basename(shot)}
        SAMPLES.append(row)

        def got(js):
            try:
                row["data"] = json.loads(js) if js else None
            except ValueError:
                row["data"] = js
            lat = "None" if row["app_lat"] is None else f"{row['app_lat']:.5f}"
            print(f"[t+{row['t']:3d}s] app=({lat},{row['app_lon']}) "
                  f"hdg={row['app_hdg']} alt={row['app_alt']} "
                  f"mode={row['mode']} armed={row['armed']}  "
                  f"map={row.get('data')}", flush=True)

        if win.map_ready:
            win.map_view.page().runJavaScript(DATA_PROBE, got)
        else:
            got(None)
        mp = win.mission_planner_window
        if mp is not None and mp.map_ready:
            mp.map_view.page().runJavaScript(
                PLAN_PROBE, lambda js: print(f"      plan-map={js}", flush=True))

    timer = QTimer()
    timer.timeout.connect(sample)
    timer.start(3000)

    def finish():
        out = os.path.join(OUT, "samples.json")
        with open(out, "w") as fh:
            json.dump(SAMPLES, fh, indent=1)
        print(f"[gui] wrote {out} ({len(SAMPLES)} samples)", flush=True)
        app.quit()

    QTimer.singleShot(int(os.environ.get("RUN_MS", "132000")), finish)
    app.exec()


if __name__ == "__main__":
    main()
