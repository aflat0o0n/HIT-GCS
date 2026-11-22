#!/usr/bin/env python
"""A position-less TAKEOFF (lat/lon 0, 0) must not be drawn at 0, 0.

A copter's TAKEOFF normally has no position: the swarm upload adds one like
that, and missions read back from a drone carry one. The Plan map used to put
marker 1 at 0, 0 (off West Africa) and run the dashed path line from there to
waypoint 2, right across the map; the Data map drew it too.

Checks, with no vehicle connected:
  1. Plan map: no marker and no path point at 0, 0; the other waypoints are
     drawn with their table numbers (2, 3, 4 ...);
  2. the TAKEOFF row is still in the table;
  3. Data map (after the plan is shown there): same;
  4. a TAKEOFF that DOES carry a position is still drawn;
  5. the mission length ignores the 0, 0 item.

    QT_QPA_PLATFORM=offscreen python tools/takeoff_marker_check.py
"""
import json
import os
import sys

os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "GCS_Project"))

from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication                        # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}", flush=True)


def pump(s):
    loop = QEventLoop()
    QTimer.singleShot(int(s * 1000), loop.quit)
    loop.exec()


def js(view, code):
    box = {}
    view.page().runJavaScript(code, lambda r: box.__setitem__("r", r))
    for _ in range(50):
        if "r" in box:
            break
        pump(0.1)
    return box.get("r")


def wp(lat, lon, alt=20, cmd=16):
    return {"lat": lat, "lon": lon, "alt": alt, "command": cmd, "frame": 3,
            "param1": 0.0, "param2": 0.0, "param3": 0.0, "param4": 0.0}


def main():
    app = QApplication(sys.argv)
    win = g.GroundControlStation()
    win.show()
    pump(2)
    win._switch_tab(1)
    plan = win.mission_planner_window
    for _ in range(100):
        if plan.map_ready and win.map_ready:
            break
        pump(0.2)
    base = (33.675, 72.95)
    plan.waypoints = [wp(0.0, 0.0, 20, 22), wp(base[0] + 0.0002, base[1]),
                      wp(base[0] + 0.0006, base[1]), wp(base[0] + 0.0006, base[1] - 0.0003)]
    plan._refresh_wp_table()
    plan._redraw_markers()
    pump(1)
    marks = json.loads(js(plan.map_view, "JSON.stringify(waypointMarkers.map(function(m){"
                                           "var p=m.getLatLng(); return [m.wpIndex+1, p.lat, p.lng];}))"))
    line = json.loads(js(plan.map_view, "JSON.stringify(waypointLine.getLatLngs().map(function(p){return [p.lat,p.lng];}))"))
    check("1. Plan map: nothing drawn at 0, 0",
          all(abs(m[1]) > 1 for m in marks) and all(abs(p[0]) > 1 for p in line), {"markers": marks, "line": line})
    check("1. Plan map: the waypoints keep their table numbers 2, 3, 4", [m[0] for m in marks] == [2, 3, 4],
          [m[0] for m in marks])
    check("2. the TAKEOFF row is still in the table",
          plan.wp_table.rowCount() == 4 and plan.waypoints[0]["command"] == 22, plan.wp_table.rowCount())

    win.show_mission_waypoints(plan.waypoints)
    pump(1)
    dm = json.loads(js(win.map_view, "JSON.stringify(missionMarkers.map(function(m){var p=m.getLatLng(); return [p.lat,p.lng];}))"))
    check("3. Data map: nothing drawn at 0, 0, three waypoints drawn",
          len(dm) == 3 and all(abs(p[0]) > 1 for p in dm), dm)

    plan.waypoints[0] = wp(base[0] + 0.0001, base[1] + 0.0001, 20, 22)
    plan._refresh_wp_table()
    plan._redraw_markers()
    pump(1)
    marks = json.loads(js(plan.map_view, "JSON.stringify(waypointMarkers.map(function(m){return m.wpIndex+1;}))"))
    check("4. a TAKEOFF with a position is still drawn (marker 1)", marks == [1, 2, 3, 4], marks)

    plan.waypoints[0] = wp(0.0, 0.0, 20, 22)
    metres, legs, _ = g.mission_length_m(plan.waypoints, None)
    check("5. mission length ignores the 0, 0 item", legs == 2 and metres < 200, (round(metres), legs))
    win.close()
    print(f"\ntakeoff marker check: {sum(RESULTS)}/{len(RESULTS)} checks passed", flush=True)
    os._exit(len(RESULTS) - sum(RESULTS))


if __name__ == "__main__":
    main()
