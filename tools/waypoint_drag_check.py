#!/usr/bin/env python
"""Drag waypoint rows with a REAL mouse and check the plan AND the table.

QTest cannot drive a Qt drag: QDrag.exec() grabs the pointer and runs a nested
event loop that synthetic events never reach, so a QTest "drag" silently tests
nothing. This drives the pointer with xdotool instead - the X server delivers
the same events an operator's mouse would - and asserts BOTH sides of the
reorder afterwards:

  * self.waypoints, the mission that Write uploads, and
  * wp_table.rowCount(), the mission the operator can see.

Checking only the first is how a row went missing from the table while the
plan still held it: Qt's InternalMove deletes the row it believes it moved,
after this window has already rebuilt the table from self.waypoints.

    sudo apt-get install xdotool
    xvfb-run -a -s "-screen 0 1920x1200x24" python tools/waypoint_drag_check.py

Exits non-zero if any case fails. QT_SCALE_FACTOR is forced to 1 so widget
coordinates are screen pixels, which is what xdotool speaks.

    OUT_DIR=...    where the final screenshot goes
"""
import os
import subprocess
import sys
import threading
import time

# Must be set before the QApplication is built - Qt reads it once.
os.environ["QT_SCALE_FACTOR"] = "1"

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.abspath(os.environ.get("OUT_DIR", "waypoint_drag_check"))
os.makedirs(OUT, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

from PyQt6.QtCore import QTimer                                  # noqa: E402
from PyQt6.QtWidgets import QApplication                         # noqa: E402

from pymavlink import mavutil                                    # noqa: E402

import gcs_frontend_pyqt6 as g                                   # noqa: E402

VTOL_TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF
POINTS = ((33.670, 72.940), (33.672, 72.945),
          (33.674, 72.950), (33.676, 72.955))
RESULTS = []


def settle(seconds):
    """Keep the GUI live while the mouse is being driven from a thread."""
    end = time.time() + seconds
    while time.time() < end:
        QApplication.processEvents()
        time.sleep(0.02)


def xdo(*args):
    """One xdotool call. It talks to the X server, not to Qt."""
    subprocess.run(["xdotool"] + [str(a) for a in args], check=False)


def state(plan):
    return [(g.plan_command_label(w["command"]), round(w["lat"], 3),
             round(float(w.get("param1", 0) or 0), 1))
            for w in plan.waypoints]


def check(name, got, want):
    ok = got == want
    RESULTS.append((name, ok))
    print(("  ok    " if ok else "  FAIL  ") + name, flush=True)
    if not ok:
        print("        got  %s\n        want %s" % (got, want), flush=True)


def check_view(plan, label):
    """The table must show exactly what the plan holds - see the docstring."""
    check(label + " - table shows every waypoint",
          plan.wp_table.rowCount(), len(plan.waypoints))


def drag(plan, from_row, to_row, lower=True):
    """Press on from_row, drag onto to_row, release. Real X11 events.

    `lower` picks which half of the target row is released over, which is what
    decides whether the row lands before or after it.
    """
    table = plan.wp_table
    viewport = table.viewport()
    # Grab by the Latitude cell, named rather than numbered: a column added
    # to the table would otherwise silently move what this picks up.
    col = plan.COL_LAT
    start = table.visualRect(table.model().index(from_row, col))
    target = table.visualRect(table.model().index(to_row, col))
    p0 = viewport.mapToGlobal(start.center())
    if lower:
        y_end = viewport.mapToGlobal(target.bottomLeft()).y() - 3
    else:
        y_end = viewport.mapToGlobal(target.topLeft()).y() + 3

    def worker():
        # Qt needs the press, a few moves past the drag threshold, then the
        # release - all with the event loop running between them.
        time.sleep(0.3)
        xdo("mousemove", p0.x(), p0.y())
        time.sleep(0.2)
        xdo("mousedown", 1)
        time.sleep(0.2)
        for step in range(1, 11):
            xdo("mousemove", p0.x(), p0.y() + (y_end - p0.y()) * step // 10)
            time.sleep(0.07)
        time.sleep(0.3)
        xdo("mouseup", 1)

    threading.Thread(target=worker, daemon=True).start()
    settle(5.0)


def run_cases(win):
    win.open_mission_planner()
    plan = win.mission_planner_window
    plan.move(60, 60)
    plan.show()
    plan.raise_()
    plan.activateWindow()
    settle(5.0)

    def reset():
        plan.waypoints = []
        for i, (lat, lon) in enumerate(POINTS, 1):
            plan.add_waypoint(lat, lon, 20.0 + i * 10)
        settle(1.0)

    reset()
    drag(plan, 0, 2, lower=True)
    check("drag row 1 below row 3",
          [s[1] for s in state(plan)], [33.672, 33.674, 33.67, 33.676])
    check_view(plan, "after moving a row down")

    reset()
    drag(plan, 3, 0, lower=False)
    check("drag row 4 above row 1",
          [s[1] for s in state(plan)], [33.676, 33.67, 33.672, 33.674])
    check_view(plan, "after moving a row up")

    reset()
    before = state(plan)
    drag(plan, 1, 1, lower=False)
    check("drag row 2 onto itself is a no-op", state(plan), before)
    check_view(plan, "after a no-op drag")

    reset()
    combo = plan.wp_table.cellWidget(0, plan.COL_COMMAND)
    combo.setCurrentIndex(combo.findData(VTOL_TAKEOFF))
    plan.waypoints[0]["param1"] = 12.0
    settle(0.8)
    drag(plan, 0, 2, lower=True)
    check("a TAKEOFF row keeps its command and param1 when moved",
          state(plan)[2], ("VTOL_TAKEOFF", 33.67, 12.0))
    check("no waypoint lost", len(plan.waypoints), len(POINTS))
    check_view(plan, "after moving a takeoff")

    plan.grab().save(os.path.join(OUT, "after_drags.png"))


def main():
    app = QApplication(sys.argv)
    win = g.GroundControlStation()
    win.show()
    settle(1.0)

    def go():
        run_cases(win)
        passed = sum(1 for _, ok in RESULTS if ok)
        print("\n%d/%d cases passed" % (passed, len(RESULTS)), flush=True)
        # A MavlinkThread or WebEngine process can outlive app.quit().
        os._exit(0 if passed == len(RESULTS) else 1)

    QTimer.singleShot(4000, go)
    QTimer.singleShot(300000, lambda: os._exit(2))
    app.exec()


if __name__ == "__main__":
    main()
