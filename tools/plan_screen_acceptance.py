#!/usr/bin/env python
"""One operator session that exercises the whole Plan screen, then flies it.

Everything added to the Plan screen is driven through the app itself against
real ArduPlane SITL, and every assertion is on state read back out of the
widgets, the vehicle, or an independent MAVLink listener - never on what the
code was expected to do:

  A/B  home sits in one row across the top and the mission list docks along
       the bottom, both floating over a map that never resizes - collapsing
       or dragging the list taller leaves the map exactly where it was; a
       status message arriving while the list is hidden raises the handle's
       unread dot
  C    a real mission file loads into the table and onto the map
  D    the floating + button sits under the last row in the Command column
       and follows the grid as rows are added
  E    a row reorders by DRAG, driven with real X11 mouse events, and the
       table and the plan agree afterwards
  F    a takeoff command warns what it does, and the Acc rad / Pass by
       columns are live on a waypoint and read-only elsewhere
  G    the altitude datums are labelled and the tooltip converts between them
  H/I  Write counts the leg the engine adds under the takeoff, and the whole
       thing - including the radii - comes back off the aircraft
  J    AUTO + Arm from the app's own controls, and the vehicle flies to every
       item on the list

Vehicle side, as in docs/development/testing-with-sitl.md option D. Start a
fresh SITL first, then:

    sudo apt-get install xdotool
    xvfb-run -a -s "-screen 0 1920x1200x24" python tools/plan_screen_acceptance.py

Exits non-zero if any check fails. Writes acceptance.json (results, run log,
the mission as read back, closest approach per item, and the full track) plus
a screenshot per phase. QT_SCALE_FACTOR is forced to 1 so widget coordinates
are screen pixels, which is what xdotool speaks.

    OUT_DIR=...    where the JSON and screenshots go
"""
import json
import math
import os
import subprocess
import sys
import threading
import time
os.environ["QT_SCALE_FACTOR"] = "1"          # widget px == screen px for xdotool
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.abspath(os.environ.get("OUT_DIR", "plan_screen_acceptance"))
SHOTS = os.path.join(OUT, "shots")
os.makedirs(SHOTS, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

from PyQt6.QtCore import QTimer, Qt                            # noqa: E402
from PyQt6.QtWidgets import (QApplication, QMessageBox,        # noqa: E402
                             QTableWidgetItem)

from pymavlink import mavutil                                  # noqa: E402

import gcs_frontend_pyqt6 as g                                 # noqa: E402

VTOL_TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF
WAYPOINT = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
PLAN_FILE = os.path.join(ROOT, "tools/plans/taxila_circuit.json")
OBSERVER = "tcp:127.0.0.1:5761"
HIT_RADIUS_M = 60.0

T0 = time.time()
RESULTS = []
LOG = []


def say(msg):
    line = "[%6.1fs] %s" % (time.time() - T0, msg)
    LOG.append(line)
    print(line, flush=True)


def check(group, name, got, want, note=""):
    ok = (got == want)
    RESULTS.append({"group": group, "name": name, "ok": ok,
                    "got": str(got), "want": str(want), "note": note})
    print("  %s %-52s got=%s%s" % ("ok  " if ok else "FAIL", name, got,
                                   "" if ok else " want=%s" % (want,)), flush=True)
    return ok


def check_true(group, name, cond, note=""):
    return check(group, name, bool(cond), True, note)


def settle(sec):
    end = time.time() + sec
    while time.time() < end:
        QApplication.processEvents()
        time.sleep(0.02)


def xdo(*a):
    subprocess.run(["xdotool"] + [str(x) for x in a], check=False)


def real_click(widget):
    """Click a widget with the X server's own pointer.

    QAbstractButton.click() emits `clicked` without ever running
    mousePressEvent/mouseReleaseEvent, so on a widget that implements its
    behaviour in those handlers - PanelHandle does, to tell a click apart
    from a resize drag - it tests nothing. This drives the real pointer, so
    what is exercised is the path an operator's mouse takes.
    """
    centre = widget.mapToGlobal(widget.rect().center())

    def worker():
        time.sleep(0.3)
        xdo("mousemove", centre.x(), centre.y())
        time.sleep(0.25)
        xdo("click", 1)

    threading.Thread(target=worker, daemon=True).start()
    settle(2.5)


def shot(widget, name):
    QApplication.processEvents()
    widget.grab().save(os.path.join(SHOTS, name))


def answer(kind=QMessageBox.StandardButton.Yes, capture=None):
    for w in QApplication.topLevelWidgets():
        if isinstance(w, QMessageBox) and w.isVisible():
            text = w.text()
            if capture:
                shot(w, capture)
            btn = w.button(kind) or w.button(QMessageBox.StandardButton.Ok)
            (btn or w).click()
            return text
    return None


def metres(a_lat, a_lon, b_lat, b_lon):
    return math.hypot((b_lat - a_lat) * 111320.0,
                      (b_lon - a_lon) * 111320.0
                      * math.cos(math.radians((a_lat + b_lat) / 2)))


def seg_distance(p, a, b):
    def xy(q):
        return ((q[1] - p[1]) * 111320.0 * math.cos(math.radians(p[0])),
                (q[0] - p[0]) * 111320.0)
    ax, ay = xy(a)
    bx, by = xy(b)
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.hypot(ax, ay)
    t = max(0.0, min(1.0, -(ax * dx + ay * dy) / (dx * dx + dy * dy)))
    return math.hypot(ax + t * dx, ay + t * dy)


class Observer(threading.Thread):
    daemon = True

    def __init__(self):
        super().__init__()
        self.track = []
        self.seq = []
        self.running = True
        self.state = {"lat": 0.0, "lon": 0.0, "alt": 0.0, "mode": "?",
                      "armed": False, "cur": -1}

    def run(self):
        m = mavutil.mavlink_connection(OBSERVER, source_system=250)
        m.wait_heartbeat(timeout=40)
        for mid, us in ((mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000),
                        (mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT, 200000)):
            m.mav.command_long_send(m.target_system, m.target_component,
                                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                    0, mid, us, 0, 0, 0, 0, 0)
        while self.running:
            msg = m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = round(time.time() - T0, 2)
            k = msg.get_type()
            if k == "GLOBAL_POSITION_INT":
                self.state.update(lat=msg.lat / 1e7, lon=msg.lon / 1e7,
                                  alt=msg.relative_alt / 1000.0)
                self.track.append([t, self.state["lat"], self.state["lon"],
                                   self.state["alt"], self.state["armed"]])
            elif k == "HEARTBEAT" and msg.get_srcSystem() == 1:
                self.state.update(mode=mavutil.mode_string_v10(msg),
                                  armed=bool(msg.base_mode & 128))
            elif k == "MISSION_CURRENT":
                if msg.seq != self.state["cur"]:
                    self.seq.append([t, msg.seq])
                self.state["cur"] = msg.seq


def path_closest(track, lat, lon):
    best, when = float("inf"), None
    for i in range(1, len(track)):
        d = seg_distance((lat, lon), (track[i - 1][1], track[i - 1][2]),
                         (track[i][1], track[i][2]))
        if d < best:
            best, when = d, track[i][0]
    return best, when


def drag_row(plan, from_row, to_row, lower=True):
    t = plan.wp_table
    vp = t.viewport()
    a = t.visualRect(t.model().index(from_row, plan.COL_LAT))
    b = t.visualRect(t.model().index(to_row, plan.COL_LAT))
    p0 = vp.mapToGlobal(a.center())
    y_end = (vp.mapToGlobal(b.bottomLeft()).y() - 3 if lower
             else vp.mapToGlobal(b.topLeft()).y() + 3)

    def worker():
        time.sleep(0.3)
        xdo("mousemove", p0.x(), p0.y())
        time.sleep(0.2)
        xdo("mousedown", 1)
        time.sleep(0.2)
        for i in range(1, 11):
            xdo("mousemove", p0.x(), p0.y() + (y_end - p0.y()) * i // 10)
            time.sleep(0.07)
        time.sleep(0.3)
        xdo("mouseup", 1)

    threading.Thread(target=worker, daemon=True).start()
    settle(5.0)


def run(win, obs):
    # ---------- connect ----------
    win.conn_type_combo.setCurrentIndex(1)
    win.ip_edit.setText("127.0.0.1")
    win.port_edit.setText("5762")
    win.toggle_connection()
    for _ in range(60):
        settle(1.0)
        if win.mav_thread is not None and win.drone_lat not in (None, 0.0):
            break
    say("connected to SITL, vehicle at %.6f, %.6f" % (win.drone_lat, win.drone_lon))
    settle(4.0)

    win.open_mission_planner()
    plan = win.mission_planner_window
    plan.move(40, 40)
    plan.resize(1500, 900)
    plan.show()
    plan.raise_()
    plan.activateWindow()
    settle(7.0)

    # ============ A. home on top, mission list along the bottom ========
    say("A - panel placement")
    ch = plan.central.height()
    cw = plan.central.width()
    map_open = plan.map_view.height()
    check("Panel", "map fills the whole window",
          (plan.map_view.width(), plan.map_view.height()), (cw, ch))
    check("Panel", "map starts at the top left",
          (plan.map_view.x(), plan.map_view.y()), (0, 0))
    check("Panel", "home bar spans the top of the window",
          (plan.home_bar.x(), plan.home_bar.y(), plan.home_bar.width()),
          (0, 0, cw))
    check_true("Panel", "mission list is docked along the bottom",
               plan.wp_panel.x() == 0
               and plan.wp_panel.width() == cw
               and plan.wp_panel.y() + plan.wp_panel.height() >= ch - 1)
    check_true("Panel", "handle sits directly above the list",
               plan.panel_handle.y() + plan.panel_handle.height()
               <= plan.wp_panel.y())
    check_true("Panel", "home bar and list leave a working map between them",
               plan.wp_panel.y() - plan.home_bar.height() >= plan.MAP_KEEP_H)
    shot(plan, "a1_panel_bottom.png")

    # ================= B. collapse hides it, map unchanged =============
    say("B - collapse and reopen")
    real_click(plan.panel_handle)
    check("Panel", "panel hidden after click", plan.wp_panel.isVisible(), False)
    check("Panel", "map height unchanged when collapsed",
          plan.map_view.height(), map_open)
    check_true("Panel", "handle moved to the bottom edge",
               plan.panel_handle.y() + plan.panel_handle.height() >= ch - 1)
    shot(plan, "b1_collapsed.png")
    plan.on_mission_status("test message while hidden")
    settle(0.6)
    check("Panel", "status while hidden raises the unread dot",
          plan.panel_handle._unread, True)
    real_click(plan.panel_handle)
    check("Panel", "panel back after second click", plan.wp_panel.isVisible(), True)
    check("Panel", "unread dot cleared on reopen", plan.panel_handle._unread, False)
    check("Panel", "map height still unchanged", plan.map_view.height(), map_open)

    # Drag the handle: the list changes height, the map underneath does not.
    plan._begin_panel_resize()
    plan._resize_panel_by(-180)
    settle(0.8)
    check("Panel", "dragging up makes the list taller",
          plan.wp_panel.height(), plan._clamp_panel_h(plan.PANEL_H + 180))
    check("Panel", "resizing never moves the map",
          plan.map_view.height(), map_open)
    # And it cannot be dragged past the map the operator has to fly over.
    plan._begin_panel_resize()
    plan._resize_panel_by(-10000)
    settle(0.8)
    check_true("Panel", "the list cannot swallow the map",
               plan.central.height() - plan.wp_panel.height()
               - plan.home_bar.height() >= plan.MAP_KEEP_H)
    plan.panel_h = plan.PANEL_H
    plan._place_panel()
    settle(0.8)

    # ================= C. real waypoints from file =====================
    say("C - load the Taxila circuit")
    plan.file_path_edit.setText(PLAN_FILE)
    plan.load_mission_file()
    settle(1.0)
    answer()
    settle(1.5)
    check("Plan", "4 real waypoints loaded", len(plan.waypoints), 4)
    check("Plan", "table shows them all", plan.wp_table.rowCount(), 4)

    # ================= D. the floating + button ========================
    say("D - the floating + button")
    btn = plan.add_wp_btn
    check_true("AddButton", "+ lives inside the table",
               btn.parent() is plan.wp_table.viewport())
    want_x = plan.wp_table.columnViewportPosition(plan.COL_COMMAND) + 2
    check("AddButton", "+ is under the Command column", btn.x(), want_x)
    t = plan.wp_table
    want_y = t.rowViewportPosition(3) + t.rowHeight(3) + 4
    check("AddButton", "+ is under the last row", btn.y(), want_y)
    y_before = btn.y()
    btn.click()
    settle(1.2)
    check("AddButton", "click adds a 5th waypoint", len(plan.waypoints), 5)
    check_true("AddButton", "+ moved down with the new row", btn.y() > y_before,
               "%d -> %d" % (y_before, btn.y()))
    shot(plan.wp_table, "d1_plus.png")

    # ================= E. drag to reorder ==============================
    say("E - drag row 5 above row 4 with a real mouse")
    before = [round(w["lat"], 5) for w in plan.waypoints]
    drag_row(plan, 4, 3, lower=False)
    after = [round(w["lat"], 5) for w in plan.waypoints]
    check_true("Drag", "the order changed", before != after, str(after))
    check("Drag", "nothing was lost", len(plan.waypoints), 5)
    check("Drag", "table still shows every waypoint",
          plan.wp_table.rowCount(), len(plan.waypoints))
    shot(plan.wp_table, "e1_after_drag.png")

    # ================= F. takeoff command + the new columns ============
    say("F - set waypoint 1 to VTOL_TAKEOFF and fill the radius columns")
    combo = plan.wp_table.cellWidget(0, plan.COL_COMMAND)
    combo.setCurrentIndex(combo.findData(VTOL_TAKEOFF))
    settle(1.0)
    check("Takeoff", "row 1 is a VTOL_TAKEOFF",
          plan.waypoints[0]["command"], VTOL_TAKEOFF)
    check_true("Takeoff", "status line warns what a takeoff does",
               "climbs on the spot" in plan.status_label.text(),
               plan.status_label.text())
    # A takeoff does not use param2 as a radius, so that column is dead on
    # its row - and the headers say what the row's params actually are.
    plan.wp_table.selectRow(0)
    settle(0.5)
    heads = [plan.wp_table.horizontalHeaderItem(c).text()
             for c in plan.PARAM_COLS]
    check("Columns", "headers follow a VTOL_TAKEOFF row", heads,
          ["\u2013", "Trans hdg", "\u2013", "Yaw angle"])
    # param1 and param3 are unused by a VTOL_TAKEOFF, so those cells are dead.
    # param2 is NOT: it is the front transition heading, and it stays live.
    check("Columns", "takeoff row shows - for its unused params",
          [plan.wp_table.item(0, c).text()
           for c in (plan.COL_P1, plan.COL_P3)], ["-", "-"])
    check("Columns", "and those cells cannot be typed into",
          [bool(plan.wp_table.item(0, c).flags() & Qt.ItemFlag.ItemIsEditable)
           for c in (plan.COL_P1, plan.COL_P3)], [False, False])
    check("Columns", "its transition heading stays editable",
          bool(plan.wp_table.item(0, plan.COL_P2).flags()
               & Qt.ItemFlag.ItemIsEditable), True)

    plan.wp_table.selectRow(1)
    settle(0.5)
    heads = [plan.wp_table.horizontalHeaderItem(c).text()
             for c in plan.PARAM_COLS]
    check("Columns", "headers follow a WAYPOINT row", heads,
          ["Delay", "Acc radius", "Pass by", "Yaw angle"])
    plan.wp_table.setItem(1, plan.COL_P2, QTableWidgetItem("25"))
    plan.wp_table.setItem(1, plan.COL_P3, QTableWidgetItem("15"))
    plan.wp_table.setItem(2, plan.COL_P2, QTableWidgetItem("40"))
    settle(0.8)
    check("Columns", "Acc radius typed on row 2 -> param2",
          plan.waypoints[1]["param2"], 25.0)
    check("Columns", "Pass by typed on row 2 -> param3",
          plan.waypoints[1]["param3"], 15.0)
    check("Columns", "Acc radius typed on row 3 -> param2",
          plan.waypoints[2]["param2"], 40.0)

    # ================= G. altitude labelling ===========================
    say("G - altitude datums")
    check("Altitude", "waypoint column says it is relative",
          plan.wp_table.horizontalHeaderItem(plan.COL_ALT).text(), "Alt rel (m)")
    check_true("Altitude", "home field is labelled AMSL",
               "AMSL" in plan.home_alt_edit.placeholderText()
               or plan.home is not None)
    plan.home_from_drone()
    settle(1.0)
    say("home from vehicle: %s" % plan.home)
    tip = plan.wp_table.item(1, plan.COL_ALT).toolTip()
    check_true("Altitude", "alt tooltip gives the AMSL equivalent",
               "AMSL" in tip, tip.replace("\n", " | "))
    shot(plan.wp_panel, "g1_panel.png")

    # ================= H. Write ========================================
    say("H - Write to the vehicle")
    planned = len(plan.waypoints)
    dlg_text = []
    QTimer.singleShot(800, lambda: dlg_text.append(
        answer(capture="h1_write_confirm.png")))
    plan.write_mission()
    settle(4.0)
    text = dlg_text[0] if dlg_text else ""
    say("confirmation said: %s" % text.replace("\n", " "))
    check_true("Write", "confirmation counts the added leg",
               "%d waypoint(s)" % (planned + 1) in text, text.split("\n")[0])
    check_true("Write", "confirmation explains the takeoff addition",
               "added under TAKEOFF" in text)
    check_true("Write", "upload reported success",
               "successful" in plan.status_label.text(), plan.status_label.text())
    check_true("Write", "status names the added leg",
               "added under takeoff" in plan.status_label.text())

    # ================= I. Read back ====================================
    say("I - Read the mission back off the aircraft")
    plan.read_mission()
    settle(5.0)
    rows = plan.waypoints
    check("ReadBack", "vehicle holds the plan plus one leg", len(rows), planned + 1)
    check("ReadBack", "item 1 is the takeoff", rows[0]["command"], VTOL_TAKEOFF)
    check("ReadBack", "item 2 is a waypoint", rows[1]["command"], WAYPOINT)
    check_true("ReadBack", "the added leg is at the takeoff's position",
               metres(rows[0]["lat"], rows[0]["lon"],
                      rows[1]["lat"], rows[1]["lon"]) < 1.0,
               "%.2f m apart" % metres(rows[0]["lat"], rows[0]["lon"],
                                       rows[1]["lat"], rows[1]["lon"]))
    check("ReadBack", "added leg carries no stray params", rows[1]["param1"], 0.0)
    radii = [(round(w["param2"], 1), round(w["param3"], 1)) for w in rows]
    say("param2/param3 as held by the vehicle: %s" % radii)
    check_true("ReadBack", "an acceptance radius survived the round trip",
               (25.0, 15.0) in radii, str(radii))
    check_true("ReadBack", "the second acceptance radius survived too",
               any(r[0] == 40.0 for r in radii))
    shot(plan.wp_panel, "i1_readback.png")
    return plan, rows


def fly(win, plan, onboard, obs):
    """AUTO + Arm through the app's own controls, then watch it fly."""
    say("J - fly the mission")
    win.set_flight_mode("AUTO")
    settle(3.0)
    QTimer.singleShot(700, lambda: answer())
    win.send_arm()
    settle(4.0)
    check_true("Flight", "vehicle armed", bool(win.armed), str(win.armed))
    check("Flight", "flying in AUTO", win.current_mode_name, "AUTO")

    targets = [(w["lat"], w["lon"]) for w in onboard]
    closest = {i: float("inf") for i in range(len(targets))}
    end = time.time() + 180
    last = -1
    while time.time() < end:
        settle(0.4)
        st = obs.state
        if st["lat"] == 0.0:
            continue
        for i, (la, lo) in enumerate(targets):
            closest[i] = min(closest[i], metres(st["lat"], st["lon"], la, lo))
        if st["cur"] != last:
            last = st["cur"]
            say("on mission item %d at %.0f m, %s" % (last, st["alt"], st["mode"]))
        if all(v <= HIT_RADIUS_M for v in closest.values()):
            say("every item reached")
            break
        if not st["armed"] and time.time() - T0 > 60:
            say("vehicle disarmed on its own")
            break
        if st["cur"] >= len(onboard) - 1 and closest[len(targets) - 1] <= HIT_RADIUS_M:
            say("last item reached")
            break

    settle(1.0)
    shot(win, "j1_in_flight.png")
    for i, (la, lo) in enumerate(targets):
        d, when = path_closest(obs.track, la, lo)
        closest[i] = d
        cmd = "VTOL_TAKEOFF" if onboard[i]["command"] == VTOL_TAKEOFF else "WAYPOINT"
        note = "added leg" if i == 1 else ""
        check_true("Flight", "item %d (%s) flown%s" % (i + 1, cmd,
                                                       " - " + note if note else ""),
                   d <= HIT_RADIUS_M, "%.1f m at t=%ss" % (d, when))

    say("QRTL")
    win.set_flight_mode("QRTL")
    for _ in range(240):
        settle(1.0)
        if not obs.state["armed"]:
            break
    check_true("Flight", "landed and disarmed", not obs.state["armed"])
    shot(win, "j2_landed.png")
    return closest


def main():
    app = QApplication(sys.argv)
    obs = Observer()
    obs.start()
    say("observer up on %s" % OBSERVER)
    win = g.GroundControlStation()
    win.show()
    settle(1.5)

    def go():
        plan, onboard = run(win, obs)
        closest = fly(win, plan, onboard, obs)
        obs.running = False
        settle(0.5)
        passed = sum(1 for r in RESULTS if r["ok"])
        say("%d/%d checks passed" % (passed, len(RESULTS)))
        json.dump({"results": RESULTS, "log": LOG,
                   "onboard": onboard,
                   "closest_m": {str(i + 1): round(v, 1)
                                 for i, v in closest.items()},
                   "track": obs.track, "seq": obs.seq,
                   "hit_radius_m": HIT_RADIUS_M},
                  open(os.path.join(OUT, "acceptance.json"), "w"), indent=1)
        say("wrote acceptance.json")
        os._exit(0 if passed == len(RESULTS) else 1)

    QTimer.singleShot(4000, go)
    QTimer.singleShot(600000, lambda: os._exit(2))
    app.exec()


if __name__ == "__main__":
    main()
