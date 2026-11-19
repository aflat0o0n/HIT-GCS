#!/usr/bin/env python
"""A companion computer on the vehicle's link must not be taken for the vehicle.

Seen on real hardware: a copter whose link also carried a MAV_TYPE 18
(ONBOARD_CONTROLLER) heartbeat, from the same system ID, showed up in the GCS
as "MAV_TYPE 18: not supported" with mode "Mode(0)". Every flight control was
locked, because the GCS believed every heartbeat with the vehicle's system
ID.

Scenario A: one link carrying two components:
    system 1 / component 191   ONBOARD_CONTROLLER, autopilot INVALID,
                               4 Hz, and it speaks FIRST
    system 1 / component 1     ArduCopter quad in LOITER, 1 Hz, starts 1.5 s later
  -> the GCS must identify a Copter, keep the mode at LOITER, leave Arm
     enabled, address commands to component 1, and log the companion once.

Scenario B: the companion alone, no flight controller:
  -> Connect must fail and name what it heard.

    QT_QPA_PLATFORM=offscreen python tools/companion_heartbeat_check.py

Exit status is the number of failed checks.
"""
import os
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "GCS_Project"))
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

MAV = mavutil.mavlink
PORT = int(os.environ.get("PORT", "57710"))
RESULTS = []


class Link:
    """One TCP link carrying a companion computer and, optionally, an FC."""

    def __init__(self, port, with_fc=True):
        self.with_fc = with_fc
        self.commands = []
        self.running = True
        self.m = mavutil.mavlink_connection(f"tcpin:127.0.0.1:{port}",
                                            source_system=1, source_component=1)
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._tx, daemon=True).start()

    def _as(self, comp, fn):
        self.m.mav.srcComponent = comp
        try:
            fn()
        finally:
            self.m.mav.srcComponent = 1

    def _tx(self):
        t0, n = time.time(), 0
        while self.running:
            n += 1
            try:
                self._as(191, lambda: self.m.mav.heartbeat_send(
                    MAV.MAV_TYPE_ONBOARD_CONTROLLER, MAV.MAV_AUTOPILOT_INVALID,
                    0, 0, MAV.MAV_STATE_ACTIVE))
                if self.with_fc and time.time() - t0 > 1.5 and n % 4 == 0:
                    self.m.mav.heartbeat_send(
                        MAV.MAV_TYPE_QUADROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA,
                        MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 5,   # LOITER
                        MAV.MAV_STATE_STANDBY)
                    self.m.mav.sys_status_send(0, 0, 0, 300, 24600, 81, 98,
                                               0, 0, 0, 0, 0, 0)
            except Exception:
                pass
            time.sleep(0.25)

    def _rx(self):
        while self.running:
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.5)
            except Exception:
                time.sleep(0.1)
                continue
            if msg is None or msg.get_type() != "COMMAND_LONG":
                continue
            if msg.command != MAV.MAV_CMD_SET_MESSAGE_INTERVAL:
                self.commands.append((msg.command, msg.target_system,
                                      msg.target_component))
            self.m.mav.command_ack_send(msg.command, MAV.MAV_RESULT_ACCEPTED)

    def close(self):
        self.running = False
        try:
            self.m.close()
        except Exception:
            pass


def pump(s):
    loop = QEventLoop()
    QTimer.singleShot(int(s * 1000), loop.quit)
    loop.exec()


def wait_for(cond, t):
    end = time.time() + t
    while time.time() < end and not cond():
        pump(0.2)
    return cond()


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}",
          flush=True)


def log_lines(win):
    return [r[2] for r in (list(getattr(win, "_pending_log", []))
                           + list(getattr(win, "_log_records", [])))]


def connect(win, port):
    win.conn_type_combo.setCurrentIndex(1)
    win.ip_edit.setText("127.0.0.1")
    win.port_edit.setText(str(port))
    win.toggle_connection()


def main():
    app = QApplication(sys.argv)
    for fn in ("question", "warning", "information"):
        setattr(QMessageBox, fn, staticmethod(
            lambda *a, **k: QMessageBox.StandardButton.Yes))
    win = g.GroundControlStation()
    win.resize(1500, 900)
    win.show()
    pump(2)

    # ---- A: companion computer + flight controller --------------------
    link = Link(PORT, with_fc=True)
    connect(win, PORT)
    check("A. vehicle identified as a Copter, not MAV_TYPE 18",
          wait_for(lambda: win.detected_vehicle_type == "copter", 30),
          f"detected={win.detected_vehicle_type} family={win.detected_vehicle_family}")
    seen_types, seen_modes = set(), set()
    for _ in range(25):            # 5 s at 4 companion heartbeats a second
        pump(0.2)
        seen_types.add(win.detected_vehicle_type)
        seen_modes.add(win.current_mode_name)
    check("A. identity stays Copter (no flip to the companion)",
          seen_types == {"copter"}, seen_types)
    check("A. mode stays LOITER (never 'Mode(0)')", seen_modes == {"LOITER"}, seen_modes)
    check("A. no 'not supported' warning, Copter controls and Arm enabled",
          not win.interface_mismatch() and win.interface_banner.isHidden()
          and win.arm_btn.isEnabled()
          and all(b.isEnabled() for bs in win.mode_buttons_by_profile["copter"].values()
                  for b in bs), win.vehicle_status_label.text())
    comp_lines = [l for l in log_lines(win) if "ONBOARD_CONTROLLER" in l]
    check("A. companion noted once in the log",
          len(comp_lines) == 1 and "component 191" in comp_lines[0], comp_lines)
    win.send_arm()
    ok = wait_for(lambda: any(c[0] == MAV.MAV_CMD_COMPONENT_ARM_DISARM
                              for c in link.commands), 10)
    arm = [c for c in link.commands if c[0] == MAV.MAV_CMD_COMPONENT_ARM_DISARM]
    check("A. Arm is addressed to the flight controller (system 1, component 1)",
          ok and arm and arm[0][1:] == (1, 1), arm)
    win.toggle_connection()
    link.close()
    pump(1)

    # ---- B: companion computer only ----------------------------------
    link = Link(PORT + 1, with_fc=False)
    connect(win, PORT + 1)
    failed = wait_for(lambda: win.mav_thread is None, 30)
    msg = win.statusBar().currentMessage()
    check("B. with no flight controller, Connect fails and names what it heard",
          failed and "No flight controller heartbeat" in msg
          and "ONBOARD_CONTROLLER" in msg, msg)
    check("B. nothing identified as the vehicle", win.detected_vehicle_type is None)
    link.close()

    win.close()
    bad = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} checks passed")
    return len(bad)


if __name__ == "__main__":
    sys.exit(main())
