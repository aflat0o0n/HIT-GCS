#!/usr/bin/env python
"""Battery display with and without a flight battery connected.

A flight controller on USB with no pack still runs its battery monitor: the
voltage reads ~0 V, while the current sensor's offset (a few amps) and the
estimated "remaining" percentage (90-100 %) look like real readings. Seen on
real hardware: the GCS showed "Battery 91 %" and "Current 1980 mA" with only
the FC plugged into the PC.

This check stands up a fake flight controller (a quad, MAVLink over TCP) and
drives its SYS_STATUS through four states, checking the top strip, the
horizon and the pre-arm warnings each time:

    1. no battery        0 V,      91 %, 19.8 A   -> all "--", warning
    2. battery plugged   12.6 V,   87 %, 1.5 A    -> real values shown
    3. not measured      65.535 V, -1 %, -1       -> all "--"
    4. unplugged again   0 V,      91 %, 19.8 A   -> all "--" again

    QT_QPA_PLATFORM=offscreen python tools/battery_display_check.py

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
from PyQt6.QtWidgets import QApplication                        # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

MAV = mavutil.mavlink
PORT = int(os.environ.get("PORT", "57690"))
RESULTS = []


class FakeFC:
    """A quad that streams HEARTBEAT and a settable SYS_STATUS."""

    def __init__(self, port):
        self.mv, self.pct, self.ca = 0, 91, 198      # mV, %, centi-amps
        self.running = True
        self.m = mavutil.mavlink_connection(f"tcpin:127.0.0.1:{port}",
                                            source_system=1, source_component=1)
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._tx, daemon=True).start()

    def set(self, mv, pct, ca):
        self.mv, self.pct, self.ca = mv, pct, ca

    def _tx(self):
        while self.running:
            try:
                self.m.mav.heartbeat_send(MAV.MAV_TYPE_QUADROTOR,
                                          MAV.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                          MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                          0, MAV.MAV_STATE_STANDBY)
                self.m.mav.sys_status_send(0, 0, 0, 300, self.mv, self.ca,
                                           self.pct, 0, 0, 0, 0, 0, 0)
            except Exception:
                pass
            time.sleep(0.2)

    def _rx(self):
        while self.running:
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.5)
            except Exception:
                time.sleep(0.1)
                continue
            if msg is not None and msg.get_type() == "COMMAND_LONG":
                self.m.mav.command_ack_send(msg.command, MAV.MAV_RESULT_ACCEPTED)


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


def main():
    app = QApplication(sys.argv)
    fc = FakeFC(PORT)
    win = g.GroundControlStation()
    win.resize(1500, 900)
    win.show()
    pump(2)
    win.conn_type_combo.setCurrentIndex(1)
    win.ip_edit.setText("127.0.0.1")
    win.port_edit.setText(str(PORT))
    win.toggle_connection()
    wait_for(lambda: win.detected_vehicle_type == "copter", 30)
    strip = win.flight_boxes["copter"].value_labels

    def shown():
        return {k: strip[k].text() for k in ("Battery", "Volts", "Current")}

    def no_battery_state(label):
        ok = wait_for(lambda: shown() == {"Battery": "--", "Volts": "--",
                                          "Current": "--"}, 10)
        check(f"{label}: strip shows no battery values", ok, shown())
        check(f"{label}: horizon shows no percentage",
              not isinstance(win.horizon_widget.battery, (int, float)),
              win.horizon_widget.battery)
        warns = win._get_arm_safety_warnings()
        check(f"{label}: pre-arm says no flight battery",
              any("No flight battery detected" in w for w in warns),
              [w for w in warns if "batter" in w.lower()])

    no_battery_state("1. FC on USB, no battery (0 V, 91 %, 19.8 A)")

    fc.set(12600, 87, 150)
    ok = wait_for(lambda: shown() == {"Battery": "87 %", "Volts": "12.6 V",
                                      "Current": "1500 mA"}, 10)
    check("2. battery plugged in (12.6 V): real values shown", ok, shown())
    check("2. battery plugged in: horizon shows 87 %", win.horizon_widget.battery == 87,
          win.horizon_widget.battery)
    warns = win._get_arm_safety_warnings()
    check("2. battery plugged in: no battery pre-arm warning",
          not any("batter" in w.lower() for w in warns),
          [w for w in warns if "batter" in w.lower()])

    fc.set(65535, -1, -1)
    no_battery_state("3. voltage not measured (65.535 V)")

    fc.set(0, 91, 198)
    no_battery_state("4. battery unplugged again (0 V)")

    win.toggle_connection()
    fc.running = False
    pump(0.5)
    win.close()
    failed = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed")
    return len(failed)


if __name__ == "__main__":
    sys.exit(main())
