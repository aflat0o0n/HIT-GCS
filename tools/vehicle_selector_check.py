#!/usr/bin/env python
"""Acceptance check for the header's VTOL / Copter interface selector.

Drives the real GCS window against a fake flight controller that can
identify as either airframe (its HEARTBEAT type and system ID are set per
run) and records every command that reaches it. Checks:

  - Automatic mode opens the interface of the vehicle that connects.
  - Clicking VTOL / Copter switches the Data view at once (panes, top strip,
    horizon profile), without touching the link.
  - A manual choice that does not match the vehicle is a PREVIEW: its flight
    controls are disabled, Arm is locked (Disarm never is), a warning shows,
    and NOTHING reaches the flight controller - not through the GUI, and not
    through mavlink_thread's queue either (the second, send-time check).
  - A matching interface sends the right firmware's mode number
    (Copter LAND = 9, never Plane's QLAND = 20).
  - Manual selection survives a re-dial of the same vehicle, is dropped when
    a different vehicle connects, and AUTO hands control back to detection.
  - Selecting an interface never writes anything to the flight controller.

Headless:

    QT_QPA_PLATFORM=offscreen python tools/vehicle_selector_check.py

Screenshots of each state land in $OUT_DIR (default ./vehicle_selector_check).
Exit status is the number of failed checks.
"""
import os
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
TOOLS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TOOLS)
OUT = os.path.abspath(os.environ.get("OUT_DIR", "vehicle_selector_check"))
os.makedirs(OUT, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")

from pymavlink import mavutil                                   # noqa: E402
from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402

MAV = mavutil.mavlink
PORT_BASE = int(os.environ.get("PORT_BASE", "57620"))


class FakeFC:
    """A flight controller that identifies as `mav_type` and logs commands."""

    def __init__(self, port, mav_type, sysid):
        self.mav_type, self.sysid = mav_type, sysid
        self.commands = []          # ("COMMAND_LONG", cmd, p1, p2) / ("SET_MODE", n)
        self.param_sets = []
        self.running = True
        self.m = mavutil.mavlink_connection(
            f"tcpin:127.0.0.1:{port}", source_system=sysid, source_component=1)
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._tx, daemon=True).start()

    def _tx(self):
        while self.running:
            try:
                self.m.mav.heartbeat_send(
                    self.mav_type, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0,
                    MAV.MAV_STATE_STANDBY)
                self.m.mav.vfr_hud_send(1.0, 0.5, 90, 37, 520.0, -1.4)
                self.m.mav.sys_status_send(0, 0, 0, 300, 24600, 1500, 87,
                                           0, 0, 0, 0, 0, 0)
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
            if msg is None:
                continue
            t = msg.get_type()
            if t == "COMMAND_LONG":
                if msg.command != MAV.MAV_CMD_SET_MESSAGE_INTERVAL:
                    self.commands.append((t, msg.command, msg.param1, msg.param2))
                self.m.mav.command_ack_send(msg.command, MAV.MAV_RESULT_ACCEPTED)
            elif t == "COMMAND_INT":
                self.commands.append((t, msg.command, msg.param1, msg.param2))
                self.m.mav.command_ack_send(msg.command, MAV.MAV_RESULT_ACCEPTED)
            elif t == "SET_MODE":
                self.commands.append((t, msg.custom_mode, 0, 0))
            elif t == "PARAM_SET":
                self.param_sets.append(msg.param_id)

    def flight_commands(self):
        """Everything but the stream setup the Bridge sends on connect."""
        skip = {MAV.MAV_CMD_REQUEST_MESSAGE}
        return [c for c in self.commands if c[1] not in skip]

    def close(self):
        self.running = False
        try:
            self.m.close()
        except Exception:
            pass


RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail and not ok else ''}",
          flush=True)


def pump(seconds):
    loop = QEventLoop()
    QTimer.singleShot(int(seconds * 1000), loop.quit)
    loop.exec()


def wait_for(cond, timeout=10.0):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        pump(0.1)
    return cond()


def shot(win, name):
    win.grab().save(os.path.join(OUT, f"{name}.png"))


def connect(win, port):
    win.conn_type_combo.setCurrentIndex(1)       # Network (TCP)
    win.ip_edit.setText("127.0.0.1")
    win.port_edit.setText(str(port))
    win.toggle_connection()


def disconnect(win):
    if win.mav_thread is not None:
        win.toggle_connection()
    pump(0.5)


def visible_profile(win):
    shown = [p for p, pane in win.actions_panels.items() if not pane.isHidden()]
    return shown[0] if len(shown) == 1 else shown


def main():
    os.environ.setdefault("QT_SCALE_FACTOR", "1")
    app = QApplication(sys.argv)
    # Never block on a modal: answer Yes to every confirmation (the checks
    # are about whether a command can get OUT, not about the dialog).
    for fn in ("question", "warning", "information"):
        setattr(QMessageBox, fn, staticmethod(
            lambda *a, **k: QMessageBox.StandardButton.Yes))
    win = g.GroundControlStation()
    win.resize(1500, 900)
    win.show()
    pump(1.5)

    # ---- 1. start-up ----------------------------------------------------
    check("starts in automatic mode", win.selection_mode == "auto")
    check("starts on the VTOL interface", win.selected_interface == "vtol")
    check("nothing detected before connecting", win.detected_vehicle_type is None)
    check("both selector buttons are in the header",
          all(b.isVisible() for b in win.vehicle_buttons.values()))
    check("no warning without a vehicle", win.interface_banner.isHidden())
    shot(win, "01_startup_vtol")

    # ---- 2. manual switch with nothing connected ------------------------
    win.vehicle_buttons["copter"].click()
    pump(0.3)
    check("Copter click switches immediately (no link)",
          win.selected_interface == "copter" and visible_profile(win) == "copter")
    check("click turns manual mode on", win.selection_mode == "manual")
    check("copter top strip shown",
          win.map_container.flight_box is win.flight_boxes["copter"]
          and not win.flight_boxes["copter"].isHidden()
          and win.flight_boxes["vtol"].isHidden())
    check("horizon drawn for copter", win.horizon_widget.profile == "copter")
    check("map icon follows the interface with no vehicle",
          win.map_glyph() == "copter")
    shot(win, "02_copter_disconnected")

    # ---- 3. a Copter connects: automatic detection ----------------------
    copter = FakeFC(PORT_BASE, MAV.MAV_TYPE_QUADROTOR, sysid=1)
    connect(win, PORT_BASE)
    check("copter identified",
          wait_for(lambda: win.detected_vehicle_type == "copter"),
          win.detected_vehicle_type)
    check("new vehicle -> automatic mode", win.selection_mode == "auto")
    check("automatic opens the Copter interface",
          win.selected_interface == "copter" and visible_profile(win) == "copter")
    check("copter controls enabled",
          all(b.isEnabled() for bs in win.mode_buttons_by_profile["copter"].values()
              for b in bs))
    check("no warning when they match", win.interface_banner.isHidden())
    check("copter VS shown from VFR_HUD climb",
          wait_for(lambda: win.flight_boxes["copter"].value_labels["VS"].text()
                   == "-1.4 m/s"),
          win.flight_boxes["copter"].value_labels["VS"].text())
    check("copter throttle shown",
          win.flight_boxes["copter"].value_labels["Throttle"].text() == "37 %")
    pump(0.5)
    shot(win, "03_copter_connected_auto")

    # A copter mode goes out with Copter's number.
    before = len(copter.flight_commands())
    win.set_flight_mode("LAND", "copter")
    ok = wait_for(lambda: len(copter.flight_commands()) > before, 5)
    sent = copter.flight_commands()[before:]
    check("Copter LAND sends DO_SET_MODE 9",
          ok and sent and sent[0][1] == MAV.MAV_CMD_DO_SET_MODE
          and int(sent[0][3]) == 9, sent)

    # ---- 4. manual VTOL on a Copter: preview, locked --------------------
    pump(1.0)
    before = len(copter.flight_commands())
    params_before = len(copter.param_sets)
    win.vehicle_buttons["vtol"].click()
    pump(0.3)
    pump(0.5)
    check("VTOL click switches immediately (link up)",
          win.selected_interface == "vtol" and visible_profile(win) == "vtol")
    check("link untouched by the switch",
          win.mav_thread is not None and win.detected_vehicle_type == "copter")
    check("mismatch reported", win.interface_mismatch())
    check("warning banner shown", not win.interface_banner.isHidden()
          and "PREVIEW" in win.interface_banner.text(),
          win.interface_banner.text())
    check("selector says so", "Copter detected" in win.vehicle_status_label.text(),
          win.vehicle_status_label.text())
    check("VTOL flight controls disabled",
          not any(b.isEnabled() for bs in win.mode_buttons_by_profile["vtol"].values()
                  for b in bs)
          and not any(w.isEnabled() for w in win.takeoff_buttons["vtol"]))
    check("Arm locked in preview", not win.arm_btn.isEnabled())
    check("map icon still shows the real vehicle (Copter)",
          win.map_glyph() == "copter")
    shot(win, "04_vtol_preview_on_copter")

    # Try every way out: GUI methods (as a stale signal would) and the
    # thread's queue directly (the send-time check).
    win.set_flight_mode("QLAND", "vtol")
    win.send_takeoff("vtol")
    win.send_arm()
    win._send_goto(33.676, 72.951)
    win.mav_thread.queue_set_mode(20, interface="vtol")
    win.mav_thread.queue_takeoff(10, interface="vtol")
    win.mav_thread.queue_arm(True, interface="vtol")
    win.mav_thread.queue_goto(33.676, 72.951, 20, interface="vtol")
    pump(2.0)
    leaked = copter.flight_commands()[before:]
    check("no VTOL command reached the Copter", not leaked, leaked)
    check("selection wrote nothing to the FC", len(copter.param_sets) == params_before)

    # Disarm is never locked.
    win.armed = True
    win._refresh_arm_button()
    check("Disarm stays available in preview",
          win.arm_btn.isEnabled() and win.arm_btn.text() == "Disarm")
    win.armed = False
    win._refresh_arm_button()

    # ---- 5. same vehicle re-dialled: manual kept ------------------------
    win._reset_connection_ui()                     # link dropped...
    check("detection cleared on link loss", win.detected_vehicle_type is None)
    win._on_vehicle_identity({"vehicle": "copter", "sysid": 1,
                              "mav_type": MAV.MAV_TYPE_QUADROTOR})   # ...and back
    check("manual choice kept for the same vehicle",
          win.selection_mode == "manual" and win.selected_interface == "vtol")

    # ---- 6. AUTO returns to detection -----------------------------------
    win.vehicle_auto_btn.click()
    pump(0.3)
    check("AUTO -> automatic mode", win.selection_mode == "auto")
    check("AUTO -> Copter interface again", win.selected_interface == "copter"
          and not win.interface_mismatch())

    # ---- 7. a different vehicle (VTOL) connects -------------------------
    win.vehicle_buttons["copter"].click()          # manual, on the copter
    disconnect(win)
    copter.close()
    vtol = FakeFC(PORT_BASE + 1, MAV.MAV_TYPE_VTOL_QUADROTOR, sysid=2)
    connect(win, PORT_BASE + 1)
    check("VTOL identified",
          wait_for(lambda: win.detected_vehicle_type == "vtol"),
          win.detected_vehicle_type)
    check("different vehicle -> automatic mode", win.selection_mode == "auto")
    check("automatic opens the VTOL interface",
          win.selected_interface == "vtol" and visible_profile(win) == "vtol")
    check("VTOL controls enabled",
          all(b.isEnabled() for bs in win.mode_buttons_by_profile["vtol"].values()
              for b in bs))
    shot(win, "05_vtol_connected_auto")

    # VTOL interface unchanged: QLAND is Plane's 20.
    pump(1.0)
    before = len(vtol.flight_commands())
    win.set_flight_mode("QLAND", "vtol")
    ok = wait_for(lambda: len(vtol.flight_commands()) > before, 5)
    sent = vtol.flight_commands()[before:]
    check("VTOL QLAND still sends DO_SET_MODE 20",
          ok and sent and int(sent[0][3]) == 20, sent)

    # Copter preview on a VTOL
    pump(1.0)
    before = len(vtol.flight_commands())
    win.vehicle_buttons["copter"].click()
    pump(0.3)
    check("Copter preview on a VTOL is locked",
          win.interface_mismatch()
          and not any(b.isEnabled() for bs in win.mode_buttons_by_profile["copter"].values()
                      for b in bs))
    win.set_flight_mode("LAND", "copter")
    win.mav_thread.queue_set_mode(9, interface="copter")
    pump(2.0)
    check("no Copter command reached the VTOL",
          not vtol.flight_commands()[before:], vtol.flight_commands()[before:])
    shot(win, "06_copter_preview_on_vtol")

    # ---- 8. unsupported vehicle -----------------------------------------
    win._on_vehicle_identity({"vehicle": "type_10", "sysid": 3, "mav_type": 10})
    check("rover: no interface may fly it",
          win.detected_vehicle_type == "unsupported" and win.interface_mismatch())
    check("rover: Arm locked", not win.arm_btn.isEnabled())
    shot(win, "07_unsupported_vehicle")

    disconnect(win)
    vtol.close()
    check("disconnect clears detection, keeps controls usable",
          win.detected_vehicle_type is None and not win.interface_mismatch())
    win.close()

    failed = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed;"
          f" screenshots in {OUT}")
    return len(failed)


if __name__ == "__main__":
    sys.exit(main())
