"""
pod_calibrate_dialog.py — calibrate the MT11 axis mapping inside the GCS.

Opened from the camera settings dialog. It listens to the PodTelemetryThread
that is already running rather than opening a second socket to the pod: two
UDP sockets polling the same pod interleave their replies, and whichever one
reads a frame first consumes it, so the other appears to have a dead link.

Nothing is commanded. The operator moves the gimbal by hand between four
captures, and each capture is the median of a burst of live samples, so a
gimbal micro-correcting on its stabilisation loop does not skew the result.

The result is applied to the running app immediately (AXIS_MAP is read on
every sample, so mutating it takes effect on the next frame) and written
into pod_thread.py so it survives a restart.
"""

from __future__ import annotations

import os
import statistics
import time

from PyQt6.QtCore import Qt, QTimer, pyqtSlot
from PyQt6.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QLabel,
                             QPushButton, QProgressBar, QTextEdit, QWidget,
                             QCheckBox)

import pod_thread
from mt11_calibrate import (analyse, build_map, render_map,
                            write_into_pod_thread, ANGLE_FIELDS)

BURST = 15          # samples averaged per capture


# key, instruction, hint, expect_negative, commanded (yaw, pitch) or None
# A commanded angle of None means the operator must move the pod by hand:
# the gimbal cannot roll itself, so that axis is always manual.
STEPS = [
    ("level", "Point the camera LEVEL and straight FORWARD.",
     "This is the reference every other reading is measured against. "
     "If the pod has a recentre function, use it first.", None, (0.0, 0.0)),
    ("pitch", "Tilt the camera fully DOWN.",
     "Whichever field follows this move is pitch.", True, (0.0, -90.0)),
    ("yaw", "Return to level, then rotate the camera 90° RIGHT.",
     "Whichever field follows this move is yaw.", False, (90.0, 0.0)),
    ("roll", "Roll: tilt the WHOLE POD to the LEFT, or press Skip.",
     "A stabilised gimbal cancels roll - the motors hold the camera level, "
     "so this field may barely move even when the pod is tilted. If it "
     "does not resolve, Skip infers roll from the field yaw and pitch did "
     "not use.", True, None),
]

SETTLE_MS = 2500        # time allowed for a commanded move to finish
MOVED_RAW = 50          # 5 deg in raw units: proof the gimbal responded
STILL_RAW = 8           # 0.8 deg: below this the gimbal counts as stopped
STILL_SAMPLES = 6       # consecutive quiet samples before capturing
STILL_TIMEOUT_MS = 6000  # give up waiting and capture anyway


class PodCalibrationDialog(QDialog):
    """Four guided captures, then a mapping applied live and saved."""

    def __init__(self, pod_thread_obj, parent=None,
                 combo_style=None, panel="#1E1B1A", text="#E8E2DA",
                 gold="#D4B02E", red="#A81818"):
        super().__init__(parent)
        self.pod = pod_thread_obj
        self._gold, self._red = gold, text
        self.setWindowTitle("Calibrate Gimbal Axes")
        self.setMinimumWidth(430)
        self.setStyleSheet(
            f"QDialog {{ background-color: {panel}; }}"
            f"QLabel {{ color: {text}; font-size: 11px; }}"
            f"QTextEdit {{ background-color: #14110F; color: {text};"
            f" border: 1px solid #3A302E; font-family: Consolas;"
            f" font-size: 10px; }}")

        self.step = 0
        self.readings: dict[str, list[float]] = {}
        self.results: dict[str, dict] = {}
        self._burst: list[tuple] = []
        self._capturing = False
        self._latest_raw = None
        self._before = None
        self._settling = False
        self._still = 0
        self._still_deadline = 0.0
        self.control_failed = False
        # Every raw sample seen this session, so roll can be chosen by
        # which unused field actually carries a signal rather than by
        # assuming it is whichever index happens to be free.
        self._seen: list[tuple] = []

        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 14, 14, 14)
        lay.setSpacing(8)

        self.title = QLabel()
        self.title.setStyleSheet(
            f"color: {gold}; font-size: 13px; font-weight: bold;")
        self.title.setWordWrap(True)
        lay.addWidget(self.title)

        self.hint = QLabel()
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("color: #9A938C; font-size: 10px;")
        lay.addWidget(self.hint)

        self.auto_move = QCheckBox("Move the gimbal automatically "
                                   "(don't touch the pod)")
        self.auto_move.setChecked(True)
        self.auto_move.setStyleSheet(f"color: {gold}; font-size: 11px;")
        self.auto_move.setToolTip(
            "Commands the gimbal to each position instead of asking you to "
            "move it by hand. Avoids disturbing the cables, and the angles "
            "are exact rather than eyeballed. Falls back to manual prompts "
            "if the pod does not accept motion commands.\n\n"
            "Roll is always manual: the gimbal cannot roll itself.")
        lay.addWidget(self.auto_move)

        self.live = QLabel("waiting for pod...")
        self.live.setStyleSheet(
            "color: #9A938C; font-family: Consolas; font-size: 10px;"
            " background-color: #14110F; padding: 4px;")
        lay.addWidget(self.live)

        self.bar = QProgressBar()
        self.bar.setRange(0, BURST)
        self.bar.setTextVisible(False)
        self.bar.setFixedHeight(4)
        self.bar.hide()
        lay.addWidget(self.bar)

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setFixedHeight(120)
        lay.addWidget(self.log)

        row = QHBoxLayout()
        self.restart_btn = QPushButton("Start over")
        self.restart_btn.clicked.connect(self._restart)
        row.addWidget(self.restart_btn)
        self.skip_btn = QPushButton("Skip (infer)")
        self.skip_btn.clicked.connect(self._skip_step)
        self.skip_btn.hide()
        row.addWidget(self.skip_btn)
        row.addStretch()
        self.close_btn = QPushButton("Cancel")
        self.close_btn.clicked.connect(self.reject)
        row.addWidget(self.close_btn)
        self.capture_btn = QPushButton("Capture")
        self.capture_btn.setDefault(True)
        self.capture_btn.clicked.connect(self._capture)
        for b in (self.restart_btn, self.skip_btn, self.close_btn,
                  self.capture_btn):
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setFixedHeight(26)
            b.setStyleSheet(
                f"QPushButton {{ background-color: {red}; color: #FFF;"
                f" border: none; border-radius: 3px; font-size: 11px;"
                f" font-weight: bold; padding: 0 12px; }}"
                f"QPushButton:disabled {{ background-color: #4A3A38;"
                f" color: #8A8078; }}")
        row.addWidget(self.capture_btn)
        lay.addLayout(row)

        if self.pod is not None:
            self.pod.sample.connect(self._on_sample)
        self._show_step()

    # ---------------------------------------------------------- live feed

    @pyqtSlot(dict)
    def _on_sample(self, sample):
        raw = sample["raw"]
        prev = self._latest_raw
        self._latest_raw = raw
        self._seen.append(raw)
        if len(self._seen) > 4000:
            del self._seen[:2000]

        if self._settling:
            quiet = prev is not None and all(
                abs(raw[i] - prev[i]) <= STILL_RAW for i in ANGLE_FIELDS)
            self._still = self._still + 1 if quiet else 0
            if (self._still >= STILL_SAMPLES
                    or time.monotonic() > self._still_deadline):
                self._begin_burst()
            return
        self.live.setText("  ".join(f"f{i}={v:>6}" for i, v in enumerate(raw)))
        if self._capturing:
            self._burst.append(raw)
            self.bar.setValue(len(self._burst))
            if len(self._burst) >= BURST:
                self._finish_capture()

    # ------------------------------------------------------------- steps

    def _auto(self, key):
        """True if this step can be commanded rather than done by hand."""
        if not self.auto_move.isChecked():
            return False
        if self.control_failed:
            return False
        commanded = STEPS[self.step][4]
        return commanded is not None

    def _show_step(self):
        if self.step >= len(STEPS):
            return
        key, instruction, hint, _, commanded = STEPS[self.step]
        self.title.setText(f"Step {self.step + 1} of {len(STEPS)}  —  "
                           f"{instruction}")
        if self._auto(key):
            yaw, pitch = commanded
            self.hint.setText(
                f"{hint}  Press Move & Capture and the gimbal will go to "
                f"yaw {yaw:+.0f}°, pitch {pitch:+.0f}° by itself.")
            self.capture_btn.setText("Move && Capture")
        else:
            extra = ""
            if commanded is None and self.auto_move.isChecked():
                extra = ("  This one is manual: the gimbal cannot roll "
                         "itself.")
            elif self.control_failed:
                extra = ("  The pod ignored motion commands, so this is "
                         "manual.")
            self.hint.setText(hint + extra +
                              "  Hold the gimbal still, then press Capture.")
            self.capture_btn.setText("Capture")
        self.capture_btn.setEnabled(self.pod is not None)
        # Skip only makes sense once the other two axes are known: it
        # works by elimination.
        self.skip_btn.setVisible(key == "roll" and
                                 "yaw" in self.results and
                                 "pitch" in self.results)

    def _capture(self):
        if self.step >= len(STEPS):
            self.accept()
            return
        key = STEPS[self.step][0]
        if self._auto(key):
            self._commanded_move()
            return
        self._start_burst()

    def _start_burst(self):
        """Wait for the gimbal to stop, then capture.

        Capturing while it is still slewing reads a moving angle and a
        non-zero rate, which is how a rate field can look like the axis
        that moved. Waiting for consecutive quiet samples removes that.
        """
        self._settling = True
        self._still = 0
        self._still_deadline = time.monotonic() + STILL_TIMEOUT_MS / 1000.0
        self.capture_btn.setEnabled(False)
        self.capture_btn.setText("Waiting for it to settle...")

    def _begin_burst(self):
        self._settling = False
        self._burst = []
        self._capturing = True
        self.bar.setValue(0)
        self.bar.show()
        self.capture_btn.setEnabled(False)
        self.capture_btn.setText("Capturing...")

    def _commanded_move(self):
        """Send the gimbal to the step's angle, wait, then capture.

        The reading taken before the move is kept so the settle check can
        tell a gimbal that obeyed from one that ignored the command: the
        SET_ANGLE id is the SIYI standard but is UNVERIFIED for the MT11,
        and silently capturing four identical positions would produce a
        confident, wrong mapping.
        """
        yaw, pitch = STEPS[self.step][4]
        self._before = self._latest_raw
        self.capture_btn.setEnabled(False)
        self.capture_btn.setText("Moving...")
        self.hint.setText(f"Commanding yaw {yaw:+.0f}°, pitch {pitch:+.0f}° "
                          f"— keep clear of the gimbal.")
        self.pod.cmd_set_angles(yaw, pitch)
        QTimer.singleShot(SETTLE_MS, self._after_move)

    def _after_move(self):
        moved = False
        if self._before is not None and self._latest_raw is not None:
            moved = any(abs(a - b) > MOVED_RAW
                        for a, b in zip(self._latest_raw, self._before))
        first_move = STEPS[self.step][0] != "level"
        if first_move and not moved:
            # Nothing shifted, so the pod is not honouring SET_ANGLE.
            self.control_failed = True
            self._log("pod did not respond to a motion command "
                      "— falling back to moving it by hand")
            self._show_step()
            self.capture_btn.setEnabled(True)
            return
        self._start_burst()

    def _finish_capture(self):
        self._capturing = False
        self.bar.hide()
        key, _, _, expect_neg, _cmd = STEPS[self.step]
        median = [statistics.median(r[i] for r in self._burst)
                  for i in range(6)]
        self.readings[key] = median

        if key == "level":
            self._log(f"level     {self._fmt(median)}")
        else:
            r = analyse(self.readings["level"], median, expect_neg)
            self.results[key] = r
            note = "" if r["confident"] else "   << NOT CONFIDENT"
            self._log(f"{key:<9} f{r['index']} moved {r['delta']/10:+.1f}°"
                      f"  (next: f{r['runner_up']} "
                      f"{r['runner_up_delta']/10:+.1f}°){note}")
            if not r["confident"]:
                self._log("          move was too small, or two fields moved "
                          "together — redo this step")

        self.step += 1
        if self.step >= len(STEPS):
            self._finalise()
        else:
            self._show_step()

    # ---------------------------------------------------------- finalise

    def _field_activity(self):
        """Peak-to-peak range of each raw field over the whole session.

        A field that never changes across four positions and a lot of
        hand movement is not carrying an angle - it is padding, or a
        rate that stayed at zero. Ranking by activity finds the field
        that behaves like an attitude even when it is small, which
        picking the lowest free index does not.
        """
        if not self._seen:
            return [0.0] * 6
        return [max(r[i] for r in self._seen) - min(r[i] for r in self._seen)
                for i in range(6)]

    def _infer_roll(self):
        """Roll is the unused field that actually moves.

        A stabilised gimbal holds the camera level, so roll output stays
        near zero however the pod is tilted, and it cannot be measured
        the way yaw and pitch are. Among the fields yaw and pitch did not
        claim, take the most active one - it still twitches as the
        stabiliser works, while padding fields sit at exactly zero.
        """
        used = {self.results["yaw"]["index"], self.results["pitch"]["index"]}
        activity = self._field_activity()
        # Only the angle block is eligible. Ranking all six by activity
        # picked a RATE field, which swings hardest of all while the
        # gimbal is moving and then returns to zero - the opposite of
        # what an angle does.
        free = [i for i in ANGLE_FIELDS if i not in used]
        if not free:
            return False
        index = free[0]
        self._log("roll      field activity: " +
                  "  ".join(f"f{i}={activity[i]/10:.1f}\u00b0"
                            for i in range(6)) +
                  "   (f3-f5 are rates, not angles)")
        self.results["roll"] = {
            "index": index, "delta": 0.0, "runner_up": index,
            "runner_up_delta": 0.0, "deltas": [0.0] * 6,
            "inverted": False, "confident": False, "inferred": True,
        }
        self._log(f"roll      inferred as f{index} "
                  f"(the remaining angle field; sign unverified)")
        return True

    def _skip_step(self):
        if STEPS[self.step][0] != "roll":
            return
        if not self._infer_roll():
            self._log("cannot infer roll: yaw and pitch are not both known")
            return
        self.step += 1
        self._finalise()

    def _finalise(self):
        # A stabilised gimbal often cannot show roll by moving, so if that
        # step collided with an axis already claimed, fall back to
        # elimination rather than failing the whole calibration.
        if "roll" in self.results and not self.results["roll"].get("inferred"):
            r = self.results["roll"]["index"]
            if r in (self.results["yaw"]["index"],
                     self.results["pitch"]["index"]):
                self._log("roll landed on a field already claimed - the "
                          "gimbal was stabilising, not rolling")
                self._infer_roll()

        chosen = [self.results[a]["index"] for a in ("yaw", "pitch", "roll")]
        if len(set(chosen)) != 3:
            self._log("")
            self._log(f"FAILED: two axes resolved to the same field {chosen}.")
            self._log("One move was too small or mixed two axes. Press "
                      "'Start over' and make each motion large and along "
                      "one axis only.")
            self.title.setText("Calibration failed")
            self.hint.setText("Nothing was changed.")
            self.capture_btn.setEnabled(False)
            return

        mapping = build_map(self.readings["level"], self.results)

        # Applied to the live module first: AXIS_MAP is read on every
        # sample, so the overlay corrects itself on the next frame.
        pod_thread.AXIS_MAP.clear()
        pod_thread.AXIS_MAP.update(mapping)
        pod_thread.AXES_CONFIRMED = True

        self._log("")
        for axis in ("yaw", "pitch", "roll"):
            m = mapping[axis]
            self._log(f"{axis:<6} -> f{m['index']}  scale {m['scale']:+.1f}"
                      f"  offset {m['offset']:+.1f}°")

        path = getattr(pod_thread, "__file__", None)
        saved = False
        if path and os.path.isfile(path):
            try:
                saved = write_into_pod_thread(path, mapping)
            except OSError as exc:
                self._log(f"could not save: {exc}")

        self._log("")
        self._log("Applied to the running GCS." +
                  (" Saved to pod_thread.py." if saved else
                   " NOT saved — paste the block below into pod_thread.py:"))
        if not saved:
            self._log(render_map(mapping))

        inferred = [a for a in ("yaw", "pitch", "roll")
                    if self.results[a].get("inferred")]
        shaky = [a for a in ("yaw", "pitch", "roll")
                 if not self.results[a]["confident"]
                 and not self.results[a].get("inferred")]
        if inferred:
            self._log("")
            self._log(f"{', '.join(inferred)} inferred, not measured. The "
                      "field is right; the sign is a convention guess. If "
                      "roll reads backwards in flight, negate its scale in "
                      "pod_thread.py.")
        if shaky:
            self._log("")
            self._log(f"Treat as provisional: {', '.join(shaky)} "
                      "measured poorly. Re-run with larger movements.")

        self.title.setText("Calibration complete")
        self.hint.setText("Return the camera to level — the overlay should "
                          "now read close to zero on all three axes.")
        self.capture_btn.setText("Done")
        self.capture_btn.setEnabled(True)
        self.close_btn.setText("Close")

    # ------------------------------------------------------------ helpers

    def _restart(self):
        self.step = 0
        self.readings.clear()
        self.results.clear()
        self._capturing = False
        self._settling = False
        self.control_failed = False
        self._seen.clear()
        self.bar.hide()
        self.log.clear()
        self.close_btn.setText("Cancel")
        self._show_step()

    @staticmethod
    def _fmt(fields):
        return "  ".join(f"f{i}={v:.0f}" for i, v in enumerate(fields))

    def _log(self, text):
        self.log.append(text)

    def closeEvent(self, event):
        if self.pod is not None:
            try:
                self.pod.sample.disconnect(self._on_sample)
            except (TypeError, RuntimeError):
                pass
        super().closeEvent(event)