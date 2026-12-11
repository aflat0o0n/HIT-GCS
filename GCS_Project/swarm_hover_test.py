"""
swarm_hover_test.py - TEMPORARY TEST FEATURE: take off, hover, RTL.

    *** TO BE REMOVED - but only when the user says so (2026-12-11) ***

To remove: delete this file and every line marked "HOVER_TEST" in
swarm_window.py (the flag, the import, three hooks). Nothing else uses it.

It only drives what the Swarm window already does, unchanged:
  * the normal Takeoff of the ticked drones - same height and step, same
    staged take-off when they stand closer than 8 m, same confirmation;
  * once every drone that took off is at its take-off height, a countdown
    (the hover time, adjustable);
  * then the same RTL as the RTL button, to those drones that are still in
    the air (not already returning or landing).
Cancel stops the countdown (the drones keep hovering). RTL ALL / LAND ALL
work as always. Every log line starts with [TEST].
"""

import time

from PyQt6.QtWidgets import QHBoxLayout, QLabel, QMessageBox

TAG = "[TEST]"
HOVER_DEFAULT_S = 60
REACH_TOL_M = 1.0          # "at its take-off height" = within this
START_TIMEOUT_S = 120      # countdown starts anyway this long after Takeoff was sent
ALREADY_DOWN = ("RTL", "SMART_RTL", "LAND")
ORANGE = "#E8892B"


def _mmss(s):
    s = max(0, int(round(s)))
    return f"{s // 60}:{s % 60:02d}"


class HoverTest:
    def __init__(self, sw):
        self.sw = sw
        self.run = None

    # ------------------------------------------------------------------ UI
    def build(self):
        sw, g = self.sw, self.sw.g
        box, b = sw._section("TEST: TAKE OFF, HOVER, RTL")
        title = box.findChildren(QLabel)[0]
        title.setStyleSheet(f"color:{ORANGE}; font-size:10px; font-weight:bold; letter-spacing:1px;")
        box.setStyleSheet(box.styleSheet().replace(f"border:1px solid {g.PANEL_EDGE}",
                                                   f"border:1px dashed {ORANGE}"))
        note = QLabel("Temporary test feature, removed in the next build. Same Takeoff and RTL "
                      "as the buttons above.")
        note.setWordWrap(True)
        note.setStyleSheet(f"color:{ORANGE}; font-size:10.5px;")
        b.addWidget(note)
        self.hover = sw._spin(HOVER_DEFAULT_S, 10, 1800, 10, " s")
        self.hover.setToolTip("How long the drones hover at their take-off height before RTL")
        sw._row(b, "Hover time", self.hover)
        r = QHBoxLayout()
        r.setSpacing(4)
        self.start_btn = sw._btn("Take off + RTL", self.start, "warn",
                                 "TEST: the ticked drones take off (normal Takeoff), hover for the "
                                 "hover time, then RTL")
        self.cancel_btn = sw._btn("Cancel", lambda: self.cancel("by the operator"),
                                  tip="Stop the countdown: no RTL is sent, the drones keep hovering")
        r.addWidget(self.start_btn)
        r.addWidget(self.cancel_btn)
        b.addLayout(r)
        self.status = QLabel("Not running.")
        self.status.setWordWrap(True)
        self.status.setStyleSheet(f"color:{g.TEXT_MUTED}; font-size:11px;")
        b.addWidget(self.status)
        return box

    # -------------------------------------------------------------- actions
    def start(self):
        sw = self.sw
        if self.run is not None:
            sw._log(f"{TAG} a hover test is already running - Cancel it first", "warning")
            return
        hover = self.hover.value()
        if QMessageBox.question(
                sw, "TEST: take off, hover, RTL",
                f"TEST: the ticked drones take off as with Takeoff, hover {_mmss(hover)} at their "
                "take-off height, then RTL.\n\nThe usual Takeoff confirmation follows. Start?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        sent = sw.group("takeoff")
        if not sent:
            sw._log(f"{TAG} no drone took off - hover test not started", "warning")
            return
        self.run = {"sids": list(sent), "hover": hover, "t_sent": time.time(), "t_up": None,
                    "warned": False}
        sw._log(f"{TAG} hover test: drones {', '.join(map(str, sent))} - once at their take-off "
                f"height they hover {_mmss(hover)}, then RTL", "notice")
        self.status.setText(f"{TAG} taking off: {', '.join(f'D{s}' for s in sent)}")

    def cancel(self, why):
        if self.run is None:
            if why == "by the operator":
                self.sw._log(f"{TAG} no hover test running", "info")
            return
        self.run = None
        self.sw._log(f"{TAG} hover test cancelled ({why}) - no RTL will be sent; the drones keep "
                     "flying as they are", "warning")
        self.status.setText(f"Cancelled ({why}).")

    # ----------------------------------------------------------------- tick
    def tick(self, snap):
        """Called with every fleet update of the Swarm window."""
        r = self.run
        if r is None:
            return
        sw = self.sw
        eng = sw.thread.engine
        now = time.time()
        vs = {v["sysid"]: v for v in snap["vehicles"]}
        if now - r["t_sent"] > 15 and not any(vs.get(s, {}).get("armed") for s in r["sids"]):
            self.cancel("every test drone is on the ground, disarmed")
            return
        if r["t_up"] is None:
            up, bits = [], []
            for s in r["sids"]:
                c = eng._climb_to.get(s)
                alt = vs.get(s, {}).get("alt_rel") or 0.0
                if c and c[1] >= r["t_sent"] - 1 and alt >= c[0] - REACH_TOL_M:
                    up.append(s)
                bits.append(f"D{s} {alt:.0f}" + (f"/{c[0]:g} m" if c and c[1] >= r["t_sent"] - 1 else " m"))
            late = now - r["t_sent"] > START_TIMEOUT_S
            if len(up) == len(r["sids"]) or late:
                r["t_up"] = now
                missing = [s for s in r["sids"] if s not in up]
                sw._log(f"{TAG} all at take-off height - hovering {_mmss(r['hover'])}, then RTL"
                        if not missing else
                        f"{TAG} drones {', '.join(map(str, missing))} not at their take-off height after "
                        f"{START_TIMEOUT_S} s - hovering {_mmss(r['hover'])} anyway, then RTL to every "
                        "test drone in the air", "info" if not missing else "warning")
            else:
                self.status.setText(f"{TAG} climbing: " + " · ".join(bits))
                return
        left = r["hover"] - (now - r["t_up"])
        if left > 0:
            self.status.setText(f"{TAG} hovering - RTL in {_mmss(left)} "
                                f"({', '.join(f'D{s}' for s in r['sids'])})")
            if left <= 10 and not r["warned"]:
                r["warned"] = True
                sw._log(f"{TAG} RTL in 10 s", "info")
            return
        # Time is up: the same RTL as the RTL button, to the test drones
        # still in the air and not already returning or landing.
        go, skip = [], []
        for s in r["sids"]:
            v = vs.get(s, {})
            if v.get("armed") and (v.get("alt_rel") or 0.0) > 1.0 and v.get("mode") not in ALREADY_DOWN:
                go.append(s)
            else:
                skip.append(f"D{s} ({'on the ground' if not v.get('armed') else v.get('mode')})")
        self.run = None
        for s in go:
            sw.thread.submit("cmd", s, f"{TAG} RTL", eng.action, s, "rtl")
        sw._log(f"{TAG} hover time over - RTL sent to drones {', '.join(map(str, go)) or 'none'}"
                + (f"; not sent: {', '.join(skip)}" if skip else ""), "notice")
        self.status.setText(f"Done: RTL sent to {', '.join(f'D{s}' for s in go) or 'none'}.")
