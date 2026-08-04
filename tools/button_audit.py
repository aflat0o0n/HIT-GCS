#!/usr/bin/env python
"""Click every button in the GCS and report which ones break.

Walks the live widget tree instead of a hand-written list, so a button added
later is audited without touching this file. For each button it records any
exception out of the slot, the app's own log lines, the status bar (or the
Plan window's status label), and any modal it raised.

    PHASE=A python tools/button_audit.py     # disconnected
    PHASE=B python tools/button_audit.py     # connected to SITL on 5762

Phase A asserts nothing crashes and every control declines gracefully with
nothing attached. Phase B needs a vehicle - see tools/vtol_sim.py or the real
SITL setup in docs/development/testing-with-sitl.md - and exercises the
commands for real, answering confirmations the way an operator would.

Three things the tree makes awkward, all handled here:
  - Plan / Parameter / Log are not tab pages; each opens its own ToolWindow,
    so their buttons live outside the main window and are collected separately.
  - Day Mode rebuilds the central widget, orphaning every widget pointer taken
    before it, so buttons are re-resolved by (window, label, nth) right before
    clicking and the theme toggle is clicked last.
  - Two buttons are labelled "Connect" (the link and the camera), so the link
    button is identified by object, not by text.
"""
import json
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PHASE = os.environ.get("PHASE", "B")
OUT = os.path.abspath(os.environ.get("OUT_DIR", f"audit_{PHASE}"))
os.makedirs(OUT, exist_ok=True)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))

from PyQt6.QtCore import QTimer                                       # noqa: E402
from PyQt6.QtWidgets import (QApplication, QMessageBox, QPushButton,  # noqa: E402
                             QDialog, QFileDialog)

import gcs_frontend_pyqt6 as g                                        # noqa: E402

EXC = []
_orig_hook = sys.excepthook


def hook(t, v, tb):
    EXC.append("".join(traceback.format_exception(t, v, tb)))
    _orig_hook(t, v, tb)


sys.excepthook = hook
RESULTS = []


def main():
    os.environ.setdefault("QT_SCALE_FACTOR", str(g.UI_SCALE))
    app = QApplication(sys.argv)
    win = g.GroundControlStation()
    win.show()

    seen_modals = []

    def dismiss():
        """Answer any modal, so a dialog never stalls the audit. What it
        asked is itself a result, so it is recorded."""
        w = app.activeModalWidget()
        if w is None:
            return
        if isinstance(w, QMessageBox):
            seen_modals.append(("QMessageBox", w.windowTitle(),
                                w.text().splitlines()[0][:70]))
            btn = (w.button(QMessageBox.StandardButton.Yes)
                   or w.button(QMessageBox.StandardButton.Ok)
                   or w.button(QMessageBox.StandardButton.Close))
            btn.click() if btn else w.close()
        elif isinstance(w, (QFileDialog, QDialog)):
            seen_modals.append((type(w).__name__, w.windowTitle(), ""))
            w.reject()
        else:
            seen_modals.append((type(w).__name__, w.windowTitle(), ""))
            w.close()

    modal_timer = QTimer()
    modal_timer.timeout.connect(dismiss)
    modal_timer.start(250)

    def pump(seconds):
        end = time.time() + seconds
        while time.time() < end:
            app.processEvents()
            time.sleep(0.02)

    def scan():
        roots = [(win, "main"), (win.mission_planner_window, "plan")]
        for idx, tw in getattr(win, "_tool_windows", {}).items():
            roots.append((tw, {2: "param", 3: "log"}.get(idx, f"tool{idx}")))
        out = []
        for root, where in roots:
            if root is None:
                continue
            seen = {}
            for b in root.findChildren(QPushButton):
                if not b.isVisible():
                    continue          # orphans left by a theme rebuild
                lbl = b.text().strip() or b.toolTip().strip() or "<no text>"
                occ = seen.get(lbl, 0)
                seen[lbl] = occ + 1
                out.append((where, lbl, occ, b))
        return out

    def find(key):
        for w, l, o, b in scan():
            if (w, l, o) == key:
                return b
        return None

    done = set()

    def audit(keys):
        for key in keys:
            done.add(key)
            where, label, _ = key
            btn = find(key)
            if btn is None or not btn.isEnabled():
                RESULTS.append({
                    "where": where, "button": label, "logs": [], "modals": [],
                    "status": "(gone after a UI rebuild)" if btn is None
                              else "(disabled - not clicked)",
                    "plan_status": "", "exception": None})
                print(f"  [{where}] {label:<22} -> {RESULTS[-1]['status']}",
                      flush=True)
                continue
            if btn is getattr(win, "connect_btn", None) and PHASE == "B":
                continue              # would drop the link mid-audit
            before_log = len(getattr(win, "_log_records", []))
            before_exc, before_modal = len(EXC), len(seen_modals)
            err = None
            try:
                btn.click()
            except Exception:
                err = traceback.format_exc()
            pump(1.6)
            logs = [f"{s}: {t}" for _, s, t
                    in getattr(win, "_log_records", [])[before_log:]]
            mp = win.mission_planner_window
            plan_status = (mp.status_label.text() if mp is not None
                           and hasattr(mp, "status_label") else "")
            RESULTS.append({
                "where": where, "button": label,
                "status": win.statusBar().currentMessage(),
                "plan_status": plan_status, "logs": logs[-4:],
                "modals": seen_modals[before_modal:],
                "exception": err or (EXC[before_exc:][0]
                                     if len(EXC) > before_exc else None)})
            feedback = plan_status if where == "plan" else RESULTS[-1]["status"]
            print(f"  [{where}] {label:<22} -> {feedback[:70]!r} "
                  f"{logs[-2:]}"
                  f"{' *** EXCEPTION' if RESULTS[-1]['exception'] else ''}",
                  flush=True)

    def run():
        if PHASE == "B":
            win.toggle_connection()
            pump(18)
            print(f"[audit] connected={win.mav_thread is not None} "
                  f"mode={win.current_mode_name} lat={win.drone_lat}",
                  flush=True)
        for idx in (1, 2, 3):         # open every tool window
            win._switch_tab(idx)
            pump(2)
        pump(3)

        keys = [(w, l, o) for w, l, o, _ in scan()]
        keys.sort(key=lambda k: (k[1] in ("Day Mode", "Night Mode"),))
        print(f"[audit] {len(keys)} buttons found", flush=True)
        audit(keys)
        for _ in range(3):            # tab pages build buttons lazily
            new = [(w, l, o) for w, l, o, _b in scan() if (w, l, o) not in done]
            if not new:
                break
            print(f"[audit] pass 2: {len(new)} newly built buttons", flush=True)
            audit(new)

        app.primaryScreen().grabWindow(0).save(os.path.join(OUT, "final.png"))
        json.dump({"phase": PHASE, "results": RESULTS, "exceptions": EXC},
                  open(os.path.join(OUT, "audit.json"), "w"), indent=1)
        print(f"[audit] {len(RESULTS)} buttons clicked, "
              f"{sum(1 for r in RESULTS if r['exception'])} raised", flush=True)
        sys.stdout.flush()
        # A MavlinkThread still retrying a refused connect outlives app.quit()
        os._exit(0)

    QTimer.singleShot(6000, run)
    app.exec()


if __name__ == "__main__":
    main()
