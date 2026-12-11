#!/usr/bin/env python
"""Separation by height above take-off, and battery volts per cell.

From the first real three-drone flight (2026-11-25): drones about 5 m apart
on one field, staggered takeoff to 10 / 15 / 20 m. The cards showed 8.9 /
14.8 / 19.7 m above take-off, but the separation alarm said 0.6 / 0.4 /
0.2 m apart in height: it compared GPS sea-level heights, and each drone's
GPS sea-level start point was off by a different amount (here ~5 and ~10 m).
The batteries showed 90 % at 3.4 V per cell.

Three ArduCopter SITL drones ~6 m apart, with home heights 520 / 515 / 510 m
(the same field, but GPS sea-level heights 5 m apart - as on that flight).

  0. pure helpers: height_gap, cell_count, cell_volts, fleet_alarms;
  1. after the staggered takeoff the drones are at about the SAME sea-level
     height but 5 m apart above take-off: no separation alarm (3 m limit);
  2. a real conflict still alarms (limit raised to 6 m), and the alarm says
     which height it used ('above take-off');
  3. cards show volts per cell and the cell count (3S in SITL);
  4. drone 3's battery falls: 'low' alarm, then 'CRITICAL', card coloured;
     clears when it recovers; the % alarm is separate;
  5. readiness notes a battery fail-safe that is off, or a BATT_LOW_VOLT too
     low for the pack; Apply fail-safe sets it (RTL at 3.5 V, land at 3.3 V
     per cell), keeps a limit the operator set that fits the pack, and the
     note then says all ready;
  6. drone 3's own battery fail-safe acts: RTL at the low limit, then LAND
     at the critical one;
  7. the flight log is saved by itself: from the first arm, the session's
     event log and 1 Hz telemetry go to GCS_LOG_DIR, and the files close
     once nothing has been armed for a while.

    QT_QPA_PLATFORM=offscreen python tools/swarm_height_battery_check.py
"""
import csv
import os
import shutil
import subprocess
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
sys.path.insert(0, os.path.join(ROOT, "GCS"))
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
SITL = os.environ.get("SITL", "/tmp/claude-0/sitl/arducopter")
PARM = os.environ.get("PARM", "/tmp/claude-0/sitl/copter.parm")
WORK = os.path.abspath(os.environ.get("OUT_DIR", "swarm_height_battery_check"))
LOGS = os.path.join(WORK, "flight_logs")
os.environ["GCS_LOG_DIR"] = LOGS           # read when mavlink_bridge is imported

from PyQt6.QtCore import QTimer, QEventLoop                     # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox           # noqa: E402

import gcs_frontend_pyqt6 as g                                  # noqa: E402
import swarm_window                                             # noqa: E402
from swarm_engine import (battery_failsafe_plan, cell_count, cell_volts,  # noqa: E402
                          fleet_alarms, height_gap)

RESULTS, PROCS = [], []
T0 = time.time()
# ~6 m apart sideways (1e-5 deg of longitude is ~0.93 m here); sea-level
# home heights 5 m apart, like the GPS errors on the real flight.
HOMES = {1: (33.675, 72.95, 520), 2: (33.675, 72.950065, 515), 3: (33.675, 72.95013, 510)}


def note(m):
    print(f"[{time.time() - T0:6.1f}s] {m}", flush=True)


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    note(f"[{'PASS' if ok else 'FAIL'}] {name}{'  -- ' + str(detail) if detail else ''}")


def pump(s):
    loop = QEventLoop()
    QTimer.singleShot(int(s * 1000), loop.quit)
    loop.exec()


def wait_for(cond, t, step=0.3):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        pump(step)
    return bool(cond())


def pure_checks():
    cfg = {"min_h_m": 10, "min_v_m": 3, "lost_after_s": 5, "low_batt_pct": 25,
           "low_cell_v": 3.5, "cells": 0}
    now = time.time()

    def drone(sid, lon, rel, amsl, home_alt, **kw):
        d = {"sysid": sid, "lat": 33.675, "lon": lon, "alt_rel": rel, "alt_amsl": amsl,
             "home": (33.675, lon, home_alt), "armed": True, "last_hb": now, "hb_count": 9,
             "conflict": False, "interface": "copter"}
        d.update(kw)
        return d
    # The real flight: same field, GPS sea-level start points 5 and 10 m apart.
    a = drone(1, 72.95, 8.9, 528.9, 520)
    b = drone(2, 72.950043, 14.8, 529.5, 514.7)
    c = drone(3, 72.950054, 19.7, 529.3, 509.6)
    gap, basis = height_gap(a, b)
    check("0. same field: height gap from height above take-off (5.9 m, not 0.6 m)",
          abs(gap - 5.9) < 0.05 and basis == "above take-off", (round(gap, 2), basis))
    seps = [x for x in fleet_alarms([a, b, c], cfg, now) if x["kind"] == "separation"]
    check("0. the real flight's numbers: no separation alarm", seps == [], [x["text"] for x in seps])
    far = drone(4, 72.951, 20.0, 529.0, 509.0)          # ~93 m away: another launch site
    gap, basis = height_gap(a, far)
    check("0. take-off points > 50 m apart: GPS sea-level heights are used",
          basis == "GPS sea level" and abs(gap - 0.1) < 0.05, (round(gap, 2), basis))
    nohome = dict(b, home=None)
    check("0. no home known: falls back to sea level", height_gap(a, nohome)[1] == "GPS sea level")

    bat = {"batt_present": True, "batt_v_max": 25.0, "batt_v_avg": 20.5, "batt_pct": 90}
    check("0. 6S worked out from 25.0 V; 20.5 V is 3.42 V per cell",
          cell_count(bat) == 6 and abs(cell_volts(bat)[0] - 3.417) < 0.01, cell_volts(bat))
    check("0. a 4S pack at 16.8 V is 4S; no battery -> None",
          cell_count({"batt_present": True, "batt_v_max": 16.8}) == 4
          and cell_count({"batt_present": False}) is None)
    check("0. the operator's cell setting wins", cell_count(bat, 5) == 5)
    d = drone(5, 72.96, 0, 520, 520, **bat)
    al = [x for x in fleet_alarms([d], cfg, now) if x["kind"] == "cell_volts"]
    check("0. 3.42 V per cell at 90 %: a 'low' alarm, no % alarm",
          len(al) == 1 and "3.42 V per cell (6S, 20.5 V) - low" in al[0]["text"]
          and not [x for x in fleet_alarms([d], cfg, now) if x["kind"] == "battery"],
          [x["text"] for x in al])
    d["batt_v_avg"] = 19.0
    al = [x for x in fleet_alarms([d], cfg, now) if x["kind"] == "cell_volts"]
    check("0. 3.17 V per cell: CRITICAL", al and "CRITICAL" in al[0]["text"], al[:1])
    # Battery fail-safe plan. ArduPilot defaults: off, 10.5 V (a 3S value), no critical.
    dflt = {"batt_fs": 0, "batt_low_v": 10.5, "batt_low_mah": 0, "batt_crt_act": 0, "batt_crt_v": 0}
    check("0. plan, 6S on defaults: 21.0 V RTL, 19.8 V land (voltage before its action)",
          battery_failsafe_plan(6, dflt) == [("BATT_LOW_VOLT", 21.0), ("BATT_FS_LOW_ACT", 2),
                                             ("BATT_CRT_VOLT", 19.8), ("BATT_FS_CRT_ACT", 1)],
          battery_failsafe_plan(6, dflt))
    good = {"batt_fs": 2, "batt_low_v": 21.6, "batt_low_mah": 0, "batt_crt_act": 1, "batt_crt_v": 20.4}
    check("0. plan: an operator's limits that fit the pack are kept (nothing to write)",
          battery_failsafe_plan(6, good) == [], battery_failsafe_plan(6, good))
    mah = dict(dflt, batt_fs=2, batt_low_v=0, batt_low_mah=1500, batt_crt_act=1, batt_crt_v=19.8)
    check("0. plan: a mAh-only low limit is kept", battery_failsafe_plan(6, mah) == [],
          battery_failsafe_plan(6, mah))
    check("0. plan: unknown cell count or no battery parameters -> nothing planned",
          battery_failsafe_plan(None, dflt) is None
          and battery_failsafe_plan(6, dict(dflt, batt_fs=None)) is None)
    check("0. per-cell alarm off when the limit is 0",
          not [x for x in fleet_alarms([d], dict(cfg, low_cell_v=0), now) if x["kind"] == "cell_volts"])


def main():
    pure_checks()
    shutil.rmtree(WORK, ignore_errors=True)
    os.makedirs(WORK)
    for i, (sid, h) in enumerate(HOMES.items()):
        d = os.path.join(WORK, f"sitl{sid}")
        os.makedirs(d)
        PROCS.append(subprocess.Popen(
            [SITL, "-w", f"-I{i}", "--sysid", str(sid), "--model", "quad",
             "--home", f"{h[0]},{h[1]},{h[2]},0", "--defaults", PARM,
             "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"],
            cwd=d, stdout=open(os.path.join(d, "sitl.log"), "w"), stderr=subprocess.STDOUT))
    time.sleep(6)
    app = QApplication(sys.argv)
    QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
    win = g.GroundControlStation()
    win.show()
    pump(2)
    win._switch_tab(4)
    sw = win._swarm_window
    eng = sw.thread.engine
    pump(2)
    for i in range(3):
        sw.add_link(f"tcp:127.0.0.1:{5762 + 10 * i}")
    V = lambda s: sw._vehicle(s) or {}
    ok = wait_for(lambda: all(V(s).get("ekf_ok") and (V(s).get("gps_fix") or 0) >= 3
                              for s in (1, 2, 3)), 120)
    check("1. three drones LIVE with GPS and EKF", ok, sorted(sw.cards))
    pump(3)

    # 3 (before flight) ---------------------------------------------------
    texts = {s: (sw.cards[s].vals["batt"].text(), sw.cards[s].vals["volts"].text()) for s in (1, 2, 3)}
    check("3. cards stay simple: '100 %' and '12.6 V' (per cell only in the tooltip)",
          all(b == "100 %" and v == "12.6 V" for b, v in texts.values())
          and "per cell (3S)" in sw.cards[1].vals["volts"].toolTip(), texts)
    check("3. no battery settings added to Safety limits",
          not hasattr(sw, "low_cell") and not hasattr(sw, "cells"))

    # 5. readiness: battery fail-safe ------------------------------------
    def readiness():
        sw.readiness = {}
        sw.check_readiness()
        wait_for(lambda: len(sw.readiness) == 3, 40)
        pump(1)
        return sw.ready_note.text()
    n0 = len(sw.log.toPlainText().splitlines())
    note_text = readiness()
    acts = {s: sw.readiness[s]["batt_fs"][1] for s in (1, 2, 3)}
    tail = "\n".join(sw.log.toPlainText().splitlines()[n0:])
    check("5. readiness: a short note; each drone's battery fail-safe problem is in the log",
          acts == {1: 0, 2: 0, 3: 0} and "Apply fail-safe" in note_text and "All drones ready" not in note_text
          and all(f"Drone {s}: battery fail-safe off" in tail for s in (1, 2, 3)),
          {"note": note_text, "log": [l for l in tail.splitlines() if "battery" in l][:3]})
    eng.param_set(1, "BATT_FS_LOW_ACT", 2)
    eng.param_set(1, "BATT_LOW_VOLT", 5.0)            # 1.67 V per cell on 3S: never triggers
    eng.param_set(2, "BATT_LOW_VOLT", 11.1)           # 3.7 V per cell: the operator's, fits
    n0 = len(sw.log.toPlainText().splitlines())
    note_text = readiness()
    tail = "\n".join(sw.log.toPlainText().splitlines()[n0:])
    check("5. a drone with the action on but a voltage too low for the pack is still logged",
          "Drone 1: battery fail-safe set for a different pack (BATT_LOW_VOLT 5 V)" in tail
          and "Apply fail-safe" in note_text, [l for l in tail.splitlines() if "Drone 1: battery" in l])
    sw.apply_failsafe()
    log_now = sw.log.toPlainText()
    check("5. Apply fail-safe logs each drone's battery limits (short dialog, details in the log)",
          all(f"Drone {s} (3S): battery fail-safe RTL at 10.5 V, land at 9.9 V" in log_now for s in (1, 2, 3)),
          [l for l in log_now.splitlines() if "(3S)" in l][:3])
    ok = wait_for(lambda: sw.log.toPlainText().count("Fail-safe accepted") >= 3, 90)
    check("5. Apply fail-safe accepted on all three", ok,
          [l for l in sw.log.toPlainText().splitlines() if "Fail-safe" in l][-3:])
    got = {s: {p: eng.param_get(s, p) for p in ("BATT_FS_LOW_ACT", "BATT_LOW_VOLT",
                                                 "BATT_FS_CRT_ACT", "BATT_CRT_VOLT")}
           for s in (1, 2, 3)}
    want = {1: (2, 10.5, 1, 9.9), 2: (2, 11.1, 1, 9.9), 3: (2, 10.5, 1, 9.9)}
    check("5. battery fail-safe set: RTL 10.5 V / land 9.9 V (3S); D1's 5 V replaced, D2's 11.1 V kept",
          all(tuple(round(got[s][p], 1) for p in ("BATT_FS_LOW_ACT", "BATT_LOW_VOLT",
                                                   "BATT_FS_CRT_ACT", "BATT_CRT_VOLT")) == want[s]
              for s in (1, 2, 3)), got)
    sw.write_rtl_altitudes()                          # the other half of a ready swarm
    wait_for(lambda: sw.log.toPlainText().count("RTL altitude") >= 3
             and "accepted (RTL_ALT" in sw.log.toPlainText(), 40)
    pump(3)
    note_text = readiness()
    res = [sw.ready_table.item(r, 4).text() for r in range(sw.ready_table.rowCount())]
    check("5. after Apply fail-safe + RTL altitudes: Result OK and 'All drones ready', no battery line",
          res == ["OK", "OK", "OK"] and note_text == "All drones ready for swarm flight.",
          (res, note_text[-160:]))

    # 1. staggered takeoff ------------------------------------------------
    sw.group("guided")
    wait_for(lambda: all(V(s).get("mode") == "GUIDED" for s in (1, 2, 3)), 15)
    for _ in range(10):
        sw.group("arm")
        if wait_for(lambda: all(V(s).get("armed") for s in (1, 2, 3)), 6):
            break
        pump(2)
    sw.takeoff_alt.setValue(10)
    sw.takeoff_step.setValue(5)
    sw.min_h.setValue(10)
    sw.min_v.setValue(3)
    sw.group("takeoff")
    targets = {1: 10, 2: 15, 3: 20}
    ok = wait_for(lambda: all((V(s).get("alt_rel") or 0) >= targets[s] - 0.7 for s in (1, 2, 3)), 60)
    pump(5)
    rel = {s: round(V(s)["alt_rel"], 1) for s in (1, 2, 3)}
    amsl = {s: round(V(s)["alt_amsl"], 1) for s in (1, 2, 3)}
    check("1. staggered takeoff: 10 / 15 / 20 m above take-off, about the same sea-level height",
          ok and max(amsl.values()) - min(amsl.values()) < 2.0, {"rel": rel, "amsl": amsl})
    pairs = lambda: sorted(k[1] for k in sw._alarm_keys if k[0] == "separation")
    check("1. no separation alarm (5 m apart above take-off, limit 3 m)", pairs() == [],
          [sw.alarm_banner.text()[:160]])

    # 2. a real conflict still alarms ------------------------------------
    sw.min_v.setValue(6)
    pump(3.8)
    check("2. limit 6 m: pairs 1-2 and 2-3 alarm, 1-3 (10 m) does not",
          pairs() == [(1, 2), (2, 3)], pairs())
    check("2. the alarm says it used height above take-off",
          "in height (above take-off)" in sw.alarm_banner.text(), sw.alarm_banner.text()[:160])
    sw.min_v.setValue(3)
    pump(3.8)

    # 7. flight log saved by itself --------------------------------------
    files = sorted(os.listdir(LOGS)) if os.path.isdir(LOGS) else []
    ev = [f for f in files if f.endswith("_events.log")]
    tel = [f for f in files if f.endswith("_telemetry.csv")]
    check("7. armed: one events log and one telemetry file saved by themselves",
          len(ev) == 1 and len(tel) == 1, files)
    if ev and tel:
        evt = open(os.path.join(LOGS, ev[0]), encoding="utf-8").read()
        rows = list(csv.reader(open(os.path.join(LOGS, tel[0]), encoding="utf-8")))
        check("7. the events log holds the session from before the arm (Apply fail-safe) and after",
              # drones ~6 m apart on the ground now take off staged ("Staged take-off")
              "Apply fail-safe sent" in evt and ("Takeoff" in evt or "take-off" in evt)
              and "too close" in evt, len(evt))
        armed = {r[1] for r in rows[1:] if r[4] == "1"}
        check("7. telemetry: rows for drones 1, 2, 3, armed, with heights",
              armed == {"1", "2", "3"} and len(rows) > 10, (rows[0][:6], len(rows)))

    # 4. battery falls ------------------------------------------------------
    eng.param_set(3, "SIM_BATT_VOLTAGE", 10.2)        # 3.4 V per cell
    kinds = lambda: {k[0] for k in sw._alarm_keys if k[1] == (3,)}
    ok = wait_for(lambda: "cell_volts" in kinds(), 25)
    banner = sw.alarm_banner.text()
    check("4. drone 3 at ~3.4 V per cell: 'low' alarm with the cell count",
          ok and "Drone 3: battery 3." in banner and "(3S," in banner and "- low" in banner,
          banner[:200])
    col = sw.cards[3].vals["volts"].styleSheet()
    check("4. drone 3's volts shown in orange", "#E8892B" in col, sw.cards[3].vals["volts"].text())
    ok = wait_for(lambda: V(3).get("mode") == "RTL", 30)
    check("6. drone 3's own battery fail-safe: RTL below 10.5 V (after ArduPilot's 10 s)",
          ok, V(3).get("mode"))
    eng.param_set(3, "SIM_BATT_VOLTAGE", 9.3)         # 3.1 V per cell
    ok = wait_for(lambda: "CRITICAL" in sw.alarm_banner.text(), 25)
    check("4. ~3.1 V per cell: CRITICAL, shown in red",
          ok and "#E2463F" in sw.cards[3].vals["volts"].styleSheet(), sw.alarm_banner.text()[:200])
    ok = wait_for(lambda: V(3).get("mode") == "LAND", 30)
    check("6. below 9.9 V: drone 3 lands where it is (critical action)", ok, V(3).get("mode"))
    check("6. drones 1 and 2 kept flying in GUIDED",
          V(1).get("mode") == "GUIDED" and V(2).get("mode") == "GUIDED",
          (V(1).get("mode"), V(2).get("mode")))
    eng.param_set(3, "SIM_BATT_VOLTAGE", 12.6)
    ok = wait_for(lambda: "cell_volts" not in kinds(), 30)
    check("4. clears when the voltage recovers", ok, sorted(kinds()))
    check("4. drones 1 and 2 never got a voltage alarm",
          not any(k[0] == "cell_volts" and k[1] != (3,) for k in sw._alarm_keys)
          and "ALARM Drone 1: battery" not in sw.log.toPlainText()
          and "ALARM Drone 2: battery" not in sw.log.toPlainText())

    sw.group("land", everyone=True)
    wait_for(lambda: all(not V(s).get("armed") for s in (1, 2, 3)), 60)
    swarm_window.FLIGHT_LOG_IDLE_S = 4.0
    ok = wait_for(lambda: "Flight log saved" in sw.log.toPlainText(), 20)
    evt = open(os.path.join(LOGS, ev[0]), encoding="utf-8").read() if ev else ""
    check("7. after landing the files are closed and the log says where they are",
          ok and "Flight log saved" in evt and "Land sent" in evt, [l for l in sw.log.toPlainText().splitlines()
                                                             if "Flight log" in l])
    with open(os.path.join(WORK, "swarm_log.txt"), "w") as f:
        f.write(sw.log.toPlainText())
    sw._force_close = True
    win.close()
    print(f"\nswarm height/battery check: {sum(RESULTS)}/{len(RESULTS)} checks passed", flush=True)
    return len(RESULTS) - sum(RESULTS)


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        for p in PROCS:
            p.terminate()
    os._exit(rc)
