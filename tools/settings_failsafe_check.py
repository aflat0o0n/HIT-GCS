#!/usr/bin/env python
"""Acceptance check for the Settings popup and its Fail Safe page.

Drives the real GCS window: the Settings button's place in the header, the
popup's size and centring through resizes and a maximize, the side panel, every
Fail Safe control read from and written to tools/fake_param_fc.py, and the
three ways to close. Clicks and keys are real X input via xdotool, so the modal
is tested the way an operator hits it.

Needs an X display with a window manager (maximize is the WM's job), and
xdotool. Headless:

    Xvfb :77 -screen 0 1920x1080x24 &  DISPLAY=:77 openbox &
    DISPLAY=:77 python tools/settings_failsafe_check.py
    DISPLAY=:77 MISSING=BATT_LOW_TIMER python tools/settings_failsafe_check.py

Screenshots land in $OUT_DIR (default ./settings_check).
"""
import json, os, subprocess, sys, time
TOOLS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TOOLS)
HERE = os.path.abspath(os.environ.get("OUT_DIR", "settings_check"))
os.makedirs(HERE, exist_ok=True)
os.environ["PARAM_STATE"] = os.path.join(HERE, "params_state.json")
sys.path.insert(0, os.path.join(ROOT, "GCS_Project"))
os.environ.setdefault("QT_SCALE_FACTOR", "1.2")
import http.server, threading
from PyQt6.QtCore import QTimer, QPoint, Qt, QSettings
from PyQt6.QtWidgets import QApplication, QMessageBox
import gcs_frontend_pyqt6 as g

MISSING = os.environ.get("MISSING", "")
# What the page must show: parameter names, the fake FC's starting values as
# displayed, and Mission Planner's Plane option lists.
PROFILE = dict(
    radio="THR_FAILSAFE", pwm="THR_FS_VALUE",
    checks=["FS_GCS_ENABL", "FS_SHORT_ACTN", "FS_LONG_ACTN"],
    start=dict(volt="0.00", pwm="950", batt="Warn only", radio="Enabled"),
    batt=["Warn only", "RTL", "Land", "Terminate", "QLand",
          "Parachute release", "Loiter to QLand", "AUTOLAND or RTL"],
    radio_list=["Disabled", "Enabled", "EnabledNoFailsafe"])
RESULTS = {}
def check(key, ok, detail=""):
    RESULTS.setdefault(key, []).append((bool(ok), detail))
    print(("PASS " if ok else "FAIL ") + key + ": " + detail, flush=True)

# Keep the ELRS URL this check stores out of the operator's real settings.
QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, HERE)
def settings():
    return QSettings(QSettings.Format.IniFormat, QSettings.Scope.UserScope,
                     "HIT", "Ground Control Station")
settings().clear()

# A stand-in for an ExpressLRS module's web page.
ELRS_HTML = b"""<!doctype html><html><head><title>ExpressLRS</title></head>
<body style="font-family:sans-serif;background:#fff;margin:24px">
<h2>ExpressLRS TX</h2><p>Firmware 3.5.3 &middot; 2.4 GHz</p>
<label>Packet rate <select><option>500Hz</option><option selected>250Hz</option></select></label><br><br>
<label>Telemetry ratio <select><option selected>1:128</option></select></label><br><br>
<label>Binding phrase <input value="hit-gcs"></label><br><br>
<button>Save</button></body></html>"""
class _Elrs(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200); self.send_header("Content-Type", "text/html")
        self.end_headers(); self.wfile.write(ELRS_HTML)
    def log_message(self, *a): pass
elrs_srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _Elrs)
threading.Thread(target=elrs_srv.serve_forever, daemon=True).start()
ELRS_URL = f"http://127.0.0.1:{elrs_srv.server_address[1]}"
settings().setValue("elrs/url", ELRS_URL)
opened_external = []
g.QDesktopServices.openUrl = lambda url: opened_external.append(url.toString()) or True

app = QApplication(sys.argv)
win = g.GroundControlStation()
win.resize(1300, 820)
win.show()

def pump(sec):
    end = time.time() + sec
    while time.time() < end:
        app.processEvents(); time.sleep(0.02)

def answer_yes():
    w = app.activeModalWidget()
    if isinstance(w, QMessageBox):
        print("  modal:", w.windowTitle(), flush=True)
        w.button(QMessageBox.StandardButton.Yes).click()
t = QTimer(); t.timeout.connect(answer_yes); t.start(200)

dpr = None
def gpt(widget, pos=None):
    p = widget.mapToGlobal(pos if pos is not None else widget.rect().center())
    return int(p.x() * dpr), int(p.y() * dpr)
def xclick(x, y):
    subprocess.run(["xdotool", "mousemove", str(x), str(y), "click", "1"], check=True)
    pump(0.6)
def xkey(k):
    subprocess.run(["xdotool", "key", k], check=True); pump(0.6)
def wid():
    return str(int(win.winId()))

def shot(path):
    pump(0.8)
    # the X server's pixels, not Qt's re-render: this is what the operator sees
    app.primaryScreen().grabWindow(0).save(path)

pump(4)
dpr = win.devicePixelRatio()
subprocess.run(["xdotool", "windowactivate", "--sync", wid()])
pump(0.5)

# ---- a. button placement ------------------------------------------------
sb = win.settings_btn
data_btn, plan_btn = win.tab_buttons[0], win.tab_buttons[1]
sg = sb.mapTo(win, QPoint(0, 0)); dg = data_btn.mapTo(win, QPoint(0, 0)); pg = plan_btn.mapTo(win, QPoint(0, 0))
ag = win.arm_btn.mapTo(win, QPoint(0, 0))
header = sb.parentWidget()
right_gap = header.width() - (sb.geometry().right() + 1)
check("a", sb.isVisible() and sb.parentWidget() is data_btn.parentWidget()
      and abs((sg.y() + sb.height() / 2) - (dg.y() + data_btn.height() / 2)) <= 1
      and sg.x() > ag.x() and right_gap <= 16,
      f"settings x={sg.x()} y={sg.y()} h={sb.height()}, Data y={dg.y()}, Plan y={pg.y()}, "
      f"arm x={ag.x()}, gap to right edge={right_gap}px (header margin 14), header w={header.width()}")

def overlay():
    return win._settings_overlay

def check_geom(key, label):
    ov = overlay(); pr = ov.panel.geometry()
    W, H = win.width(), win.height()
    ew = min(max(int(W * .7), ov.MIN_W), W - 32); eh = min(max(int(H * .7), ov.MIN_H), H - 32)
    cx, cy = pr.x() + pr.width() / 2, pr.y() + pr.height() / 2
    ok = (ov.geometry() == win.rect() and abs(cx - W / 2) <= 1 and abs(cy - H / 2) <= 1
          and pr.width() == ew and pr.height() == eh)
    check(key, ok, f"{label}: window {W}x{H}, panel {pr.width()}x{pr.height()} at "
          f"({pr.x()},{pr.y()}), expected {ew}x{eh}, centre off by "
          f"({cx - W/2:+.1f},{cy - H/2:+.1f})")

# ---- b. opens centred (real click on the button) ---------------------------
xclick(*gpt(sb))
check("b", overlay() is not None and overlay().isVisible(), "popup visible after real click")
check_geom("b", "opened")

# ---- c. resize / maximize ------------------------------------------------
for w, h in [(1000, 700), (1500, 880), (800, 560)]:
    win.showNormal(); pump(0.3)
    subprocess.run(["xdotool", "windowsize", "--sync", wid(), str(int(w * dpr)), str(int(h * dpr))])
    pump(0.8)
    check_geom("c", f"resized to ~{w}x{h}")
win.showMaximized(); pump(1.5)
check("c", win.isMaximized(), f"maximized state={win.isMaximized()}")
check_geom("c", "maximized")
win.showNormal(); pump(1.0)
check_geom("c", "restored")
win.resize(1300, 820); pump(0.8)

# ---- d. side panel -------------------------------------------------------
ov = overlay()
check("d", ov.pages.currentWidget() is ov.failsafe_page
      and [b.text() for b in ov.side_buttons] == ["Fail Safe", "ELRS"],
      f"tabs {[b.text() for b in ov.side_buttons]}, Fail Safe selected by default")
xclick(*gpt(ov.side_buttons[0]))
check("d", ov.pages.currentWidget() is ov.failsafe_page and ov.failsafe_page.isVisible(),
      "real click on the Fail Safe tab shows the page")
fs = ov.failsafe_page
unknown = [n for n in fs.PARAMS if fs._widgets[n].isEnabled()]
check("e", not unknown and fs.low_volt.text() == "--", f"disconnected: all controls disabled, spin shows '{fs.low_volt.text()}'")
shot(os.path.join(HERE, "shot_disconnected.png"))

# ---- f. close three ways (while disconnected) ------------------------------
def closed():
    return win._settings_overlay is None
xclick(*gpt(ov.close_btn)); check("f", closed(), "X button closes")
xclick(*gpt(sb)); ov = overlay()
xclick(*gpt(ov.failsafe_page.low_volt)); xkey("Escape")
check("f", closed(), "Esc closes (focus inside a spin box)")
xclick(*gpt(sb)); ov = overlay()
xkey("Escape"); check("f", closed(), "Esc closes (just opened)")
xclick(*gpt(sb)); ov = overlay()
top_left = gpt(win, QPoint(40, 300))            # over the Actions panel / map
xclick(*top_left); check("f", closed(), "click outside (left side) closes")
xclick(*gpt(sb)); ov = overlay()
xclick(*gpt(win, QPoint(win.width() // 2, win.height() - 30)))
check("f", closed(), "click outside (below panel, over the map) closes")
xclick(*gpt(sb)); ov = overlay()
xclick(*gpt(ov.panel, QPoint(ov.panel.width() - 40, ov.panel.height() - 80)))
check("f", not closed(), "click INSIDE the panel does not close")
xclick(*gpt(ov.close_btn))

# ---- ELRS tab: the module's web page by URL ------------------------------
def wait_load(page, sec=10):
    end = time.time() + sec
    while time.time() < end and page.status_label.text().startswith(("Connecting", "Put the")):
        pump(0.2)
    pump(0.5)

xclick(*gpt(sb)); ov = overlay(); el = ov.elrs_page
check("g", el.view is None, "no web view built until the ELRS tab is shown")
xclick(*gpt(ov.side_buttons[1]))
check("g", ov.pages.currentWidget() is el, "real click on the ELRS tab shows the page")
wait_load(el)
check("g", el.url_edit.text().rstrip("/") == ELRS_URL and el.view.title() == "ExpressLRS"
      and el.status_label.text().startswith("Connected"),
      f"saved URL loaded on first show: '{el.url_edit.text()}', title '{el.view.title()}', "
      f"status '{el.status_label.text()}'")
shot(os.path.join(HERE, "shot_elrs.png"))
# no scheme typed: still http
xclick(*gpt(el.url_edit)); xkey("ctrl+a")
subprocess.run(["xdotool", "type", "--delay", "30", ELRS_URL.split("//")[1]]); xkey("Return")
wait_load(el)
check("g", el.url_edit.text().startswith("http://") and el.view.title() == "ExpressLRS",
      f"bare host:port typed -> '{el.url_edit.text()}', title '{el.view.title()}'")
# unreachable
xclick(*gpt(el.url_edit)); xkey("ctrl+a")
subprocess.run(["xdotool", "type", "--delay", "30", "http://127.0.0.1:1"]); xkey("Return")
wait_load(el, 15)
check("g", el.status_label.text().startswith("Could not reach"),
      f"unreachable URL: '{el.status_label.text()[:70]}...'")
# not a web address: refused, nothing loaded
before = el.view.url().toString()
xclick(*gpt(el.url_edit)); xkey("ctrl+a")
subprocess.run(["xdotool", "type", "--delay", "30", "file:///etc/passwd"]); xkey("Return")
check("g", el.status_label.text().startswith("Not a web address") and el.view.url().toString() == before,
      f"file:// refused: '{el.status_label.text()}', view still on {el.view.url().toString()}")
# preset fills the box
xclick(*gpt(el.preset_buttons[0]))
check("g", el.url_edit.text().rstrip("/") == "http://10.0.0.1", f"preset -> '{el.url_edit.text()}'")
# open in the system browser
xclick(*gpt(el.url_edit)); xkey("ctrl+a")
subprocess.run(["xdotool", "type", "--delay", "30", ELRS_URL]); xkey("Return"); wait_load(el)
xclick(*gpt(el.browser_btn))
check("g", opened_external and opened_external[-1].rstrip("/") == ELRS_URL,
      f"Open in Browser -> {opened_external}")
# clicks inside the web page and Esc from inside it
xclick(*gpt(el.view, QPoint(60, 60)))
check("f", not closed(), "click inside the ELRS web page does not close")
xkey("Escape")
check("f", closed(), "Esc closes with focus inside the ELRS web page")
# the URL is remembered
xclick(*gpt(sb)); ov = overlay(); el = ov.elrs_page
check("g", el.url_edit.text().rstrip("/") == ELRS_URL, f"reopened: URL box shows '{el.url_edit.text()}'")
xclick(*gpt(ov.close_btn))

# ---- e. connect and exercise every control ---------------------------------
fc = subprocess.Popen([sys.executable, os.path.join(TOOLS, "fake_param_fc.py")] + ([MISSING] if MISSING else []))
pump(1.5)
win.toggle_connection(); pump(6)
check("e", win.mav_thread is not None, "connected to fake FC")
xclick(*gpt(sb)); ov = overlay(); fs = ov.failsafe_page
end = time.time() + 15
while time.time() < end and fs.status_label.text().startswith("Reading"):
    pump(0.2)
state = json.load(open(os.path.join(HERE, "params_state.json")))
shown = {n: fs.vehicle.get(n) for n in fs.PARAMS}
check("e", list(fs.checks) == PROFILE["checks"]
      and fs._widgets[PROFILE["radio"]] is fs.radio_action
      and fs._widgets[PROFILE["pwm"]] is fs.fs_pwm,
      f"Radio: dropdown on {PROFILE['radio']}, FS Pwm on {PROFILE['pwm']}; GCS {list(fs.checks)}")
check("e", all(n in fs.missing if n not in state else abs(shown[n] - state[n]) < 1e-6 for n in fs.PARAMS),
      f"page shows vehicle values on open: {shown}; status='{fs.status_label.text()}'")
st = PROFILE["start"]
check("e", fs.low_volt.text() == st["volt"] and fs.low_timer.text() in ("10", "--")
      and fs.fs_pwm.text() == st["pwm"] and fs.batt_action.currentText() == st["batt"]
      and fs.radio_action.currentText() == st["radio"]
      and not any(cb.isChecked() for cb in fs.checks.values()),
      f"widgets: volt={fs.low_volt.text()} mah={fs.low_mah.text()} timer={fs.low_timer.text()} "
      f"batt={fs.batt_action.currentText()} radio={fs.radio_action.currentText()} "
      f"pwm={fs.fs_pwm.text()}")
# both option lists, text and value, exactly as Mission Planner has them
for combo, want in ((fs.batt_action, PROFILE["batt"]), (fs.radio_action, PROFILE["radio_list"])):
    items = [combo.itemText(i) for i in range(combo.count())]
    check("e", items == want and [combo.itemData(i) for i in range(len(want))] == list(range(len(want))),
          f"option list: {items}")
shot(os.path.join(HERE, "shot_loaded.png"))
if MISSING:
    w = fs._widgets[MISSING]
    check("e", not w.isEnabled() and MISSING in fs.status_label.text(),
          f"missing {MISSING}: disabled, status='{fs.status_label.text()}'")

def type_into(spin, text):
    xclick(*gpt(spin))
    xkey("ctrl+a")
    subprocess.run(["xdotool", "type", "--delay", "40", text]); pump(0.3)
    xkey("Return")

def tick(cb):
    xclick(*gpt(cb, QPoint(8, cb.height() // 2)))

type_into(fs.low_volt, "11.1")
type_into(fs.low_mah, "1200")
if not MISSING: type_into(fs.low_timer, "25")
type_into(fs.fs_pwm, "960")
# combos: real click to open, then choose with the keyboard
xclick(*gpt(fs.batt_action)); pump(0.5)
xkey("Down"); xkey("Return")
xclick(*gpt(fs.radio_action)); pump(0.5)
shot(os.path.join(HERE, "shot_radio_dropdown.png"))
xkey("End"); xkey("Return")
for cb in fs.checks.values():
    tick(cb)
last_radio = len(PROFILE["radio_list"]) - 1
expected = {"BATT_LOW_VOLT": 11.1, "BATT_LOW_MAH": 1200, PROFILE["pwm"]: 960,
            "BATT_FS_LOW_ACT": 1, PROFILE["radio"]: last_radio}
expected.update({n: 1 for n in PROFILE["checks"]})
if not MISSING: expected["BATT_LOW_TIMER"] = 25
check("e", {k: round(v, 3) for k, v in fs.staged.items()} == {k: float(v) for k, v in expected.items()},
      f"staged after edits: {fs.staged}; write button '{fs.write_btn.text()}'")
shot(os.path.join(HERE, "shot_staged.png"))
xclick(*gpt(fs.write_btn))
pump(6)
state = json.load(open(os.path.join(HERE, "params_state.json")))
check("e", all(abs(state[k] - v) < 1e-4 for k, v in expected.items()) and not fs.staged,
      f"vehicle now holds {state}; staged={fs.staged}; status='{fs.status_label.text()}'")
shot(os.path.join(HERE, "shot_written.png"))
# reopen: values shown are the saved ones
xclick(*gpt(ov.close_btn)); xclick(*gpt(sb)); ov = overlay(); fs = ov.failsafe_page; pump(3)
check("e", fs.low_volt.text() == "11.10" and fs.low_mah.text() == "1200" and fs.fs_pwm.text() == "960"
      and fs.batt_action.currentText() == PROFILE["batt"][1]
      and fs.radio_action.currentText() == PROFILE["radio_list"][-1]
      and all(cb.isChecked() for cb in fs.checks.values())
      and (MISSING or fs.low_timer.text() == "25"),
      f"after reopen: volt={fs.low_volt.text()} mah={fs.low_mah.text()} timer={fs.low_timer.text()} "
      f"batt={fs.batt_action.currentText()} radio={fs.radio_action.currentText()} pwm={fs.fs_pwm.text()}")
# untick+retick must not stage anything
cb = list(fs.checks.values())[-1]
tick(cb); tick(cb)
check("e", not fs.staged, f"toggle back and forth stages nothing: {fs.staged}")
# the radio dropdown alone: back to the first entry, written and confirmed
xclick(*gpt(fs.radio_action)); pump(0.5)
xkey("Home"); xkey("Return")
check("e", fs.staged == {PROFILE["radio"]: 0.0}, f"radio -> first entry, staged={fs.staged}")
xclick(*gpt(fs.write_btn)); pump(4)
state = json.load(open(os.path.join(HERE, "params_state.json")))
check("e", state[PROFILE["radio"]] == 0 and not fs.staged
      and fs.radio_action.currentText() == PROFILE["radio_list"][0],
      f"vehicle {PROFILE['radio']}={state[PROFILE['radio']]}, shown '{fs.radio_action.currentText()}'")
shot(os.path.join(HERE, "shot_final.png"))
xkey("Escape"); check("f", closed(), "Esc closes while connected")

win.toggle_connection(); pump(1)
fc.terminate()
summary = {k: all(ok for ok, _ in v) for k, v in sorted(RESULTS.items())}
print("SUMMARY", json.dumps(summary))
os._exit(0 if all(summary.values()) else 1)
