"""Every Swarm number box has room for its widest value (e.g. '300 m'),
so nothing is clipped on Windows fonts. Run:
    QT_QPA_PLATFORM=offscreen python tools/swarm_spin_width_check.py"""
import os, sys
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "GCS_Project"))
from PyQt6.QtCore import QTimer, QEventLoop
from PyQt6.QtWidgets import QApplication
import gcs_frontend_pyqt6 as g
app = QApplication(sys.argv)
w = g.GroundControlStation(); w.show(); w._switch_tab(4); sw = w._swarm_window
sw.resize(1280, 680)
l = QEventLoop(); QTimer.singleShot(2500, l.quit); l.exec()
bad = []
for name in ("takeoff_alt", "takeoff_step", "min_h", "min_v", "lost_s", "low_batt", "rtl_base", "rtl_step"):
    s = getattr(sw, name)
    s.setValue(s.maximum())
    le = s.lineEdit()
    need = le.fontMetrics().horizontalAdvance(s.text())
    room = le.contentsRect().width()
    print(f"{name:13s} width {s.width():3d}  text '{s.text()}' needs {need:3d}  edit room {room:3d}  {'OK' if room >= need else 'CLIPPED'}")
    if room < need: bad.append(name)
    s.setValue(s.minimum())
ctl = sw.hsplit.widget(2)
print("panel width", ctl.width(), "content needs", ctl.widget().minimumSizeHint().width())
print("RESULT", "PASS" if not bad else f"FAIL {bad}")
os._exit(1 if bad else 0)
