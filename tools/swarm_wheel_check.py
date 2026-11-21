"""The Swarm window's number boxes and link drop-down ignore the mouse wheel
unless clicked into first (scrolling the panel must not change a safety
limit). Run: QT_QPA_PLATFORM=offscreen python tools/swarm_wheel_check.py"""
import os, sys
os.environ.setdefault("QTWEBENGINE_CHROMIUM_FLAGS", "--no-sandbox")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "GCS_Project"))
from PyQt6.QtCore import QPoint, QPointF, Qt, QTimer, QEventLoop
from PyQt6.QtGui import QWheelEvent
from PyQt6.QtWidgets import QApplication
import gcs_frontend_pyqt6 as g
app = QApplication(sys.argv)
w = g.GroundControlStation(); w.show()
w._switch_tab(4); sw = w._swarm_window
l = QEventLoop(); QTimer.singleShot(2000, l.quit); l.exec()
def wheel(widget, up=True):
    c = QPointF(widget.width() / 2, widget.height() / 2)
    ev = QWheelEvent(c, widget.mapToGlobal(c), QPoint(0, 0), QPoint(0, 120 if up else -120),
                     Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)
    QApplication.sendEvent(widget, ev)
spin = sw.min_h
before = spin.value()
for _ in range(5): wheel(spin)
after_unfocused = spin.value()
spin.setFocus(); QApplication.processEvents()
wheel(spin)
after_focused = spin.value()
combo = sw.link_type; ci = combo.currentIndex(); wheel(combo, up=False); ci2 = combo.currentIndex()
print("spin unfocused:", before, "->", after_unfocused, "| focused one notch ->", after_focused,
      "| combo unfocused:", ci, "->", ci2)
ok = after_unfocused == before and after_focused != before and ci == ci2
print("WHEEL CHECK", "PASS" if ok else "FAIL")
os._exit(0 if ok else 1)
