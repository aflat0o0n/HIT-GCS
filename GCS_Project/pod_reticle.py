#!/usr/bin/env python3
"""
pod_reticle.py — drag anywhere on the video to slew the gimbal.

Press, drag, release. Displacement from the press point becomes a RATE,
exactly like the on-screen joystick: the further you drag, the faster it
goes, and releasing stops it. That mirrors 0x07's own semantics, which
is a rate command that keeps running until it is sent 0,0.

    from pod_reticle import ReticleDrag
    self.reticle_drag = ReticleDrag(self.pod_thread, self.camera_view,
                                    features=self.pod_features)

It installs itself as an event filter on the widget, so no subclassing
and no edits to CameraView's own mouse handlers. If the widget already
consumes left-drag for something else, pass button=Qt.MouseButton.RightButton.

Why a rate and not a position
-----------------------------
Mapping a drag to an absolute angle needs the camera's field of view to
convert pixels to degrees, and the MT11's FOV changes with zoom across a
6:1 range on the visible channel alone. A rate needs no such conversion
and degrades gracefully: it is simply slower or faster, never wrong.

Zoom scaling
------------
The pod's own manual notes that gimbal rotation speed decreases as zoom
increases, because the same angular movement sweeps far more of the
frame when zoomed in. This scales the commanded rate down by the zoom
factor too, so a drag of a given length feels the same at 1x and at 20x.
"""

from __future__ import annotations

from PyQt6.QtCore import QObject, QEvent, QPoint, Qt, QTimer, pyqtSignal


class ReticleDrag(QObject):
    """Turns press-drag-release on a widget into 0x07 rate commands."""

    # Emitted with the live rate so an overlay can draw the drag vector.
    dragging = pyqtSignal(bool, int, int)   # active, yaw_rate, pitch_rate

    DEADZONE_PX = 8        # ignore the wobble in a click that meant to be a click
    FULL_SCALE_PX = 140    # drag distance that commands 100% rate
    MAX_RATE = 100
    REPEAT_MS = 120        # resend cadence; the pod holds the last rate
    INVERT_PITCH = True    # drag UP should look UP

    def __init__(self, pod_thread, widget, features=None,
                 button=Qt.MouseButton.LeftButton, parent=None):
        super().__init__(parent or widget)
        self._thread = pod_thread
        self._widget = widget
        self._features = features
        self._button = button
        self._origin: QPoint | None = None
        self._last = (0, 0)
        # A repeat timer, not one command per mouse-move event. Mouse
        # moves arrive in bursts and can stop entirely while the button
        # is still held at full deflection - without the repeat the pod
        # would carry on at whatever rate the last burst happened to end
        # on, which is the classic runaway.
        self._timer = QTimer(self)
        self._timer.setInterval(self.REPEAT_MS)
        self._timer.timeout.connect(self._repeat)
        widget.installEventFilter(self)

    # ------------------------------------------------------------- helpers

    def _zoom_scale(self) -> float:
        """1.0 at wide, falling as zoom rises. Matches the pod's own
        behaviour of slowing down when zoomed in."""
        if self._features is None:
            return 1.0
        z = self._features.zoom
        if not z or z <= 1.0:
            return 1.0
        return max(0.12, 1.0 / (z ** 0.5))

    def _rate_from(self, pos) -> tuple[int, int]:
        dx = pos.x() - self._origin.x()
        dy = pos.y() - self._origin.y()
        if (dx * dx + dy * dy) ** 0.5 < self.DEADZONE_PX:
            return 0, 0
        scale = self.MAX_RATE / self.FULL_SCALE_PX * self._zoom_scale()
        yaw = int(max(-self.MAX_RATE, min(self.MAX_RATE, dx * scale)))
        pitch = int(max(-self.MAX_RATE, min(self.MAX_RATE, dy * scale)))
        if self.INVERT_PITCH:
            pitch = -pitch
        return yaw, pitch

    def _send(self, yaw: int, pitch: int) -> None:
        rotate_fn = getattr(self._thread, "cmd_rotate", None)
        if not callable(rotate_fn):
            return
        self._last = (yaw, pitch)
        try:
            rotate_fn(yaw, pitch)
        except (OSError, RuntimeError):
            # The thread can go away mid-drag on shutdown. Losing a rate
            # command is survivable; a traceback out of an event filter
            # is not.
            self._timer.stop()
            self._origin = None

    def _repeat(self) -> None:
        self._send(*self._last)

    def _stop(self) -> None:
        self._timer.stop()
        self._origin = None
        self._last = (0, 0)
        # Send the stop twice. 0x07 runs over UDP and a dropped stop
        # leaves the gimbal slewing with nothing to halt it; the second
        # costs nothing and removes that failure mode.
        self._send(0, 0)
        self._send(0, 0)
        self.dragging.emit(False, 0, 0)

    # -------------------------------------------------------------- filter

    def eventFilter(self, obj, event):
        if obj is not self._widget:
            return False
        et = event.type()

        if et == QEvent.Type.MouseButtonPress and event.button() == self._button:
            self._origin = event.position().toPoint()
            self._last = (0, 0)
            self._timer.start()
            # A closed-loop goto must not fight a hand on the stick.
            # getattr, not a bare call: this filter is meant to attach to
            # any thread object, and a missing cancel_goto should not turn
            # a mouse press into a traceback.
            cancel = getattr(self._thread, "cancel_goto", None)
            if callable(cancel):
                cancel()
            self.dragging.emit(True, 0, 0)
            return False          # let the widget see the press too

        if et == QEvent.Type.MouseMove and self._origin is not None:
            yaw, pitch = self._rate_from(event.position().toPoint())
            self._send(yaw, pitch)
            self.dragging.emit(True, yaw, pitch)
            return False

        if et == QEvent.Type.MouseButtonRelease and self._origin is not None:
            self._stop()
            return False

        # Losing the window mid-drag must not leave the gimbal running.
        if et in (QEvent.Type.Leave, QEvent.Type.FocusOut,
                  QEvent.Type.WindowDeactivate, QEvent.Type.Hide):
            if self._origin is not None:
                self._stop()
            return False

        return False

    def detach(self) -> None:
        if self._origin is not None:
            self._stop()
        self._timer.stop()
        self._widget.removeEventFilter(self)
