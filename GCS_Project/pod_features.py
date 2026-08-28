#!/usr/bin/env python3
"""
pod_features.py — the MT11 SDK features the GCS does not expose yet.

Design
------
This does NOT open a second socket. A second socket to the pod steals
replies from the telemetry thread and both links then look dead - the
same reason PodCalibrationDialog drives the existing thread instead of
its own connection.

Instead it pushes work into PodTelemetryThread._cmds, the queue the
thread already drains once per poll. Everything therefore runs on the
pod thread, on the pod thread's socket, serialised with attitude polling.
queue.Queue is thread-safe, so the GUI thread can enqueue freely.

Replies come back through Qt signals. Signals are emitted from the pod
thread and delivered to the GUI thread by Qt's queued connections, which
is the only safe way to cross that boundary.

Wiring, in gcs_frontend_pyqt6.py after self.pod_thread.start():

    from pod_features import MT11Features
    self.pod_features = MT11Features(self.pod_thread, self)
    self.pod_features.state.connect(self.on_pod_features_state)
    self.pod_features.feedback.connect(self.camera_view.set_status)

Command IDs and payloads come from mt11_protocol, which is transcribed
from MT11_Manual_SDK.pdf and self-verifies against the manual's worked
frames. Do not re-derive them here.
"""

from __future__ import annotations

import time

from PyQt6.QtCore import QObject, QTimer, pyqtSignal, pyqtSlot

from mt11_protocol import (
    Cmd, Source, WIDE_HANDOVER, SETTABLE_MAIN, SETTABLE_SUB,
    TRANSMISSION_INFO, FUNC_PHOTO, FUNC_RECORD, FUNC_ZOOM_LINKAGE,
    PALETTE, PALETTE_RESERVED, THERMAL_GAIN, THERMAL_W, THERMAL_H,
    absolute_zoom, manual_focus, auto_focus, set_stitch_mode,
    photo_record, temp_at_point, temp_in_box, set_palette, set_thermal_gain,
    parse_zoom, parse_stitch_mode, parse_camera_state, parse_laser_coords,
    parse_palette, parse_thermal_gain, parse_temp_point, parse_temp_box,
)

# Palette choices for a combo box: the Reserved slot is excluded because
# the pod does not accept it.
PALETTE_CHOICES = [(name, value) for value, name in sorted(PALETTE.items())
                   if value not in PALETTE_RESERVED]

# Source choices the operator may actually pick. Wide-angle is absent on
# purpose: 0x11 does not accept it. The pod switches to the wide sensor
# by itself below WIDE_HANDOVER and then REPORTS it via 0x10, which is
# what wide_live below surfaces.
SOURCE_CHOICES = [
    ("Zoom", Source.ZOOM),
    ("Thermal", Source.THERMAL),
    ("Zoom + Thermal", Source.ZOOM_THERMAL),
]
SUB_CHOICES = [("Zoom", Source.ZOOM), ("Thermal", Source.THERMAL)]


class MT11Features(QObject):
    """Feature commands and slow-poll state for the MT11."""

    # Merged snapshot of everything this polls. Keys are only present
    # once the pod has answered for them.
    state = pyqtSignal(dict)
    # Human-readable one-liners for the status bar.
    feedback = pyqtSignal(str)

    POLL_MS = 1000          # slow poll; attitude runs at 10 Hz separately
    REPLY_TIMEOUT = 0.4

    def __init__(self, pod_thread, parent=None):
        super().__init__(parent)
        self._thread = pod_thread
        self._state: dict = {}
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll)
        self._timer.start(self.POLL_MS)

    # ----------------------------------------------------------- plumbing

    def _enqueue(self, fn, *args) -> None:
        if self._thread is not None:
            self._thread._enqueue(fn, *args)

    def _send(self, cmd_id: int, data: bytes = b"") -> None:
        """Fire and forget. Used for commands with no ACK, and for ones
        whose ACK we do not need."""
        self._enqueue(lambda pod: pod.send(cmd_id, data))

    def _ask(self, cmd_id: int, data: bytes, key: str, decode) -> None:
        """Request on the pod thread, decode, merge into state, emit.

        Runs inside the enqueued callable, i.e. on the pod thread. It may
        swallow one attitude frame while it waits, which is why the poll
        is 1 Hz against attitude's 10 Hz.
        """
        def job(pod):
            try:
                payload, _ = pod.request(cmd_id, data, self.REPLY_TIMEOUT)
            except OSError:
                return
            if payload is None:
                return
            try:
                value = decode(payload)
            except Exception:
                return
            if value is None:
                return
            self._state[key] = value
            self._state["t"] = time.monotonic()
            self.state.emit(dict(self._state))

        self._enqueue(job)

    def _poll(self) -> None:
        """One round of slow reads.

        Zoom comes from 0x18. It does NOT come from 0x0F: that command's
        ACK is a status byte, and reading it as a level is what made the
        old mt11_zoom.py report nonsense.
        """
        self._ask(Cmd.CURRENT_ZOOM, b"", "zoom", parse_zoom)
        self._ask(Cmd.GET_STITCH_MODE, b"", "sources", parse_stitch_mode)
        self._ask(Cmd.CAMERA_STATE, b"", "camera", parse_camera_state)
        self._ask(Cmd.GET_PALETTE, b"", "palette", parse_palette)
        self._ask(Cmd.GET_THERMAL_GAIN, b"", "gain", parse_thermal_gain)

    # ------------------------------------------------------------ queries

    @property
    def zoom(self) -> float | None:
        return self._state.get("zoom")

    @property
    def wide_live(self) -> bool:
        """True only when the pod itself reports the wide-angle sensor.

        This is the ONLY positive confirmation the wide camera is on air.
        A low zoom number is necessary but not sufficient - standard zoom
        multiplies into the effective level and has no independent getter.
        """
        return bool(self._state.get("sources", {}).get("wide_active"))

    @property
    def tf_card_present(self) -> bool:
        return self._state.get("camera", {}).get("record") != "NO TF CARD"

    @property
    def recording(self) -> bool:
        return self._state.get("camera", {}).get("record") == "recording"

    # ------------------------------------------------------------ capture

    @pyqtSlot()
    def photo(self) -> None:
        """0x0C func 0. Returns NO ACK, so success arrives later as an
        unsolicited 0x0B, or not at all."""
        if not self.tf_card_present:
            self.feedback.emit("No TF card - photo will fail")
            return
        self._send(Cmd.PHOTO_RECORD, photo_record(FUNC_PHOTO))
        self.feedback.emit("Photo captured")

    @pyqtSlot()
    def toggle_record(self) -> None:
        """0x0C func 2 toggles. There is no separate start and stop, so
        the current state must come from 0x0A."""
        if not self.tf_card_present:
            self.feedback.emit("No TF card - recording will fail")
            return
        was = self.recording
        self._send(Cmd.PHOTO_RECORD, photo_record(FUNC_RECORD))
        self.feedback.emit("Stopping recording" if was else "Recording")
        QTimer.singleShot(1200, self._poll)

    @pyqtSlot()
    def toggle_zoom_linkage(self) -> None:
        """0x0C func 10. Toggle only - read 0x0A to learn the result.
        Zoom linkage ties the thermal camera's digital zoom to the
        visible zoom so both views frame the same scene."""
        self._send(Cmd.PHOTO_RECORD, photo_record(FUNC_ZOOM_LINKAGE))
        QTimer.singleShot(1200, self._poll)

    # --------------------------------------------------------------- zoom

    @pyqtSlot(float)
    def set_zoom(self, level: float) -> None:
        """0x0F absolute zoom, 1.0-30.9."""
        self._send(Cmd.ABSOLUTE_ZOOM, absolute_zoom(level))
        QTimer.singleShot(1500, self._poll)

    @pyqtSlot()
    def go_wide(self) -> None:
        """Drive the visible channel onto the wide-angle camera.

        Standard zoom (0x05) and absolute zoom (0x0F) are independent and
        multiply together, so absolute 1.0x alone does not guarantee a
        wide view. This clears standard zoom first, then sets absolute.
        """
        def job(pod):
            for _ in range(20):
                pod.request(Cmd.MANUAL_ZOOM, b"\xff", 0.2)
            pod.request(Cmd.MANUAL_ZOOM, b"\x00", 0.3)
            pod.request(Cmd.ABSOLUTE_ZOOM, absolute_zoom(1.0), 0.5)

        self._enqueue(job)
        self.feedback.emit("Going wide")
        QTimer.singleShot(2500, self._poll)

    # -------------------------------------------------------------- focus

    @pyqtSlot(int, int, int, int)
    def focus_at(self, x: int, y: int, view_w: int, view_h: int) -> None:
        """0x04 auto focus at a point in the video.

        TRAP: in zoom+thermal dual view the pod's x range is HALF the
        stream width, so a coordinate measured on the full frame lands on
        the wrong half. Halve it when a stitched source is live.
        """
        main = self._state.get("sources", {}).get("main_raw")
        if main in (Source.ZOOM_THERMAL, Source.WIDE_THERMAL,
                    Source.ZOOM_WIDE):
            x //= 2
        self._send(Cmd.AUTO_FOCUS, auto_focus(int(x), int(y)))
        self.feedback.emit(f"Focus at {x},{y}")

    @pyqtSlot(int)
    def focus(self, direction: int) -> None:
        """0x06. +1 farther, -1 nearer, 0 stop. Always send the stop."""
        self._send(Cmd.MANUAL_FOCUS, manual_focus(max(-1, min(1, direction))))

    # ------------------------------------------------------------ sources

    @pyqtSlot(int, int)
    def set_sources(self, main: int, sub: int) -> None:
        """0x11. Refuses wide-angle rather than sending an undefined value.

        Wide-angle is READ-ONLY in this protocol: it appears in the 0x10
        request enum and the 0x11 ACK enum but not the 0x11 send enum.
        """
        try:
            data = set_stitch_mode(main, sub)
        except ValueError as exc:
            self.feedback.emit(str(exc))
            return
        self._send(Cmd.SET_STITCH_MODE, data)
        self.feedback.emit("Video source changed - reconnect the stream")
        QTimer.singleShot(1200, self._poll)

    # ------------------------------------------------------------- ranging

    @pyqtSlot()
    def read_laser(self) -> None:
        """0x17 target coordinates, degE7 WGS84.

        Requires FC firmware 4.6.0+ over the SIYI protocol for the pod to
        have position at all; without it the coordinates never populate.
        """
        self._ask(Cmd.LASER_COORDS, b"", "laser", parse_laser_coords)

    # ------------------------------------------------------------- thermal

    @pyqtSlot(int, int)
    def temp_point(self, x: int, y: int) -> None:
        """0x12. Coordinates are in the THERMAL frame (640x512), not the
        visible stream's - a point picked off a 1080p view must be scaled
        first. See temp_point_norm()."""
        self._ask(Cmd.TEMP_AT_POINT, temp_at_point(int(x), int(y)),
                  "temp_point", parse_temp_point)

    @pyqtSlot(float, float)
    def temp_point_norm(self, u: float, v: float) -> None:
        """Same, from normalised 0..1 click coordinates. Use this from the
        video widget so the thermal frame size stays in one place."""
        self.temp_point(int(u * (THERMAL_W - 1)), int(v * (THERMAL_H - 1)))

    @pyqtSlot(int, int, int, int, int)
    def temp_box(self, x0: int, y0: int, x1: int, y1: int,
                 mode: int = 1) -> None:
        """0x13. mode 0 off, 1 single, 2 continuous at 5 Hz.

        Continuous mode makes the pod push results at 5 Hz whether or not
        anything asks, so remember to send mode 0 when the operator is
        finished rather than leaving it streaming.
        """
        self._ask(Cmd.TEMP_IN_BOX,
                  temp_in_box(int(x0), int(y0), int(x1), int(y1), int(mode)),
                  "temp_box", parse_temp_box)

    @pyqtSlot()
    def temp_box_off(self) -> None:
        self.temp_box(0, 0, 1, 1, 0)

    @pyqtSlot()
    def temp_full_frame(self) -> None:
        """Whole-image min/max - a box covering the entire thermal frame."""
        self.temp_box(0, 0, THERMAL_W - 1, THERMAL_H - 1, 1)

    # ------------------------------------------------------- thermal image

    @pyqtSlot(int)
    def set_palette(self, value: int) -> None:
        """0x1B pseudo-colour. Slot 1 is Reserved and is refused."""
        try:
            data = set_palette(value)
        except ValueError as exc:
            self.feedback.emit(str(exc))
            return
        self._ask(Cmd.SET_PALETTE, data, "palette", parse_palette)
        self.feedback.emit(f"Palette: {PALETTE.get(value, value)}")

    @pyqtSlot(bool)
    def set_gain(self, high: bool) -> None:
        """0x38. Gain sets the measurable RANGE, not just sensitivity:
        high gain tops out at +150 C, so a hotter target reads nothing at
        all until you switch to low."""
        self._ask(Cmd.SET_THERMAL_GAIN, set_thermal_gain(high),
                  "gain", parse_thermal_gain)
        self.feedback.emit(f"Thermal gain: {'high' if high else 'low'}")

    @pyqtSlot()
    def thermal_shutter(self) -> None:
        """0x4F. Manual NUC. The picture freezes for a moment and a click
        is audible - that is the shutter, not a fault. Worth doing when
        the image drifts or shows fixed-pattern shading."""
        self._send(Cmd.THERMAL_SHUTTER)
        self.feedback.emit("Thermal shutter (NUC) triggered")

    # -------------------------------------------------------------- tidy

    def stop(self) -> None:
        self._timer.stop()


def format_features(st: dict) -> str:
    """One compact line for the OSD, complementing format_osd()."""
    bits = []
    zoom = st.get("zoom")
    if zoom is not None:
        lens = "W" if zoom <= WIDE_HANDOVER else "Z"
        bits.append(f"{zoom:.1f}x{lens}")
    src = st.get("sources") or {}
    if src.get("main"):
        bits.append(src["main"])
    if src.get("wide_active"):
        bits.append("WIDE")
    if st.get("palette"):
        bits.append(st["palette"])
    if st.get("gain"):
        bits.append("Hi-G" if st["gain"].startswith("High") else "Lo-G")
    tb = st.get("temp_box")
    if tb:
        bits.append(f"{tb['min']:.0f}/{tb['max']:.0f}C")
    cam = st.get("camera") or {}
    if cam.get("record") == "recording":
        bits.append("REC")
    elif cam.get("record") == "NO TF CARD":
        bits.append("NO TF")
    if cam.get("zoom_linkage"):
        bits.append("LINK")
    laser = st.get("laser")
    if laser:
        bits.append(f"{laser[1]:.5f},{laser[0]:.5f}")
    tp = st.get("temp_point")
    if tp is not None:
        bits.append(f"{tp:.1f}C")
    return "  ".join(bits)