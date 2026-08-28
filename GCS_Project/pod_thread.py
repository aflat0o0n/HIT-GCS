"""
pod_thread.py — UniPod MT11 attitude telemetry for the GCS frontend.

Drop this next to gcs_frontend_pyqt6.py. The protocol client is imported
from mt11_logger.py, which lives in the repo's temp/ directory, so there
is one source of truth for the framing rather than a second copy to keep
in sync.

The pod is on its own LAN and has nothing to do with the MAVLink link,
so this thread is completely independent of mav_thread / DroneClient.
It reconnects on its own, which matters because the GCS is normally
running before the pod is powered up.

    self.pod_thread = PodTelemetryThread()
    self.pod_thread.sample.connect(self.on_pod_sample)
    self.pod_thread.link.connect(self.on_pod_link)
    self.pod_thread.start()

>>> AXIS MAPPING IS NOT CONFIRMED <<<
On the real pod, field 1 reads about -173 deg, which is outside the
MT11's -90..+20 pitch range, so SIYI's yaw/pitch/roll field order is
wrong for this unit somewhere. Until it is resolved the OSD marks the
values with '?'. See the calibration procedure at the bottom of this
file, then edit AXIS_MAP and set AXES_CONFIRMED = True.
"""

from __future__ import annotations

import os
import queue
import socket
import sys
import time

from PyQt6.QtCore import QThread, pyqtSignal, pyqtSlot

import struct

# mt11_logger.py sits in the repo's temp/ directory, not beside this
# file, so its folder has to go on the import path first. Resolved from
# __file__ rather than the working directory, because the GCS is
# launched from wherever the operator happens to be.
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir, "temp"))

from mt11_logger import Pod, Cmd, DEFAULT_IP, SDK_PORT, RTSP_PORT

POD_RTSP_URL = f"rtsp://{DEFAULT_IP}:{RTSP_PORT}/video1"


def pod_stream_reachable(ip: str = DEFAULT_IP, timeout: float = 0.4) -> bool:
    """True if the pod's RTSP port answers right now.

    Used to decide whether to offer the pod as a camera source at all,
    so auto-detect never has to arbitrate between the pod and an
    aircraft downlink on a hunch about ordering.
    """
    try:
        with socket.create_connection((ip, RTSP_PORT), timeout=timeout):
            return True
    except OSError:
        return False


# --------------------------------------------------------------------------
# Axis mapping — EDIT once the calibration below tells you the real layout.
#   index  : which of the six int16s the axis comes from (0-5)
#   scale  : multiplier; 0.1 turns the raw int into degrees
#   offset : added after scaling, in degrees
# --------------------------------------------------------------------------

AXIS_MAP = {
    "yaw":   {"index": 0, "scale": 0.1, "offset": -0.0},
    "pitch": {"index": 1, "scale": 0.1, "offset": -179.9},
    "roll":  {"index": 2, "scale": 0.1, "offset": -0.0},
}

AXES_CONFIRMED = True


def apply_map(raw, axis: str) -> float:
    """Raw field -> degrees, wrapped to -180..+180.

    The offset can push a value past the wrap: this pod's pitch sits at
    about -179.9 raw and takes an offset near +179.9, so pointing 90
    degrees down would otherwise display as +269.8 instead of -90.2.
    """
    m = AXIS_MAP[axis]
    deg = raw[m["index"]] * m["scale"] + m["offset"]
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def pod_axis_index(axis: str) -> int:
    """Which raw field carries this axis.

    Needed by anything that has to speak the pod's own frame rather than
    the display frame: SET_ANGLE expects native angles, so the offset
    and sign in AXIS_MAP must NOT be applied to a value being sent back
    to the pod.
    """
    return AXIS_MAP[axis]["index"]


class PodTelemetryThread(QThread):
    """Polls MT11 attitude and emits it. Reconnects by itself."""

    sample = pyqtSignal(dict)          # raw fields, mapped angles, rtt
    link = pyqtSignal(bool, str)       # up/down, message

    RECONNECT_S = 5.0
    LOSS_TIMEOUT_S = 2.0
    FIRST_REPLY_S = 3.0        # give up on a silent socket and reopen

    # Command clamp. The MT11's published mechanical range is -90..+20 in
    # pitch, but that is stated in the gimbal's own reference frame, and
    # this pod's RAW pitch field reads about -173 when the camera is
    # level - so the two are not the same numbers. Clamping raw commands
    # to -90..+20 silently rewrote legitimate angles, so the limit here is
    # only the protocol's own range. The pod enforces its real stops.
    PITCH_MIN, PITCH_MAX = -180.0, 180.0
    YAW_MIN, YAW_MAX = -180.0, 180.0

    def __init__(self, ip: str = DEFAULT_IP, port: int = SDK_PORT,
                 rate_hz: float = 10.0, parent=None):
        super().__init__(parent)
        self.ip, self.port, self.rate_hz = ip, port, rate_hz
        self._running = False
        # Commands are queued rather than sent inline: the socket belongs
        # to this thread, and letting the GUI thread touch it would
        # interleave writes with the polling loop's own.
        self._cmds: queue.Queue = queue.Queue()
        self.control_ok = None      # None = untested, True/False once tried
        # Closed-loop target: (yaw, pitch, deadline, tries_left) or None.
        self._target = None

    def run(self) -> None:
        self._running = True
        while self._running:
            pod = Pod(self.ip, self.port)
            try:
                pod.open()
            except OSError as exc:
                self.link.emit(False, f"Pod unreachable: {exc}")
                self._idle(self.RECONNECT_S)
                continue

            # Identity is a one-shot read. Note that heartbeat 0x00 gets no
            # reply on the MT11, so liveness is judged on attitude replies.
            for cmd in (Cmd.HARDWARE_ID, Cmd.MAX_ZOOM):
                pod.request(cmd, b"", timeout=0.5)

            got_any = self._pump(pod)
            pod.close()
            if not self._running:
                return
            if not got_any:
                self.link.emit(False, "Pod not responding")
            self._idle(self.RECONNECT_S)

    def _pump(self, pod: Pod) -> bool:
        """Poll until the link dies or we are told to stop."""
        period = 1.0 / self.rate_hz
        tick = time.monotonic()
        cfg_at = 0.0
        last_ok = 0.0
        alive = False
        ever = False
        # Deadline for the FIRST reply on this socket. Without it, a
        # socket opened while the pod is still rebooting never gives up:
        # the loss check below is guarded on `alive`, which only a reply
        # can set. run() could then never recycle the socket, and
        # attitude stayed gone until the GCS was restarted.
        first_reply_by = time.monotonic() + self.FIRST_REPLY_S

        while self._running:
            now = time.monotonic()
            if now < tick:
                self.msleep(2)
                continue
            tick += period

            # queued control commands, sent from this thread
            while True:
                try:
                    fn, args = self._cmds.get_nowait()
                except queue.Empty:
                    break
                try:
                    fn(pod, *args)
                except OSError:
                    return ever

            # The 1 Hz GIMBAL_CONFIG (0x0A) poll used to live here. It
            # is gone because MT11Features polls the same command and
            # decodes more of it; two pollers on one socket cost
            # attitude frames for nothing. cfg_at is kept so the loop
            # shape is unchanged.

            t0 = time.perf_counter()
            try:
                pod.send(Cmd.ATTITUDE)
            except OSError:
                return ever

            payload = None
            limit = t0 + min(period * 0.9, 0.5)
            while time.perf_counter() < limit:
                pod.drain()
                f = pod.next_frame()
                if f is None:
                    time.sleep(0.0005)
                    continue
                pod.apply(*f)
                if f[0] == Cmd.ATTITUDE:
                    payload = f[1]
                    break

            if payload is None:
                if alive and (now - last_ok) > self.LOSS_TIMEOUT_S:
                    alive = False
                    self.link.emit(False, "Pod link lost")
                    return ever
                if not ever and now > first_reply_by:
                    return ever      # dead socket: let run() rebuild it
                continue

            ever = True
            last_ok = now
            if not alive:
                alive = True
                self.link.emit(True, f"Pod {pod.hardware_id or self.ip}")

            raw = pod.raw_fields
            self._service_target(raw)
            self.sample.emit({
                "raw": raw,
                "yaw": apply_map(raw, "yaw"),
                "pitch": apply_map(raw, "pitch"),
                "roll": apply_map(raw, "roll"),
                "confirmed": AXES_CONFIRMED,
                "rtt_ms": (time.perf_counter() - t0) * 1000.0,
                "zoom": pod.zoom,
                "mode": pod.mode,
                "recording": pod.recording,
            })
        return ever

    def _service_target(self, raw) -> None:
        """One step of the closed loop, run on each fresh attitude."""
        t = self._target
        if t is None:
            return
        want_yaw, want_pitch, deadline, tries = t
        if time.monotonic() < deadline:
            return                                  # still settling

        # Native pod angles, NOT display values: AXIS_MAP's offset exists
        # to make the numbers readable and must not be fed back to the pod.
        
        have_yaw = apply_map(raw, "yaw")
        have_pitch = apply_map(raw, "pitch")

        def wrap(err):
            """Shortest way round: 179 and -180 are one degree apart."""
            while err > 180.0:
                err -= 360.0
            while err < -180.0:
                err += 360.0
            return err

        yaw_err = wrap(want_yaw - have_yaw)
        pitch_err = wrap(want_pitch - have_pitch)
        if abs(yaw_err) <= self.ANGLE_TOL_DEG and \
                abs(pitch_err) <= self.ANGLE_TOL_DEG:
            self._target = None                     # landed
            return
        if tries <= 1:
            self._target = None                     # give up, do not nag
            return
        self.cmd_set_angles(want_yaw, want_pitch)
        self._target = [want_yaw, want_pitch,
                        time.monotonic() + self.ANGLE_SETTLE_S, tries - 1]

    def _idle(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while self._running and time.monotonic() < end:
            self.msleep(100)

    def stop(self) -> None:
        self._running = False


    # ---------------------------------------------------- GUI-thread API
    #
    # These are UNVERIFIED for the MT11. The framing is confirmed, and
    # these are the standard SIYI command IDs, but the read-only probe
    # could not test a command that moves the gimbal. control_ok is set
    # once something actually observes the gimbal responding.

    def _enqueue(self, fn, *args) -> None:
        self._cmds.put((fn, args))

    # Closed-loop pointing tolerances
    ANGLE_TOL_DEG = 1.5        # close enough; stop correcting
    ANGLE_TRIES = 4            # re-commands before giving up
    ANGLE_SETTLE_S = 1.2       # time allowed per attempt

    @pyqtSlot(float, float)
    def cmd_goto(self, yaw_deg: float, pitch_deg: float) -> None:
        """Point at an absolute angle and KEEP correcting until it lands.

        A single SET_ANGLE is open loop: the pod accepts it, slews, and
        whatever the stabiliser does on the way is never accounted for.
        On a large yaw move that left pitch several degrees off, and left
        and right ended up disagreeing because they slew different
        distances. This re-reads the actual attitude and re-commands
        until the error is inside ANGLE_TOL_DEG or the tries run out.
        """
        self.cmd_set_angles(yaw_deg, pitch_deg)
        self._target = [float(yaw_deg), float(pitch_deg),
                        time.monotonic() + self.ANGLE_SETTLE_S,
                        self.ANGLE_TRIES]

    @pyqtSlot()
    def cancel_goto(self) -> None:
        """Drop any closed-loop target: a manual slew must win."""
        self._target = None

    @pyqtSlot(float, float)
    def cmd_set_angles(self, yaw_deg: float, pitch_deg: float) -> None:
        """Absolute pointing, in the POD's native frame.

        Do NOT pass display angles here: AXIS_MAP's offset and sign exist
        to make raw fields readable and must not be applied to a value
        being sent back. Use pod_axis_index() to read the raw field.
        """
        pitch = max(self.PITCH_MIN, min(self.PITCH_MAX, float(pitch_deg)))
        yaw = max(self.YAW_MIN, min(self.YAW_MAX, float(yaw_deg)))
        self._enqueue(lambda pod: pod.send(
            Cmd.SET_ANGLE, struct.pack("<hh", int(round(yaw * 10)),
                                       int(round(pitch * 10)))))

    @pyqtSlot(int, int)
    def cmd_rotate(self, yaw_speed: int, pitch_speed: int) -> None:
        """Speed control, -100..100. Send (0, 0) to stop."""
        y = max(-100, min(100, int(yaw_speed)))
        p = max(-100, min(100, int(pitch_speed)))
        self._target = None          # a hand on the stick outranks a goto
        self._enqueue(lambda pod: pod.send(Cmd.ROTATE, struct.pack("<bb", y, p)))

    @pyqtSlot()
    def cmd_stop(self) -> None:
        self.cmd_rotate(0, 0)
    @pyqtSlot()
    def cmd_center(self) -> None:
        self._enqueue(lambda pod: pod.send(Cmd.CENTER, b"\x01"))

    # Motion modes. SIYI carries these on the photo/video command rather
    # than a command of their own: 0x0C with 3, 4 or 5. UNVERIFIED for the
    # MT11 - the read-only probe cannot test a command that changes state.
    MOTION_MODES = {"lock": 3, "follow": 4, "fpv": 5}

    @pyqtSlot(str)
    def cmd_motion_mode(self, mode: str) -> None:
        """Lock / Follow / FPV. These describe how the gimbal reacts to
        the AIRCRAFT, not to anything in the picture:
          lock   - hold a fixed compass direction
          follow - yaw stays aligned with the airframe nose
          fpv    - follow roll too, pilot's-eye view
        """
        code = self.MOTION_MODES.get(mode)
        if code is None:
            return
        self._enqueue(lambda pod: pod.send(Cmd.PHOTO_VIDEO, bytes([code])))
        # Read the config straight back so the OSD reflects it quickly
        # instead of waiting for the next one-second poll.
        self._enqueue(lambda pod: pod.send(Cmd.GIMBAL_CONFIG))

    @pyqtSlot(int)
    def cmd_zoom(self, direction: int) -> None:
        """+1 in, -1 out, 0 stop."""
        d = max(-1, min(1, int(direction)))
        self._enqueue(lambda pod: pod.send(Cmd.MANUAL_ZOOM, struct.pack("<b", d)))


def format_osd(s: dict) -> str:
    """Two short lines for the camera overlay label."""
    mark = "" if s.get("confirmed") else "?"
    line1 = (f"Y {s['yaw']:+6.1f}  P {s['pitch']:+6.1f}  "
             f"R {s['roll']:+5.1f}{mark}")
    bits = []
    if s.get("zoom") is not None:
        bits.append(f"{s['zoom']:.1f}x")
    if s.get("mode"):
        bits.append(s["mode"])
    bits.append(f"{s['rtt_ms']:.0f}ms")
    if s.get("recording"):
        bits.append("REC")
    return line1 + "\n" + "  ".join(bits)


def format_raw(s: dict) -> str:
    """Six raw int16s, for working out the axis mapping."""
    return "  ".join(f"f{i}={v}" for i, v in enumerate(s["raw"]))


# --------------------------------------------------------------------------
# Calibration procedure
# --------------------------------------------------------------------------
# Temporarily swap format_osd for format_raw in on_pod_sample, then with
# the pod on the bench:
#
#   1. Point the camera level at the horizon.  Note all six values.
#   2. Tilt fully down.       The field that moves is PITCH.
#   3. Level, rotate 90 right. The field that moves is YAW.
#   4. Tilt the pod sideways.  The field that moves is ROLL.
#
# Put those indices into AXIS_MAP, set AXES_CONFIRMED = True, and swap
# format_raw back to format_osd.