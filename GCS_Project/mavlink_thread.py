"""
mavlink_thread.py - the GUI's MAVLink worker, running on the GCS backend.

Drop-in replacement for the frontend's old self-contained MavlinkThread. The
public contract is IDENTICAL, so the GUI is unchanged:

    signals : telemetry(dict), position(float,float), status(str),
              mission_status(str), mission_downloaded(list),
              param_received(str, float), home_position(float,float,float)
    methods : queue_arm, queue_set_mode, queue_takeoff,
              queue_mission_upload, queue_mission_download,
              queue_param_refresh, queue_param_set,
              queue_set_home, queue_set_home_current, stop
    ctor    : MavlinkThread(connection_string, baud=None)

What changes is underneath: instead of hand-rolling pymavlink, this delegates
to the backend engine (GCS/mavlink_bridge.Bridge). One MAVLink connection,
owned by the Bridge; this QThread issues commands and forwards state.

The Bridge maintains vehicle state on its own receive thread; here we poll
snapshot() at 10 Hz and emit only the CHANGED fields, mapped to the exact
dict keys the GUI's update_telemetry() already reads.
"""

import queue
import time

from PyQt6.QtCore import QThread, pyqtSignal

import backend_link  # noqa: F401  - puts the GCS backend folder on sys.path
from mavlink_bridge import Bridge

HEARTBEAT_TIMEOUT_SECONDS = 5
TELEMETRY_POLL_S = 0.1          # 10 Hz

# GUI shows fix as text; matches the frontend's own GPS_FIX_TYPES.
_GPS_FIX_TEXT = {0: "No GPS", 1: "No Fix", 2: "2D Fix", 3: "3D Fix",
                 4: "DGPS", 5: "RTK Float", 6: "RTK Fixed"}
# The horizon widget wants the raw MAV_VTOL_STATE int (0-4). The Bridge stores
# it as a name, so map back.
_VTOL_STATE_NUM = {"undefined": 0, "transition_to_fw": 1,
                   "transition_to_mc": 2, "mc": 3, "fw": 4}


class MavlinkThread(QThread):
    telemetry = pyqtSignal(dict)
    position = pyqtSignal(float, float)
    status = pyqtSignal(str)
    mission_status = pyqtSignal(str)
    mission_downloaded = pyqtSignal(list)
    param_received = pyqtSignal(str, float)
    home_position = pyqtSignal(float, float, float)

    def __init__(self, connection_string, baud=None):
        super().__init__()
        self.connection_string = connection_string
        self.baud = baud
        self.running = True
        self.bridge = Bridge()
        self.command_queue = queue.Queue()
        self._last = {}          # last emitted telemetry, for delta emission
        self._last_home = None   # last emitted (lat, lon, alt), for delta emission

    # ----- queue API (unchanged for the GUI) -------------------------------
    def queue_mission_upload(self, waypoints):
        self.command_queue.put(("upload_mission", waypoints))

    def queue_mission_download(self):
        self.command_queue.put(("download_mission", None))

    def queue_param_refresh(self):
        self.command_queue.put(("request_params", None))

    def queue_param_set(self, name, value):
        self.command_queue.put(("set_param", (name, value)))

    def queue_arm(self, arm):
        self.command_queue.put(("set_arm", bool(arm)))

    def queue_set_mode(self, mode_number):
        self.command_queue.put(("set_mode", mode_number))

    def queue_takeoff(self, altitude):
        self.command_queue.put(("takeoff", float(altitude)))

    def queue_goto(self, lat, lon, alt):
        """Fly to a position in GUIDED (right-click 'Go to this position')."""
        self.command_queue.put(("goto", (float(lat), float(lon), float(alt))))

    def queue_set_home(self, lat, lon, alt):
        """Set the vehicle's home to an EXPLICIT position (Plan screen).
        `alt` is AMSL (absolute), matching HOME_POSITION and DO_SET_HOME.
        Home is what RTL/failsafe fly to and it re-datums the altitude
        reference, so this is safety-relevant; the GUI confirms it and
        refuses it in flight before we ever get here."""
        self.command_queue.put(("set_home", (float(lat), float(lon), float(alt))))

    def queue_set_home_current(self):
        """Set home to the vehicle's CURRENT position (use_current=True).
        The safe primitive for 'home is where we are standing': the vehicle
        uses its own AMSL altitude, so no altitude frame is ever guessed or
        mixed on our side."""
        self.command_queue.put(("set_home_current", None))

    # ----- thread body -----------------------------------------------------
    def run(self):
        self.status.emit("Connecting...")
        try:
            self.bridge.connect(self.connection_string, self.baud or 115200)
        except Exception as e:
            self.status.emit(f"Connection failed: {e}")
            return
        self.status.emit("Connected")

        while self.running:
            self._process_command_queue()
            if not self.running:
                break
            snap = self.bridge.snapshot()
            if not snap["link_alive"]:
                age = time.time() - snap["last_heartbeat"]
                if age > HEARTBEAT_TIMEOUT_SECONDS:
                    self.status.emit("Connection lost (no heartbeat)")
                    self.running = False
                    break
            self._emit_telemetry(snap)
            self._emit_home(snap)
            self.msleep(int(TELEMETRY_POLL_S * 1000))

        self.bridge.teardown()

    def _emit_telemetry(self, snap):
        """Map Bridge state to the exact dict keys update_telemetry() reads,
        emitting only changed values (the GUI restyles mode buttons on every
        'mode', so re-sending unchanged state 10x/s would be pure churn)."""
        hdop = snap["hdop"]
        pct = snap["battery_pct"]
        vtol = snap["vtol_state"]
        out = {
            "hdop": "--" if hdop is None or hdop >= 99 else round(hdop, 1),
            "gps": snap["satellites"],
            "gps_fix": _GPS_FIX_TEXT.get(snap["gps_fix"], "Unknown"),
            "battery": pct if pct is not None and pct >= 0 else "--",
            "speed": round(snap["groundspeed"], 1),
            "airspeed": round(snap["airspeed"], 1),
            "roll": round(snap["roll"], 1),
            "pitch": round(snap["pitch"], 1),
            "heading": round(snap["heading"], 1),
            "wind_speed": snap["wind_speed"],
            "wind_dir": snap["wind_dir"],
            "vtol_state": _VTOL_STATE_NUM.get(vtol, 0),
            "mode": snap["mode"],
            "armed": snap["armed"],
        }
        lat, lon, alt = snap["lat"], snap["lon"], snap["alt_rel"]
        if lat or lon:
            out["lat"] = round(lat, 6)
            out["lon"] = round(lon, 6)
            out["alt"] = round(alt, 1)

        delta = {k: v for k, v in out.items()
                 if self._last.get(k, object()) != v}
        if not delta:
            return
        self._last.update(delta)
        self.telemetry.emit(delta)
        if ("lat" in delta or "lon" in delta) and (lat or lon):
            self.position.emit(lat, lon)

    def _emit_home(self, snap):
        """Forward the vehicle's HOME_POSITION to the GUI, emitting only when
        it actually changes. The Bridge fills these once the vehicle streams
        HOME_POSITION (~0.5 Hz), so they stay None until then.

        Home altitude is AMSL (absolute): that is what HOME_POSITION carries
        and what DO_SET_HOME expects, so the GUI's home field must be AMSL to
        round-trip correctly. This is intentionally NOT the relative frame the
        live-altitude readout uses - home is the datum that frame is measured
        from, so a 'relative home altitude' would always be a meaningless 0."""
        lat, lon, alt = snap["home_lat"], snap["home_lon"], snap["home_alt"]
        if lat is None or lon is None:
            return
        home = (round(lat, 7), round(lon, 7), round(alt or 0.0, 2))
        if home == self._last_home:
            return
        self._last_home = home
        self.home_position.emit(*home)

    # ----- command execution ----------------------------------------------
    def _process_command_queue(self):
        try:
            while True:
                cmd, payload = self.command_queue.get_nowait()
                if cmd == "upload_mission":
                    self._do_mission_upload(payload)
                elif cmd == "download_mission":
                    self._do_mission_download()
                elif cmd == "request_params":
                    self._do_param_refresh()
                elif cmd == "set_param":
                    self._do_set_param(*payload)
                elif cmd == "set_arm":
                    self._do_set_arm(payload)
                elif cmd == "set_mode":
                    self._do_set_mode(payload)
                elif cmd == "takeoff":
                    self._do_takeoff(payload)
                elif cmd == "goto":
                    self._do_goto(*payload)
                elif cmd == "set_home":
                    self._do_set_home(*payload)
                elif cmd == "set_home_current":
                    self._do_set_home_current()
        except queue.Empty:
            pass

    def _do_set_arm(self, arm):
        try:
            self.status.emit(
                f"{'Arm' if arm else 'Disarm'} command sent, waiting for vehicle...")
            r = self.bridge.arm(arm)
            self.status.emit(f"Arm/Disarm command "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to send arm command: {e}")

    def _do_set_mode(self, mode_number):
        try:
            self.status.emit("Mode change requested...")
            r = self.bridge.set_mode_number(mode_number)
            self.status.emit(f"Mode change "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to set mode: {e}")

    def _do_takeoff(self, altitude):
        try:
            self.status.emit(f"Takeoff command sent (target altitude {altitude} m)")
            r = self.bridge.takeoff(altitude)
            self.status.emit(f"Takeoff command "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to send takeoff command: {e}")

    def _do_goto(self, lat, lon, alt):
        try:
            self.status.emit(f"Go-to command sent ({lat:.5f}, {lon:.5f} @ {alt:.0f} m)")
            r = self.bridge.goto(lat, lon, alt)
            if isinstance(r, dict) and "accepted" in r:
                self.status.emit("Go-to command "
                                 f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
            else:
                self.status.emit("Go-to command sent")
        except Exception as e:
            self.status.emit(f"Failed to send go-to command: {e}")

    def _do_set_home(self, lat, lon, alt):
        try:
            self.status.emit(f"Set-home command sent ({lat:.7f}, {lon:.7f} @ {alt:.2f} m AMSL)")
            # use_current=False: send the explicit AMSL position the GUI supplied.
            r = self.bridge.set_home(False, lat, lon, alt)
            self.status.emit("Set-home command "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to send set-home command: {e}")

    def _do_set_home_current(self):
        try:
            self.status.emit("Set-home (current position) command sent")
            r = self.bridge.set_home(True)
            self.status.emit("Set-home command "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to send set-home command: {e}")

    def _do_mission_upload(self, waypoints):
        if not waypoints:
            self.mission_status.emit("No waypoints to upload")
            return
        try:
            def progress(sent, total):
                self.mission_status.emit(f"Uploading waypoint {sent}/{total}...")
            r = self.bridge.mission_upload(waypoints, on_progress=progress)
            if r.get("accepted"):
                self.mission_status.emit(
                    f"Mission upload successful ({r['waypoints']} waypoints)")
            else:
                self.mission_status.emit(
                    f"Mission upload rejected by vehicle ({r.get('result')})")
        except Exception as e:
            self.mission_status.emit(f"Mission upload failed: {e}")

    def _do_mission_download(self):
        try:
            items = self.bridge.mission_download()
            # GUI wants a simple [{lat,lon,alt}, ...]; drop the home item (seq 0)
            wps = [{"lat": it["lat"], "lon": it["lon"], "alt": it["alt"]}
                   for it in items if it.get("seq", 0) != 0]
            if not wps:
                self.mission_status.emit("Vehicle has no mission stored")
            else:
                self.mission_status.emit(f"Mission downloaded ({len(wps)} waypoints)")
            self.mission_downloaded.emit(wps)
        except Exception as e:
            self.mission_status.emit(f"Mission download failed: {e}")

    def _do_param_refresh(self):
        try:
            self.status.emit("Requesting parameters from vehicle...")
            r = self.bridge.param_fetch_all(
                on_param=lambda n, v: self.param_received.emit(n, float(v)))
            self.status.emit(
                f"Parameters loaded: {r['count_received']}/{r['count_expected']}"
                + ("" if r["complete"] else " (incomplete - retry)"))
        except Exception as e:
            self.status.emit(f"Failed to read parameters: {e}")

    def _do_set_param(self, name, value):
        try:
            r = self.bridge.param_set(name, value)
            confirmed = r.get("confirmed", value)
            if r.get("accepted"):
                self.status.emit(f"{name} = {confirmed} (confirmed)")
            else:
                self.status.emit(
                    f"{name}: vehicle holds {confirmed}, not {value}")
            self.param_received.emit(name, float(confirmed))
        except Exception as e:
            self.status.emit(f"Failed to set {name}: {e}")

    def stop(self):
        self.running = False
        self.wait()