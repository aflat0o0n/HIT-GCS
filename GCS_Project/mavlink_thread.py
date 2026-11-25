"""
mavlink_thread.py - the GUI's MAVLink worker, running on the GCS backend.

Drop-in replacement for the frontend's old self-contained MavlinkThread. The
public contract is IDENTICAL, so the GUI is unchanged:

    signals : telemetry(dict), position(float,float), status(str),
              mission_status(str), mission_downloaded(list),
              mission_cleared(bool),
              param_received(str, float), home_position(float,float,float),
              param_write_progress(int, int, str), param_write_done(int, list)
    methods : queue_arm, queue_set_mode, queue_takeoff, queue_goto
              (each takes an optional interface= "vtol" / "copter", checked
              against the connected vehicle before anything is sent),
              queue_mission_upload, queue_mission_download,
              queue_mission_clear,
              queue_param_refresh, queue_param_set, queue_param_set_many,
              queue_set_home, stop
    ctor    : MavlinkThread(connection_string, baud=None)

What changes is underneath: instead of hand-rolling pymavlink, this delegates
to the backend engine (GCS/mavlink_bridge.Bridge). One MAVLink connection,
owned by the Bridge; this QThread issues commands and forwards state.

The Bridge maintains vehicle state on its own receive thread; here we poll
snapshot() at 10 Hz and emit only the CHANGED fields, mapped to the exact
dict keys the GUI's update_telemetry() already reads.
"""

import math
import queue
import time

from PyQt6.QtCore import QThread, pyqtSignal

import backend_link  

from mavlink_bridge import (Bridge, TAKEOFF_CMDS,  # noqa: F401
                            expand_takeoff_legs)

HEARTBEAT_TIMEOUT_SECONDS = 5
TELEMETRY_POLL_S = 0.1          
PARAM_BATCH_SIZE = 50
PARAM_BATCH_S = 0.2

AUTO_RECONNECT = True
RECONNECT_BACKOFF_S = (1, 2, 5, 10)   # then every 10 s

# GUI shows fix as text; matches the frontend's own GPS_FIX_TYPES.
_GPS_FIX_TEXT = {0: "No GPS", 1: "No Fix", 2: "2D Fix", 3: "3D Fix",
                 4: "DGPS", 5: "RTK Float", 6: "RTK Fixed"}
# The horizon widget wants the raw MAV_VTOL_STATE int (0-4). The Bridge stores
# it as a name, so map back.
_VTOL_STATE_NUM = {"undefined": 0, "transition_to_fw": 1,
                   "transition_to_mc": 2, "mc": 3, "fw": 4}

# ArduPlane/QuadPlane modes in which the vehicle is navigating TO
# something, so wp_dist from NAV_CONTROLLER_OUTPUT refers to a real
# target. Outside these the figure is stale and must not be shown.
#
# QHOVER and QSTABILIZE are deliberately absent: they are pilot-flown
# hover modes with no navigation target at all. QLOITER is absent for the
# same reason - it holds the CURRENT position rather than flying to a
# commanded one, so its distance-to-target is always about zero and tells
# the operator nothing. Fixed-wing LOITER is included because it circles
# a defined centre point, and the distance to that centre is real.
_NAV_MODES = frozenset({"AUTO", "GUIDED", "RTL", "QRTL",
                        "LOITER", "TAKEOFF", "LOITER_TO_QLAND"})
# The same idea for ArduCopter. Copter LOITER holds the current position
# (like QLOITER), so it is left out here even though Plane's is in.
_COPTER_NAV_MODES = frozenset({"AUTO", "GUIDED", "RTL", "SMART_RTL",
                               "AUTO_RTL"})


# Which GCS interface flies which vehicle family. The Bridge reports the
# family from HEARTBEAT.type; the GUI shows a VTOL or a Copter interface.
# A QuadPlane usually reports MAV_TYPE_FIXED_WING ("plane"), and plain
# ArduPlane speaks the same mode table, so both belong to the VTOL side.
# Anything else (rover, sub, an unknown type) has no interface here, and no
# interface may send it flight commands.
INTERFACE_FOR_FAMILY = {"plane": "vtol", "vtol": "vtol", "copter": "copter"}
INTERFACE_NAMES = {"vtol": "VTOL", "copter": "Copter"}


# A flight battery is only taken to be connected when the FC actually
# measures one. With the FC on USB and no battery, ArduPilot's monitor
# still runs: the voltage pin reads ~0 V, but the current sensor's zero
# offset reads as a few amps and the "remaining" figure, estimated from
# capacity minus integrated mAh, stays at a believable 90-100 %. A fully
# flat 1S LiPo still reads ~3 V, so anything under this is no battery.
# 65.535 V is UINT16_MAX: the FC is not measuring voltage at all.
BATTERY_PRESENT_MIN_V = 2.0
BATTERY_NOT_MEASURED_V = 65.0


def battery_present(volts):
    """True when the FC reports a pack voltage only a real battery gives."""
    return (volts is not None
            and BATTERY_PRESENT_MIN_V <= volts < BATTERY_NOT_MEASURED_V)


def interface_for_vehicle(family):
    """"vtol" / "copter" for a Bridge vehicle family, None if neither."""
    return INTERFACE_FOR_FAMILY.get(family)


def _distance_m(lat, lon, home_lat, home_lon):
    """Great-circle metres from the vehicle to home, or None if either end
    is unknown. Haversine rather than flat-earth: the error of the cheap
    approximation grows with latitude, and this number is the one an
    operator uses to decide whether there is enough battery to get back."""
    if None in (lat, lon, home_lat, home_lon):
        return None
    if not (lat or lon) or not (home_lat or home_lon):
        return None
    r = 6371000.0
    p1, p2 = math.radians(lat), math.radians(home_lat)
    dp = math.radians(home_lat - lat)
    dl = math.radians(home_lon - lon)
    a = (math.sin(dp / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2)
    return round(2 * r * math.asin(min(1.0, math.sqrt(a))), 0)


class MavlinkThread(QThread):
    telemetry = pyqtSignal(dict)
    position = pyqtSignal(float, float)
    status = pyqtSignal(str)
    mission_status = pyqtSignal(str)
    mission_downloaded = pyqtSignal(list)
    # True only when the VEHICLE acknowledged the erase, so the GUI never
    # shows an empty map while the flight controller still holds a mission.
    mission_cleared = pyqtSignal(bool)
    param_received = pyqtSignal(str, float)
    param_batch = pyqtSignal(list, int, int)
    home_position = pyqtSignal(float, float, float)
    # Batch parameter write. Each set is verified against the FC's own
    # read-back, so progress reports what the VEHICLE accepted, not what we
    # sent: (done_count, total, name_just_written).
    param_write_progress = pyqtSignal(int, int, str)
    # (written_ok_count, failures) where each failure is
    # (name, requested, reason) - the GUI must show these, because a
    # parameter the FC refused is still at its old value on the aircraft.
    param_write_done = pyqtSignal(int, list)
    # End of a targeted read (queue_param_get_many): the names the vehicle
    # did not answer for. Values that did arrive went out on param_received.
    param_get_done = pyqtSignal(list)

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

    def queue_mission_clear(self):
        """Erase the mission stored on the flight controller (MISSION_CLEAR_ALL).
        Wiping what the vehicle would fly in AUTO is safety-relevant; the GUI
        confirms it before we ever get here."""
        self.command_queue.put(("clear_mission", None))

    def queue_param_refresh(self):
        self.command_queue.put(("request_params", None))

    def queue_param_set_many(self, values):
        """Write several parameters, each verified by the FC's read-back.

        `values` is {name: value}. Copied here because the caller's dict is
        the GUI's live pending-edit map: it keeps mutating on the GUI thread
        while this worker walks it, which would otherwise raise
        "dictionary changed size during iteration" mid-write - halfway
        through changing the aircraft's configuration."""
        self.command_queue.put(("set_params", dict(values)))

    def queue_param_get_many(self, names):
        """Read a handful of named parameters without a full refresh.

        A settings page needs nine values, not the vehicle's 900; pulling the
        whole table to show a page would keep the link busy for a minute."""
        self.command_queue.put(("get_params", list(names)))

    def queue_param_set(self, name, value):
        self.command_queue.put(("set_param", (name, value)))

    # Flight commands take the GUI interface ("vtol" / "copter") they were
    # built for. Mode numbers in particular mean different things to Plane
    # and Copter firmware (Plane 20 is QLAND, Copter 20 is GUIDED_NOGPS),
    # so the command is re-checked HERE, against the vehicle the Bridge
    # identified at the moment it is sent, not just in the GUI when the
    # button was pressed. The connected vehicle stays authoritative even if
    # the GUI's idea of it is a tick stale. interface=None skips the check
    # (callers that predate the interface selector).
    def queue_arm(self, arm, interface=None):
        self.command_queue.put(("set_arm", (bool(arm), interface)))

    def queue_set_mode(self, mode_number, interface=None):
        self.command_queue.put(("set_mode", (mode_number, interface)))

    def queue_takeoff(self, altitude, interface=None):
        self.command_queue.put(("takeoff", (float(altitude), interface)))

    def queue_goto(self, lat, lon, alt, interface=None):
        """Fly to a position in GUIDED (right-click 'Go to this position')."""
        self.command_queue.put(
            ("goto", (float(lat), float(lon), float(alt), interface)))

    def _interface_refusal(self, interface, what):
        """None if `what` may go to the connected vehicle from `interface`,
        else the refusal text (already emitted on status)."""
        if interface is None:
            return None
        family = self.bridge.state.get("vehicle")
        actual = interface_for_vehicle(family)
        if actual == interface:
            return None
        shown = INTERFACE_NAMES.get(interface, interface)
        if actual is None:
            text = (f"{what} refused: connected vehicle "
                    f"({family or 'not identified'}) is not supported by the "
                    f"{shown} interface")
        else:
            text = (f"{what} refused: {shown} command, but the connected "
                    f"vehicle is a {INTERFACE_NAMES[actual]}")
        self.status.emit(text)
        return text

    def queue_set_home(self, lat, lon, alt):
        """Set the vehicle's home to an explicit position (Plan screen).
        Home is what RTL/failsafe fly to, so this is a safety-relevant
        command; the GUI confirms it before we ever get here."""
        self.command_queue.put(("set_home", (float(lat), float(lon), float(alt))))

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
                    if not AUTO_RECONNECT:
                        self.status.emit("Connection lost (no heartbeat)")
                        self.running = False
                        break
                    if not self._reconnect():
                        break        # operator stopped us while retrying
                    continue
            self._emit_telemetry(snap)
            self._emit_home(snap)
            self._report_other_components(snap)
            self.msleep(int(TELEMETRY_POLL_S * 1000))

        self.bridge.teardown()

    def _sleep_while_running(self, seconds):
        """Interruptible wait - stop() must not have to sit out a backoff."""
        end = time.time() + seconds
        while self.running and time.time() < end:
            self.msleep(100)
        return self.running

    def _reconnect(self):
        """Re-dial a link that went quiet. True once it is back, False if the
        operator stopped the thread while we were retrying."""
        self.status.emit("Connection lost (no heartbeat) - reconnecting...")
        attempt = 0
        while self.running:
            # Drop the dead socket first: connect() returns immediately while
            # the Bridge still believes it is connected.
            self.bridge.teardown()
            delay = RECONNECT_BACKOFF_S[min(attempt,
                                            len(RECONNECT_BACKOFF_S) - 1)]
            if not self._sleep_while_running(delay):
                return False
            attempt += 1
            try:
                self.bridge.connect(self.connection_string, self.baud or 115200)
            except Exception as e:
                self.status.emit(f"Reconnect attempt {attempt} failed: {e}")
                continue
            # The GUI only redraws values that CHANGED, and it was reset to
            # "--" when the link dropped, so make the next pass re-send all.
            self._last = {}
            self._last_home = None
            self.status.emit("Reconnected")
            return True
        return False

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
            # The Bridge tracks EKF health but nothing forwarded it; the
            # pre-arm check needs it.
            "ekf_ok": snap["ekf_ok"],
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
            # 1 on ground, 2 in air, 3 taking off, 4 landing (EXTENDED_SYS_STATE):
            # the copter on the maps spins its propellers only while flying.
            "landed_state": snap.get("landed_state"),
            # Vehicle identity, for the GUI's VTOL / Copter interface
            # selection. sysid + mav_type tell a re-dial of the SAME
            # aircraft from a different one arriving on the port.
            "vehicle": snap.get("vehicle"),
            "mav_type": snap.get("mav_type"),
            "sysid": snap.get("sysid"),
            # Copter dashboard: vertical speed and throttle (VFR_HUD).
            "climb": round(snap.get("climb") or 0.0, 1),
            "throttle": snap.get("throttle"),
            "home_lat": snap["home_lat"],
            "home_lon": snap["home_lon"],
            "home_alt": snap["home_alt"],
        }
        # The Bridge has tracked pack voltage and current draw from
        # SYS_STATUS all along, but only the remaining PERCENTAGE was ever
        # forwarded. The flight box across the top of the map wants all
        # three.
        volts = snap.get("battery_v")
        present = battery_present(volts)
        out["battery_present"] = present
        out["battery_v"] = round(volts, 2) if present else None
        if not present:
            # No pack on the FC: its percentage and current are artefacts
            # of the monitor (see BATTERY_PRESENT_MIN_V), not readings.
            out["battery"] = "--"

        # ArduPilot reports current as -1 when no current sensor is
        # fitted, and the Bridge only stores readings >= 0 - so the field
        # simply stays at its 0.0 seed forever on those airframes.
        # Emitting that as-is would put a confident "0 mA" on screen
        # during a full-power VTOL climb, which is worse than an honest
        # dash. Latch the first real reading and send None until one
        # arrives.
        amps = snap.get("battery_a")
        if amps and present:
            self._saw_current = True
        out["battery_a"] = (round(amps, 3)
                            if present and getattr(self, "_saw_current", False)
                            else None)

        # Distance to the active waypoint, only while a leg is actually
        # being flown (see _NAV_MODES).
        wp_dist = snap.get("wp_dist")
        nav_modes = (_COPTER_NAV_MODES if snap.get("vehicle") == "copter"
                     else _NAV_MODES)
        out["wp_dist"] = (round(wp_dist, 0)
                          if snap["mode"] in nav_modes and wp_dist else None)

        lat, lon, alt = snap["lat"], snap["lon"], snap["alt_rel"]
        if lat or lon:
            out["lat"] = round(lat, 6)
            out["lon"] = round(lon, 6)
            out["alt"] = round(alt, 1)
            # Nothing anywhere computed distance to home; both ends of the
            # line are already in this snapshot, so do it here rather than
            # making the GUI hold a home position to subtract from.
            out["dist_home"] = _distance_m(
                lat, lon, snap["home_lat"], snap["home_lon"])
            amsl = snap.get("alt_amsl")
            out["alt_amsl"] = None if amsl is None else round(amsl, 1)

        delta = {k: v for k, v in out.items()
                 if self._last.get(k, object()) != v}
        if not delta:
            return
        if any(k in delta for k in ("home_lat", "home_lon", "home_alt")):
            for k in ("home_lat", "home_lon", "home_alt"):
                delta[k] = out[k]
        self._last.update(delta)
        self.telemetry.emit(delta)
        if ("lat" in delta or "lon" in delta) and (lat or lon):
            self.position.emit(lat, lon)

    def _report_other_components(self, snap):
        """One status line per non-autopilot device heard on the vehicle's
        link (companion computer, gimbal, camera...), so the operator knows
        it is there and that the GCS is not treating it as the aircraft."""
        seen = getattr(self, "_comps_reported", set())
        for desc in snap.get("other_components") or ():
            if desc not in seen:
                seen.add(desc)
                self.status.emit(
                    f"Also on the vehicle link: {desc} - not the flight "
                    "controller; ignored for vehicle type and mode")
        self._comps_reported = seen

    def _emit_home(self, snap):
        lat, lon = snap["home_lat"], snap["home_lon"]
        alt = snap["home_alt"]
        if lat is None or lon is None:
            return
        # AMSL, not relative: this value is round-tripped back into
        # DO_SET_HOME, whose param7 is altitude above MEAN SEA LEVEL.
        # Emitting 0.0 here would set home to sea level on the next Set.
        home = (round(lat, 7), round(lon, 7),
                0.0 if alt is None else round(alt, 2))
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
                elif cmd == "clear_mission":
                    self._do_mission_clear()
                elif cmd == "request_params":
                    self._do_param_refresh()
                elif cmd == "set_params":
                    self._do_param_set_many(payload)
                elif cmd == "get_params":
                    self._do_param_get_many(payload)
                elif cmd == "set_param":
                    self._do_set_param(*payload)
                elif cmd == "set_arm":
                    self._do_set_arm(*payload)
                elif cmd == "set_mode":
                    self._do_set_mode(*payload)
                elif cmd == "takeoff":
                    self._do_takeoff(*payload)
                elif cmd == "goto":
                    self._do_goto(*payload)
                elif cmd == "set_home":
                    self._do_set_home(*payload)
        except queue.Empty:
            pass

    def _do_set_arm(self, arm, interface=None):
        # Disarming is never refused: it is the one command that is safe
        # for every airframe, and the one an operator must always have.
        if arm and self._interface_refusal(interface, "Arm"):
            return
        try:
            self.status.emit(
                f"{'Arm' if arm else 'Disarm'} command sent, waiting for vehicle...")
            r = self.bridge.arm(arm)
            self.status.emit(f"Arm/Disarm command "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to send arm command: {e}")

    def _do_set_mode(self, mode_number, interface=None):
        if self._interface_refusal(interface, "Mode change"):
            return
        try:
            self.status.emit("Mode change requested...")
            r = self.bridge.set_mode_number(mode_number)
            self.status.emit(f"Mode change "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to set mode: {e}")

    def _do_takeoff(self, altitude, interface=None):
        if self._interface_refusal(interface, "Takeoff"):
            return
        try:
            self.status.emit(f"Takeoff command sent (target altitude {altitude} m)")
            r = self.bridge.takeoff(altitude)
            self.status.emit(f"Takeoff command "
                             f"{'accepted' if r.get('accepted') else 'rejected (' + str(r.get('result')) + ')'}")
        except Exception as e:
            self.status.emit(f"Failed to send takeoff command: {e}")

    def _do_goto(self, lat, lon, alt, interface=None):
        if self._interface_refusal(interface, "Go-to"):
            return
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
            self.status.emit(f"Set-home command sent ({lat:.7f}, {lon:.7f} @ {alt:.2f} m)")
            # use_current=False: send the explicit position the GUI supplied.
            r = self.bridge.set_home(False, lat, lon, alt)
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
                # A takeoff only climbs, so the engine writes a waypoint under
                # each one to keep the leg the operator drew. Say so: the
                # count on screen would otherwise not match the plan.
                added = int(r.get("takeoff_legs_added", 0) or 0)
                note = (f", {added} added under takeoff(s)" if added else "")
                self.mission_status.emit(
                    f"Mission upload successful ({r['waypoints']} waypoints"
                    f"{note})")
            else:
                self.mission_status.emit(
                    f"Mission upload rejected by vehicle ({r.get('result')})")
        except Exception as e:
            self.mission_status.emit(f"Mission upload failed: {e}")

    def _do_mission_download(self):
        try:
            items = self.bridge.mission_download()
            # Drop the home item (seq 0), keep everything else INCLUDING the
            # command, frame and params. Flattening these to {lat,lon,alt}
            # made every item read back as a plain WAYPOINT, so a Read
            # followed by a Write quietly replaced the vehicle's TAKEOFF and
            # RTL with waypoints - a different mission than the one that was
            # reviewed, with no sign on screen that anything had changed.
            wps = [{"lat": it["lat"], "lon": it["lon"], "alt": it["alt"],
                    "command": int(it.get("command", 16)),
                    "frame": int(it.get("frame", 3)),
                    "param1": float(it.get("param1", 0) or 0),
                    "param2": float(it.get("param2", 0) or 0),
                    "param3": float(it.get("param3", 0) or 0),
                    "param4": float(it.get("param4", 0) or 0)}
                   for it in items if it.get("seq", 0) != 0]
            if not wps:
                self.mission_status.emit("Vehicle has no mission stored")
            else:
                self.mission_status.emit(f"Mission downloaded ({len(wps)} waypoints)")
            self.mission_downloaded.emit(wps)
        except Exception as e:
            self.mission_status.emit(f"Mission download failed: {e}")

    def _do_mission_clear(self):
        try:
            self.mission_status.emit("Clearing mission on vehicle...")
            r = self.bridge.mission_clear()
            accepted = bool(r.get("accepted"))
            if accepted:
                self.mission_status.emit("Mission cleared on vehicle")
            else:
                self.mission_status.emit(
                    f"Mission clear rejected by vehicle ({r.get('result')})")
            self.mission_cleared.emit(accepted)
        except Exception as e:
            self.mission_status.emit(f"Mission clear failed: {e}")
            self.mission_cleared.emit(False)

    def _do_param_refresh(self):
        pending = []
        state = {"n": 0, "last": time.monotonic(), "total": 0}

        def flush(total=None):
            """One signal per batch. Qt drains the whole posted-event queue in
            a single pass, so 900 individual signals become 900 table updates
            with no repaint between them - the window stops answering until
            the last one lands."""
            if not pending:
                return
            state["total"] = int(total or state["total"] or 0)
            self.param_batch.emit(pending[:], state["n"], state["total"])
            pending.clear()
            state["last"] = time.monotonic()

        try:
            self.status.emit("Requesting parameters from vehicle...")

            def on_param(name, value, received=None, total=None):
                # received/total default to None so this still works against a
                # bridge whose param_fetch_all calls on_param(name, value).
                # The rows load either way; only the progress bar loses its
                # total and sits in its busy state instead.
                pending.append((name, float(value)))
                state["n"] = state["n"] + 1 if received is None else received
                if total:
                    state["total"] = int(total)
                if (len(pending) >= PARAM_BATCH_SIZE
                        or time.monotonic() - state["last"] >= PARAM_BATCH_S):
                    flush(total)

            r = self.bridge.param_fetch_all(on_param=on_param)
            flush(r["count_expected"])
            self.status.emit(
                f"Parameters loaded: {r['count_received']}/{r['count_expected']}"
                + ("" if r["complete"] else " (incomplete - retry)"))
        except Exception as e:
            # Hand over whatever did arrive: a partial table the operator can
            # see beats an empty one plus an error. Keep the vehicle's real
            # total, so 300 of 912 does not render as a full bar.
            flush()
            self.status.emit(f"Failed to read parameters: {e}")
    def _do_param_set_many(self, values):
        """Write a batch, one verified set at a time.

        Deliberately sequential: bridge.param_set() reads the parameter back
        from the FC to confirm it, and firing the whole batch at once would
        race those read-backs against each other on a single MAVLink link -
        a PARAM_VALUE for one name arriving while another set is waiting.
        Slower, but every reported success is a value the FC actually holds.

        One refusal does not abort the rest: the operator asked for all of
        them, and stopping midway leaves a half-applied config that is harder
        to reason about than a full attempt with a list of what failed."""
        total = len(values)
        written, failures = 0, []
        self.status.emit(f"Writing {total} parameter(s) to vehicle...")
        for i, (name, value) in enumerate(values.items(), start=1):
            try:
                r = self.bridge.param_set(name, value)
                confirmed = r.get("confirmed", value)
                # Emit the FC's value, not ours, so the table always shows
                # what the aircraft holds - including a silent clamp, where
                # the FC accepts the write but stores a limited value.
                self.param_received.emit(name, float(confirmed))
                if r.get("accepted"):
                    written += 1
                else:
                    failures.append(
                        (name, value, f"vehicle holds {confirmed}"))
            except Exception as e:
                failures.append((name, value, str(e)))
            self.param_write_progress.emit(i, total, name)
        if failures:
            self.status.emit(
                f"Parameter write: {written}/{total} written, "
                f"{len(failures)} failed")
        else:
            self.status.emit(f"Parameter write: {written}/{total} confirmed")
        self.param_write_done.emit(written, failures)

    def _do_param_get_many(self, names):
        """Sequential for the same reason as _do_param_set_many: each read
        waits on its own PARAM_VALUE, and parallel reads would race."""
        missing = []
        for name in names:
            try:
                r = self.bridge.param_get(name)
                self.param_received.emit(name, float(r["value"]))
            except Exception:
                # Not on this firmware, or the reply was lost. Either way the
                # GUI must not show a value for it.
                missing.append(name)
        self.param_get_done.emit(missing)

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