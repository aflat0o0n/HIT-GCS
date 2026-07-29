"""
Headless precision GCS backend: your GUI <-> flight controller, directly.

Architecture (no Mission Planner required):
  Your GUI --HTTP/WS--> this service --MAVLink--> flight controller

Connection examples for POST /connect {"connection": "..."}:
  Serial (USB/telemetry radio):
      Windows:  "COM5"          (baud defaults to 115200; use
      Linux:    "/dev/ttyUSB0"   {"connection": "COM5", "baud": 57600}
                                 for 57600-baud telemetry radios)
  SITL / network:
      "tcp:127.0.0.1:5760"      (SITL's default port)
      "udp:0.0.0.0:14550"       (listen for FC streaming to us)

Install:
  pip install fastapi uvicorn pymavlink pyserial

Run:
  uvicorn mp_bridge_service:app --host 127.0.0.1 --port 8000

API docs (auto-generated): http://localhost:8000/docs

Endpoints:
  GET  /status                 -> connection + latest vehicle state
  POST /connect                -> open direct MAVLink link to the FC
  POST /command/arm            -> {"arm": true|false}
  POST /command/mode           -> {"mode": "GUIDED"}
  POST /command/takeoff        -> {"altitude": 10}
  POST /command/goto           -> {"lat": .., "lon": .., "altitude": ..}
  POST /command/rtl
  POST /command/transition     -> {"fixed_wing": true|false} VTOL transition
  POST /command/mission_start  -> begin AUTO mission
  GET  /mission                -> download current mission from FC
  POST /mission                -> upload mission (list of waypoints)
  DELETE /mission              -> clear mission on FC
  GET  /parameters             -> fetch full parameter list from FC
  GET  /parameters/{name}      -> fetch one parameter
  PUT  /parameters/{name}      -> set parameter, verified by read-back
  WS   /ws/telemetry           -> 10 Hz JSON state stream
All command endpoints block until the FC's acknowledgment
(COMMAND_ACK / MISSION_ACK / PARAM_VALUE read-back) and return
the real result. Nothing is fire-and-forget.
"""

import asyncio
import csv
import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

# The MAVLink engine lives in mavlink_bridge.py (web-free), shared with the
# PyQt6 desktop app. This FastAPI service is an OPTIONAL REST/WebSocket wrapper
# for controlling the drone from another machine; the desktop app does NOT use
# it (it imports mavlink_bridge and calls the Bridge in-process).
from mavlink_bridge import Bridge, DEFAULT_CONNECTION, DEFAULT_BAUD, LOG_DIR

bridge = Bridge()

# ---------------------------------------------------------------------------
# FastAPI layer
# ---------------------------------------------------------------------------
@asynccontextmanager
async def lifespan(app: FastAPI):
    # Autonomous mode: set GCS_CONNECTION (and optionally GCS_BAUD) in the
    # environment and the backend connects itself and self-heals forever.
    #   GCS_CONNECTION="udp:127.0.0.1:14551"  (Mission Planner forward)
    #   GCS_CONNECTION="/dev/ttyUSB0" GCS_BAUD=57600  (direct radio)
    if os.environ.get("GCS_AUTOCONNECT") == "1":
        bridge.start_supervisor(DEFAULT_CONNECTION, DEFAULT_BAUD)
    yield

app = FastAPI(title="HIT GCS Remote API", lifespan=lifespan)


class ArmBody(BaseModel):
    arm: bool


class ModeBody(BaseModel):
    mode: str = Field(examples=["GUIDED"])


class TakeoffBody(BaseModel):
    altitude: float = Field(gt=0, le=1000)


class GotoBody(BaseModel):
    lat: float = Field(ge=-90, le=90)
    lon: float = Field(ge=-180, le=180)
    altitude: float = Field(gt=0, le=1000)


def _run(fn, *args):
    """Run blocking bridge call in a worker thread (keeps event loop free)."""
    return asyncio.get_running_loop().run_in_executor(None, fn, *args)


class ConnectBody(BaseModel):
    connection: str = Field(default=DEFAULT_CONNECTION,
                            examples=["COM5", "/dev/ttyUSB0",
                                      "tcp:127.0.0.1:5760"])
    baud: int = Field(default=DEFAULT_BAUD,
                      description="Serial baud; 57600 for telemetry radios")


@app.post("/connect")
async def connect(body: ConnectBody = ConnectBody()):
    try:
        await _run(bridge.connect, body.connection, body.baud)
        return {"connected": True, "connection": body.connection}
    except Exception as e:
        raise HTTPException(status_code=503, detail=str(e))


@app.post("/disconnect")
async def disconnect():
    """Drop the drone link and stand down auto-reconnect, so the
    operator can switch targets (e.g. SITL -> real drone) at runtime."""
    return await _run(bridge.disconnect)


@app.get("/status")
async def status():
    return bridge.snapshot()


@app.get("/ports")
async def list_ports():
    """List serial ports plus a SITL preset."""
    ports = []
    try:
        from serial.tools import list_ports as _lp
        for p in _lp.comports():
            ports.append({"device": p.device,
                          "description": p.description or p.device})
    except Exception as e:
        ports.append({"device": "", "description": f"(port scan failed: {e})"})
    ports.append({"device": "tcp:127.0.0.1:5760",
                  "description": "SITL simulator (local)"})
    return {"ports": ports, "bauds": [57600, 115200, 921600, 38400, 9600]}


def _guard(exc: Exception) -> HTTPException:
    if isinstance(exc, ConnectionError):
        return HTTPException(status_code=503, detail=str(exc))
    if isinstance(exc, ValueError):
        return HTTPException(status_code=400, detail=str(exc))
    if isinstance(exc, TimeoutError):
        return HTTPException(status_code=504, detail=str(exc))
    return HTTPException(status_code=500, detail=str(exc))


@app.post("/command/arm")
async def cmd_arm(body: ArmBody):
    try:
        return await _run(bridge.arm, body.arm)
    except Exception as e:
        raise _guard(e)


@app.post("/command/mode")
async def cmd_mode(body: ModeBody):
    try:
        return await _run(bridge.set_mode, body.mode.upper())
    except Exception as e:
        raise _guard(e)


@app.post("/command/takeoff")
async def cmd_takeoff(body: TakeoffBody):
    try:
        return await _run(bridge.takeoff, body.altitude)
    except Exception as e:
        raise _guard(e)


@app.post("/command/goto")
async def cmd_goto(body: GotoBody):
    try:
        return await _run(bridge.goto, body.lat, body.lon, body.altitude)
    except Exception as e:
        raise _guard(e)


class RtlBody(BaseModel):
    vtol_land: bool = Field(
        default=False,
        description="QuadPlane: use QRTL (fly home, hover, land "
                    "vertically) instead of fixed-wing RTL loiter")


@app.post("/command/rtl")
async def cmd_rtl(body: RtlBody = RtlBody()):
    try:
        return await _run(bridge.rtl, body.vtol_land)
    except Exception as e:
        raise _guard(e)


@app.get("/modes")
async def modes():
    """Modes valid for the connected vehicle — frontend builds its mode
    buttons from this list (copter and QuadPlane modes are disjoint)."""
    try:
        return await _run(bridge.available_modes)
    except Exception as e:
        raise _guard(e)


@app.post("/command/land")
async def cmd_land():
    """Land at the current position (QLAND on QuadPlane, LAND on copter)."""
    try:
        return await _run(bridge.land)
    except Exception as e:
        raise _guard(e)


@app.post("/command/pause")
async def cmd_pause():
    """Hold position now (QLOITER/LOITER). Mission resumes with /resume."""
    try:
        return await _run(bridge.pause)
    except Exception as e:
        raise _guard(e)


@app.post("/command/resume")
async def cmd_resume():
    """Continue the paused AUTO mission from the current item."""
    try:
        return await _run(bridge.resume)
    except Exception as e:
        raise _guard(e)


class SpeedBody(BaseModel):
    speed: float = Field(gt=0, le=100, description="m/s")
    airspeed: bool = Field(
        default=True,
        description="True = airspeed target (plane/VTOL); "
                    "False = groundspeed (copter)")


@app.post("/command/speed")
async def cmd_speed(body: SpeedBody):
    try:
        return await _run(bridge.change_speed, body.speed, body.airspeed)
    except Exception as e:
        raise _guard(e)


class AltitudeBody(BaseModel):
    altitude: float = Field(gt=0, le=1000, description="relative alt, m")


@app.post("/command/altitude")
async def cmd_altitude(body: AltitudeBody):
    """GUIDED altitude nudge, keeping the current position target."""
    try:
        return await _run(bridge.change_altitude, body.altitude)
    except Exception as e:
        raise _guard(e)


class SetWpBody(BaseModel):
    seq: int = Field(ge=0, le=700)


@app.post("/command/set_wp")
async def cmd_set_wp(body: SetWpBody):
    """Jump the active mission to this item (map click: 'skip to here')."""
    try:
        return await _run(bridge.set_current_wp, body.seq)
    except Exception as e:
        raise _guard(e)


@app.get("/events")
async def events(since: int = 0):
    """FC status messages (arming failures, prearm reasons, warnings)
    newer than `since`. WS clients get these pushed; this is for polling
    or backfilling a message console on (re)connect."""
    return {"events": bridge.events_since(since)}


@app.get("/logs")
async def logs_list():
    """Flight logs recorded by the backend (one CSV per armed flight)."""
    if not LOG_DIR.exists():
        return {"dir": str(LOG_DIR), "logs": []}
    files = sorted(LOG_DIR.glob("flight_*.csv"), reverse=True)
    return {"dir": str(LOG_DIR),
            "logs": [{"name": f.name, "size": f.stat().st_size}
                     for f in files]}


@app.get("/logs/{name}")
async def logs_get(name: str):
    # strict name check — no path traversal
    if not (name.startswith("flight_") and name.endswith(".csv")
            and "/" not in name and "\\" not in name and ".." not in name):
        raise HTTPException(status_code=400, detail="Bad log name")
    path = LOG_DIR / name
    if not path.exists():
        raise HTTPException(status_code=404, detail="Log not found")
    return FileResponse(path, media_type="text/csv", filename=name)


class SetHomeBody(BaseModel):
    use_current: bool = Field(default=True, description="True = set home to current vehicle location; False = use specific lat/lon/alt")
    lat: float = Field(default=0.0, ge=-90, le=90)
    lon: float = Field(default=0.0, ge=-180, le=180)
    alt: float = Field(default=0.0, ge=-1000, le=10000)


@app.post("/command/set_home")
async def cmd_set_home(body: SetHomeBody):
    try:
        return await _run(bridge.set_home, body.use_current, body.lat, body.lon, body.alt)
    except Exception as e:
        raise _guard(e)


class TransitionBody(BaseModel):
    fixed_wing: bool = Field(
        description="True -> fixed-wing (forward flight); "
                    "False -> multicopter (hover)")


@app.post("/command/transition")
async def cmd_transition(body: TransitionBody):
    try:
        return await _run(bridge.vtol_transition, body.fixed_wing)
    except Exception as e:
        raise _guard(e)


class Waypoint(BaseModel):
    lat: float = Field(ge=-90, le=90)
    lon: float = Field(ge=-180, le=180)
    alt: float = Field(ge=0, le=10000)   # ge=0: fence vertices use alt 0
    command: Optional[int] = None      # MAV_CMD, default NAV_WAYPOINT
    frame: Optional[int] = None        # MAV_FRAME, default GLOBAL_RELATIVE_ALT
    param1: float = 0
    param2: float = 0
    param3: float = 0
    param4: float = 0


class MissionBody(BaseModel):
    waypoints: list[Waypoint] = Field(min_length=1, max_length=700)


class ParamSetBody(BaseModel):
    value: float


@app.get("/mission")
async def mission_get():
    try:
        items = await _run(bridge.mission_download)
        return {"count": len(items), "items": items}
    except Exception as e:
        raise _guard(e)


@app.post("/mission")
async def mission_post(body: MissionBody):
    try:
        wps = [w.model_dump(exclude_none=True) for w in body.waypoints]
        return await _run(bridge.mission_upload, wps)
    except Exception as e:
        raise _guard(e)


@app.delete("/mission")
async def mission_delete():
    try:
        return await _run(bridge.mission_clear)
    except Exception as e:
        raise _guard(e)


@app.post("/command/mission_start")
async def cmd_mission_start():
    try:
        return await _run(bridge.mission_start)
    except Exception as e:
        raise _guard(e)


def _list_endpoints(kind: str):
    """GET/POST/DELETE trio for fence and rally via the same transport."""

    @app.get(f"/{kind}", name=f"{kind}_get")
    async def _get():
        try:
            items = await _run(bridge.mission_download, kind)
            return {"count": len(items), "items": items}
        except Exception as e:
            raise _guard(e)

    @app.post(f"/{kind}", name=f"{kind}_post")
    async def _post(body: MissionBody):
        try:
            wps = [w.model_dump(exclude_none=True) for w in body.waypoints]
            return await _run(bridge.mission_upload, wps, kind)
        except Exception as e:
            raise _guard(e)

    @app.delete(f"/{kind}", name=f"{kind}_delete")
    async def _delete():
        try:
            return await _run(bridge.mission_clear, kind)
        except Exception as e:
            raise _guard(e)


# /fence: polygon vertices (NAV_FENCE_POLYGON_VERTEX_INCLUSION, param1 =
# vertex count) or circles; /rally: NAV_RALLY_POINT items — safe QRTL
# landing spots other than home. Frontend supplies the command numbers.
_list_endpoints("fence")
_list_endpoints("rally")


@app.get("/parameters")
async def params_all():
    try:
        return await _run(bridge.param_fetch_all)
    except Exception as e:
        raise _guard(e)


@app.get("/parameters/{name}")
async def params_get(name: str):
    try:
        return await _run(bridge.param_get, name.upper())
    except Exception as e:
        raise _guard(e)


@app.put("/parameters/{name}")
async def params_set(name: str, body: ParamSetBody):
    try:
        return await _run(bridge.param_set, name.upper(), body.value)
    except Exception as e:
        raise _guard(e)


@app.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket):
    """Typed JSON frames:
      {"type": "state", ...snapshot}  at 10 Hz
      {"type": "event", "seq", "severity", "severity_name", "text", "time"}
        pushed as FC STATUSTEXT arrives (arming failures, warnings, etc.)
    Frontends route on "type"; unknown types must be ignored (forward
    compatibility)."""
    await ws.accept()
    last_seq = 0
    # backfill recent events so a (re)connecting client sees context
    for evt in bridge.events_since(0)[-20:]:
        last_seq = evt["seq"]
        await ws.send_json({"type": "event", **evt})
    try:
        while True:
            for evt in bridge.events_since(last_seq):
                last_seq = evt["seq"]
                await ws.send_json({"type": "event", **evt})
            await ws.send_json({"type": "state", **bridge.snapshot()})
            await asyncio.sleep(0.1)
    except (WebSocketDisconnect, Exception):
        # abrupt client drops raise transport errors, not only
        # WebSocketDisconnect — either way, just end this stream
        pass