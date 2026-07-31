# Testing with SITL

[← Documentation home](../Home.md) · [Development](../Home.md#development)

You can develop and test the whole GCS against a **simulated vehicle** (SITL —
Software-In-The-Loop) with no hardware. There are two ways to get SITL:

1. **Mission Planner's built-in simulator** (easiest on Windows).
2. **ArduPilot SITL** built from source (Linux / macOS) — see the
   [ArduPilot SITL docs](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html).

> ⚠️ The end-to-end flight test commands a real takeoff. **Never run it against a real
> vehicle.**

---

## Option A — Mission Planner SITL (desktop GUI)

1. Mission Planner → **SIMULATION** → pick a vehicle; keep the
   `ArduCopter.exe` / `ArduPlane.exe` window open.
2. Run the GCS: `python run.py`.
3. **Connect** → **Network (TCP)** → `127.0.0.1` port **`5762`**.

See [Connections](../user-guide/connections.md).

---

## Option B — ArduPilot SITL + the backend service

This mirrors the packaged topology. Full steps are in
[`GCS/Backend_execution_commands.md`](../../GCS/Backend_execution_commands.md); the
short version:

**Terminal 1 — the simulated drone**

```bash
cd ~/ardupilot
./build/sitl/bin/arducopter --model quad --speedup 4 \
    --home 33.6844,73.0479,500,0 --serial0 tcp:0
```

**Terminal 2 — the backend against SITL**

```bash
cd GCS
GCS_CONNECTION="tcp:127.0.0.1:5760" python3 -m uvicorn \
    GCS_backend_service:app --host 127.0.0.1 --port 8000
```

**Terminal 3 — connect and verify**

```bash
curl -X POST http://localhost:8000/connect -H 'Content-Type: application/json' -d '{}'
curl http://localhost:8000/status
```

Expect `{"connected":true,...}` and a status with a position fix, a mode, and
`"link_alive":true`. If you see "No heartbeat", SITL is still booting — wait ~20 s and
retry.

---

## End-to-end flight test

[`GCS/test_flight.py`](../../GCS/test_flight.py) is a full regression that drives
connect → position fix → parameter read/verified-write → GUIDED → arm → takeoff →
precision goto → mission upload/verified-download → AUTO → RTL → landing:

```bash
cd GCS
python3 test_flight.py
```

A healthy run ends with all steps passing. A failed "position fix" step usually means
the simulated GPS needed longer to converge — just rerun.

---

## Full production topology

[`GCS/GCS_launcher.py`](../../GCS/GCS_launcher.py) can bring up the whole stack (router
+ backend) and health-check it, then let a real Mission Planner join in parallel on a
spare seat (e.g. `udp:127.0.0.1:14550`). Again see
[`Backend_execution_commands.md`](../../GCS/Backend_execution_commands.md) for the
exact commands and the teardown check.

---

Related: [Connections](../user-guide/connections.md) · [Backend guide](../backend.md) ·
[Build & packaging](build-and-packaging.md)
