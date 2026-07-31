# Connections

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The **Connect** button (top-right of the window) opens a link to your vehicle. The GCS
supports three connection types, chosen in the header's connection cluster.

---

## Connection types

The type selector (`conn_type_combo`) offers:

| Type | Fields | Example |
| --- | --- | --- |
| **Serial (COM + Baud)** | Port + baud rate | `COM7` @ `57600`, `/dev/ttyUSB0` @ `57600` |
| **Network (TCP)** | IP + port | `127.0.0.1:5762` (SITL beside Mission Planner) |
| **Network (UDP)** | IP + port | `0.0.0.0:14550` (a Mission Planner forward) |

The default is **Network (TCP)**. Baud rates offered for serial: 9600, 19200, 38400,
57600, 115200, and more.

Internally the selection is turned into a pymavlink connection string by
`_build_connection_string`, e.g. `tcp:127.0.0.1:5762`, `udp:0.0.0.0:14550`, or the raw
serial device.

---

## Common setups

### Mission Planner SITL on the same PC

1. Mission Planner → **SIMULATION** → choose the vehicle; keep the
   `ArduCopter.exe` / `ArduPlane.exe` window open.
2. GCS: **Network (TCP)**, `127.0.0.1`, port **`5762`**.

> The SITL that Mission Planner launches typically exposes extra TCP ports (e.g.
> `5762`, `5763`) for additional clients — use one of those so you don't take Mission
> Planner's own port.

### A real telemetry radio / autopilot

- **Serial (COM + Baud)**. On Windows the port is `COMx`; on Linux it is usually
  `/dev/ttyUSB0` or `/dev/ttyACM0`. Telemetry radios are commonly `57600` baud; a
  USB-connected flight controller is often `115200`.

### A UDP forward

- **Network (UDP)**, host `0.0.0.0`, port `14550` to receive a stream forwarded from
  another GCS or a router such as MAVProxy.

---

## The single-connection rule

SITL and most telemetry radios accept **only one MAVLink client**. This GCS therefore
uses **one shared connection** for telemetry, commands, missions, and parameters — all
outgoing commands are queued through a single background worker rather than opening a
second link. This is why you can run the GCS without it fighting Mission Planner for
the port (as long as you connect on a spare port / seat).

The engine also sets its MAVLink source system to `254` (not `255`) so a flight
controller or router does not confuse it with a Mission Planner running alongside.

---

## What "connected" means

On **Connect**, the engine calls `wait_heartbeat(timeout=15)`. When a heartbeat
arrives:

- the connection status pill shows **connected**;
- the link indicator flips to **LINK OK** (green);
- telemetry begins streaming at 10 Hz.

If no heartbeat is seen within 15 seconds you get a clear error — check the address /
port, the baud rate, and that the vehicle is powered. If the link later goes quiet for
more than 5 seconds (`HEARTBEAT_TIMEOUT_SECONDS`), the GCS reports
**"Connection lost (no heartbeat)"**.

See [Troubleshooting](../troubleshooting.md) for connection problems.

---

## Configuring the default connection

For the FastAPI backend variant, the connection can also come from the
`GCS_CONNECTION` / `GCS_BAUD` environment variables or `gcs_config.json`
(`drone_connection`, `drone_baud`). See [Configuration](../reference/configuration.md).

---

Related: [Flight control](flight-control.md) · [Telemetry & HUD](telemetry-and-hud.md)
