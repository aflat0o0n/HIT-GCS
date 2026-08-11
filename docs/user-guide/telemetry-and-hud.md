# Telemetry & HUD

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The GCS shows live vehicle state two ways: a **synthetic attitude indicator** (the
HUD / artificial horizon) and **map / panel readouts**. Both are fed from the same
10 Hz telemetry stream.

---

## Where telemetry comes from

1. The `Bridge` receive loop maintains vehicle state from incoming MAVLink messages.
2. [`mavlink_thread.py`](../../GCS_Project/mavlink_thread.py) polls `Bridge.snapshot()`
   at 10 Hz and emits **only the fields that changed** as a `telemetry` signal — so the
   GUI restyles only when something actually moved.
3. `update_telemetry` in the GUI applies those fields to the HUD, map overlays, and
   status readouts; `update_position` moves the map marker.

---

## The synthetic attitude indicator

`AttitudeIndicator` is a custom-painted artificial horizon. It renders:

| Element | Source field(s) |
| --- | --- |
| Roll / pitch horizon (sky/ground) | `roll`, `pitch` |
| Compass strip + heading | `heading` |
| Wind arrow (speed + direction) | `wind_speed`, `wind_dir` |
| Speed tape | `speed` (ground), `airspeed` |
| Altitude tape | `alt` (relative) |
| Armed / Disarmed badge | `armed` |
| Bottom strip | `mode`, `battery`, `gps_fix` |
| VTOL state banner | `vtol_state` |

The centre aircraft marker is fixed while the horizon rotates and shifts behind it.

### Armed state

Armed state is deliberately the loudest thing on the panel, in three places at once:

- A filled **badge** at the bottom of the horizon — red `ARMED` / green `DISARMED`,
  sized to the panel and opaque, so it reads over sky, ground or camera video alike.
  Nothing is drawn until the vehicle has actually reported a state.
- The horizon's **outer border turns red while armed**, which is visible from the
  corner of the eye while the operator is reading the map.
- A **line under the Arm button** in the tab bar (`_set_arm_status`): `No data` /
  `Disarmed` / `ARMED` (red). The button says what a *click will do* (`Arm` /
  `Disarm`, `_refresh_arm_button`); the line under it says what the vehicle *is*.
  It matches the link readout under the Connect button (`_set_link_status`) — both
  are plain text, never chips or outlines, so nothing beside the arm control looks
  like a second button to press.

Behind the ball there is no scenery: with no camera the horizon is blank — flat sky
and ground and a thin horizon line, so nothing competes with the symbology. When a
**background camera** is connected from the horizon panel's own strip, that camera's
live video fills the backdrop — sky and ground then become a light tint over the
picture, and the horizon line thins to a hairline so it does not distract from the
video. See
[Camera & video → The background camera](camera-and-video.md#the-background-camera-behind-the-horizon).

---

## Status readouts

Alongside the horizon and on the map overlays you get:

- **Link** — `LINK OK` (green) / `NO LINK` (red), from `link_alive`.
- **GPS** — fix type (No GPS / No Fix / 2D / 3D / DGPS / RTK Float / RTK Fixed),
  satellite count, and HDOP.
- **Battery** — remaining percentage (and voltage / current in the engine state).
- **Flight mode** and **armed** state, which also drive the mode buttons and the Arm
  button.

---

## Telemetry fields reference

The engine's `snapshot()` returns these fields (see the
[MAVLink Bridge API](../reference/mavlink-bridge-api.md)):

| Field | Meaning |
| --- | --- |
| `lat`, `lon`, `alt_rel` | Position and relative altitude. |
| `mode`, `armed` | Flight mode name and armed state. |
| `roll`, `pitch`, `yaw`, `heading` | Attitude and heading (degrees). |
| `groundspeed`, `airspeed`, `climb` | Speeds and climb rate. |
| `throttle` | Throttle percent. |
| `wind_speed`, `wind_dir` | Estimated wind. |
| `battery_v`, `battery_a`, `battery_pct` | Battery voltage / current / percent. |
| `gps_fix`, `gps_fix_name`, `satellites`, `hdop` | GPS quality. |
| `ekf_ok`, `ekf_flags` | EKF health. |
| `vehicle` | `copter` / `plane` / `vtol`. |
| `vtol_state` | `mc` / `fw` / `transition_*` (QuadPlane). |
| `landed_state` | On ground vs in air. |
| `current_wp`, `wp_dist` | Active waypoint and distance. |
| `home_lat`, `home_lon`, `home_alt` | Home position. |
| `last_heartbeat`, `link_alive`, `connected` | Link health. |

GPS fix types are mapped to text via `GPS_FIX_TYPES`, and VTOL state to a banner via
`VTOL_STATE_LABELS`.

---

Related: [Flight control](flight-control.md) · [Maps & offline tiles](maps-and-offline-tiles.md)
