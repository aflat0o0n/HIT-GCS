# Mission planning

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The **Plan** tab opens the **Mission Planning window** (`MissionPlannerWindow`), a
dedicated editor for building, editing, and transferring waypoint missions. It has its
own map, so you can keep the Data tab's live view open behind it.

## The waypoint panel

The waypoint table and the mission controls are docked down the **right** side, floating
**over** the map rather than taking space from it. The map is the full width of the
window at all times, so collapsing the panel reveals what was underneath instead of
resizing and re-centring the view — nothing on screen jumps.

The slim strip beside the panel collapses it (`toggle_waypoint_panel`) and brings it
back. It only moves when you click it — nothing auto-hides while you are planning.

While the panel is collapsed the strip shows what is behind it, and a gold dot if a
status message arrived meanwhile (the status line lives inside the panel); the dot
clears and the message is on the status line when you open it again.

---

## Building a mission

### Add waypoints

- **Click the map** to drop a waypoint at that point (`add_waypoint`, default altitude
  20 m), or press the small **+** that floats on the empty row under the last
  waypoint, in the Command column, to add one on the end (`append_waypoint`). It
  follows the grid — down as rows are added, sideways if a column changes width — and
  steps aside while a row is being dragged.
- Waypoints appear in an **editable table** (`_refresh_wp_table`) with sequence,
  latitude, longitude, and altitude columns.

### Edit waypoints

- **Edit any cell** in the table to change a waypoint's lat / lon / alt
  (`_on_wp_table_edited`); the map markers redraw (`_redraw_markers`).
- **Drag a marker** on the map to move a waypoint (`_on_waypoint_dragged`).
- **Select** a table row to highlight the matching marker (`_on_wp_selected`).
- **Delete** a waypoint (`delete_waypoint`) or **Clear** the whole plan
  (`clear_waypoints`).
- **Drag a row** by its number, latitude or longitude cell to change the order the
  mission flies (`_move_waypoint`). A gold line shows where the row will land — it drops
  *between* rows, never onto one, so nothing is ever replaced. The command, altitude and
  parameters travel with the row. `tools/waypoint_drag_check.py` exercises this with a
  real mouse.

### Acceptance radius and pass-by

Two columns match Mission Planner's, and edit the same mission-item parameters:

| Column | Item field | Meaning |
| --- | --- | --- |
| **Acc rad** | `param2` | How close the aircraft must come for the waypoint to count as reached. `0` leaves it to the vehicle's own `WP_RADIUS`. |
| **Pass by** | `param3` | `0` flies through the waypoint; a value lets the aircraft cut the corner at that radius. |

Both are live on a **WAYPOINT** row and show `-` on every other command, because
`param2` and `param3` mean those things on `NAV_WAYPOINT` and nothing else — on a
`VTOL_TAKEOFF` `param2` is the front-transition heading, on a `LAND` it is the
precision-land mode, and across the LOITER family `param3` is a loiter radius. On those
rows the value is shown as `-`, left exactly as loaded, and cannot be typed over.

### Takeoff waypoints

Set a row's **Command** to `TAKEOFF` (or `VTOL_TAKEOFF`) and the aircraft climbs to that
row's altitude — but it climbs **where it stands**: ArduPilot ignores a takeoff item's
latitude and longitude. On its own that means a plan whose waypoint 1 is a takeoff lifts
off at home and then flies straight to waypoint 2, skipping the spot waypoint 1 was
placed on.

**Write** handles this for you. Each takeoff that has a position on the map is uploaded
followed by an ordinary waypoint at that same position and altitude, so the aircraft
climbs, flies to waypoint 1, and carries on to waypoint 2 — the route drawn on the map.
The confirmation dialog counts these added waypoints before you commit, and the status
line reports them after the upload; **Read** shows them, because they are genuinely on
the vehicle. Nothing is added to a takeoff that has no position, and a plan that already
has a waypoint under its takeoff is uploaded unchanged.

---

## Home position

The window has compact home-position controls:

| Action | Method |
| --- | --- |
| Show the current home | `show_home` |
| Pick home on the map | `toggle_home_pick` |
| Use the drone's current position as home | `home_from_drone` |
| Send a new home to the vehicle | `send_home_to_vehicle` |

Home can be sourced from the vehicle or set by the operator, then written to the
aircraft.

---

## Transferring the mission

### Write (upload) to the vehicle

**Write** uploads the current waypoint list to the aircraft (`write_mission` →
`Bridge.mission_upload`). Upload is **verified**: progress is reported per waypoint
(`on_mission_status`) and the vehicle acknowledges the count. Because upload shares the
single telemetry connection, it is queued rather than opening a second link.

### Read (download) from the vehicle

**Read** downloads the mission currently stored on the vehicle (`read_mission` →
`Bridge.mission_download`), populating the table and map
(`on_mission_downloaded`). The home item (seq 0) is dropped from the editable list.

### Start the mission

Switch to **Auto** mode (see [Flight control](flight-control.md)) — or use the engine's
`mission_start` — to begin flying the uploaded mission.

---

## Mission files

Missions can be saved to and loaded from disk:

- **Load** a mission file (`browse_file` / `load_mission_file`).
- **Save** the current plan to a file (`save_mission_file`).

This lets you prepare missions ahead of time and reuse them across sessions.

---

## Live vehicle on the plan map

While planning, the window can still track the aircraft: `update_drone_position` /
`set_drone_heading` draw the live vehicle marker, and `center_on_drone` re-centres the
plan map on it. `sync_live_state` keeps the window in step with the main app when it is
shown.

---

Related: [Flight control](flight-control.md) · [Parameters](parameters.md) ·
[MAVLink Bridge API](../reference/mavlink-bridge-api.md)
