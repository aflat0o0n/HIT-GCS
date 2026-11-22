# Mission planning

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The **Plan** tab opens the **Mission Planning window** (`MissionPlannerWindow`), a
dedicated editor for building, editing, and transferring waypoint missions. It has its
own map, so you can keep the Data tab's live view open behind it.

## The screen

The window is laid out the way Mission Planner lays it out — the map is the screen, and
the chrome sits in rows along its edges:

- **HOME**, across the top in a single row: its latitude, longitude and altitude, with
  **Pick**, **Drone Pos** and **Set on Vehicle** beside them, and the **total mission
  length in kilometres** after those.
- **The mission list**, docked across the bottom: one toolbar row — Clear All, Clear on
  Vehicle, Read, Write, the mission file path, Load and Save — then the waypoint grid,
  then the status line.

Both float **over** the map rather than taking space from it. The map is the full size
of the window at all times, so collapsing the list or dragging it taller reveals what
was underneath instead of resizing and re-centring the view — nothing on screen jumps.

The strip between the map and the list is both its handle and its edge:

- **Click** it to collapse the list (`toggle_waypoint_panel`) and to bring it back. It
  only moves when you click it — nothing auto-hides while you are planning.
- **Drag** it to resize the list. Up is taller, down is shorter, between the toolbar
  plus one row and whatever still leaves 160 px of map above it. The height is yours for
  the session, and collapsing and reopening comes back to it.

A drag is told from a click by distance, so a shaky hand on the collapse button does not
resize the list by four pixels.

While the list is collapsed the strip shows what is behind it, and a gold dot if a
status message arrived meanwhile (the status line lives inside the list); the dot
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

### The P1–P4 columns

A mission item carries four bare floats, and what they mean depends entirely on the
command. The four columns after **Command** are named for the parameters of the
**row you have selected**, the way Mission Planner does it:

| Command | P1 | P2 | P3 | P4 |
| --- | --- | --- | --- | --- |
| `WAYPOINT` | Delay | Acc radius | Pass by | Yaw angle |
| `VTOL_TAKEOFF` | – | Trans hdg | – | Yaw angle |
| `LAND` | Abort alt | Prec land | – | Yaw angle |
| `LOITER_TURNS` | Turns | – | Radius | Xtrack |
| `DELAY` | Delay | Hour | Minute | Second |
| `DO_JUMP` | WP num | Repeat | – | – |
| `SCRIPT_TIME` | Cmd # | Timeout | arg1 | arg2 |

Select a row, or change its command, and the headers follow it — changing a command
also selects that row, so the headers and the highlighted row always describe the same
waypoint. With nothing selected the columns read `P1`–`P4`.

A **`–` header, and a `-` in the cell**, means the command does not use that parameter.
Those cells cannot be typed into and the stored value is left exactly as loaded, so a
number entered under one command can never reach the aircraft as something else under
another — `param2` is an acceptance radius on a `WAYPOINT`, a front transition heading
on a `VTOL_TAKEOFF` and the hour of the day on a `DELAY`.

Which parameters a command uses, and the full text on each cell's tooltip, come from the
pymavlink dialect at runtime — the same source the Command dropdown is built from. Only
the short column names are held in the GCS, because a header has room for two words and
the dialect's descriptions are sentences.

> The header row names one row's parameters. Other rows keep their own values in place
> underneath it, so a figure in the `Acc radius` column may be a transition heading on a
> takeoff row; its own tooltip always names the right thing.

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

## Mission length

The **Mission x.xx km** readout on the home row is the total ground distance the
aircraft flies through the plan. It updates as you build: adding, moving, deleting or
reordering a waypoint, changing a command, moving home, or loading a mission all move
the number.

- It is measured **from home** when home is known, because the leg out to waypoint 1 is
  flown — a mission whose first waypoint is 3 km from the launch point is 3 km longer
  than the waypoints alone suggest. Until home is known, it starts at waypoint 1 and the
  tooltip says so.
- Only items the aircraft flies **to** count. `DO_` and `CONDITION_` commands carry no
  position and add nothing, and a positioned row you have not placed yet (still 0/0)
  is skipped rather than routed through.
- It is **ground distance**, great-circle between consecutive items — the climb over a
  leg is a rounding error against its length.
- The **return leg is not included.** What RTL costs depends on where the aircraft ends
  up, which the plan does not fix.

Hover it for the figure in metres, the number of legs, and what it measured from.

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

## Swarm missions: one mission per drone

When the **Swarm** window has drones (copters only: a VTOL gets no chip, and a swarm
mission may not hold VTOL_TAKEOFF / VTOL_LAND), the Plan screen's mission list gets a
**MISSION FOR** row: **This vehicle** (the header connection, exactly as
before) and one chip per drone, in its Swarm colour.

1. Click **Drone 1** and plan its route as usual: click the map, edit the
   table. New waypoints start at that drone's **height layer**.
2. Click **Drone 2**. The table and map switch to drone 2's mission; the
   other drones' routes stay on the map, faint, in their colours, with a
   live marker for each drone (D1, D2 ...).
3. **Write / Read / Clear on Vehicle** act on the selected drone, through the
   Swarm window's link (one ESP32-S3 port is enough).
4. **Upload all** writes every drone's mission, one drone after another, with
   progress per drone. A drone that fails (link lost, refused) does not stop
   the others; send it again.

Each chip shows its state: **✓** written to the drone, **●** changed since
the last write, **–** no mission yet, or the progress of a transfer.

### Automatic spacing between drones

| Button | What it does |
| --- | --- |
| **Height layers** | Puts every drone's mission on its own height: the Swarm window's takeoff height (lowest ID) plus one step per drone. The step is never less than the vertical separation limit + 1 m. The height profile of each mission is kept; landing and RTL items are not moved. |
| **Copy route to others** | Copies the selected drone's route to the other drones. Each copy moves sideways (to the right of the direction of travel) by 1.5 × the horizontal separation limit, at least 15 m, per drone, and onto its own height layer. |
| **Check spacing** | Finds every place where two drones' routes, including their climbs from their take-off spots, come closer than the Swarm window's horizontal **and** vertical limits. Routes are compared as paths, not in time. |

**Write** and **Upload all** run the checks first:
* a mission without a takeoff gets one at its start (a copter cannot start
  AUTO from the ground without one);
* if routes come too close, a dialog lists them and offers **Fix with height
  layers**, **Write anyway** or **Cancel**. Routes that meet near take-off
  spots cannot be fixed by heights: place the drones further apart.

To fly: Swarm window → **Apply fail-safe** and RTL altitudes → **Guided** →
**Arm** → **Auto**. A drone armed on the ground starts its mission, takeoff
included, without the throttle being raised (the GCS sends Mission
Planner's *Start Mission* command).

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
