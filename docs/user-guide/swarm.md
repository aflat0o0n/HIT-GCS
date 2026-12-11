# Swarm: several drones from one GCS

[← Documentation home](../Home.md) · [Design](../design/swarm-flow.md) · [Mesh link](../design/mesh-link.md)

The **Swarm** tab (after Log in the header) opens a window that connects and
flies several drones at once. It is separate from the single-vehicle
connection in the main header, and it keeps running when you hide it, so the
fleet stays supervised.

> **The Swarm is for copters only.** A VTOL / QuadPlane that turns up on a
> swarm link is shown (its card reads *VTOL / plane – not in the Swarm*, and
> it appears on the map and in the separation alarm), but it gets **no** swarm
> commands, readiness writes, return heights or missions; its tick box cannot
> be ticked. Fly a VTOL from the main screen on its own connection.

## Before the first swarm flight

1. **Give every drone its own system ID:** `MAV_SYSID` = 1, 2, 3 …
   (`SYSID_THISMAV` before ArduPilot 4.7). Two drones on the same ID are
   flagged **ID CONFLICT**, and every command to that ID is refused.
2. **Connect the links** (top bar). Choose one of:
   - **UDP listen**: this PC waits for the drones' data. Use it when the mesh,
     bridge, companion computer or a MAVLink forward sends to this PC's IP.
     **Listen IP** is `0.0.0.0` by default (every network adapter); type this
     PC's own address on the mesh network to listen on that adapter only.
     **Port** is 14550 by default.
   - **UDP send to IP (mesh / bridge)**: this PC sends to one mesh node or
     bridge, and the node answers back. Type the node's **IP** and **Port**. The
     default is `192.168.2.1 : 14550`, the address of a DroneBridge ESP32's own
     Wi-Fi network.
   - **DDL radios (multicast or to this PC)**: for the DDLmesh radios. Each AIR unit sends
     its drone's MAVLink either straight to this PC's IP or to a multicast group, on port
     1024 (on the team's bench the air units' destination is the PC's static Ethernet
     address, 192.168.1.6). This link takes both; the relay script `mavlink_mcast_relay_multi.py`
     is no longer needed. Fields:
     - **Group**: the multicast address and port, default `224.0.0.1:1024`. The port is
       what matters when the radios send straight to the PC;
     - **PC IP**: this PC's address on the radio network, default `192.168.1.6`
       (`0.0.0.0` uses the default adapter);
     - **Air radios**: empty by default = every radio that sends; the log names each one
       ("radio 192.168.1.x is sending MAVLink", "system ID 2 comes from radio …"). To ignore
       anything else (e.g. the ground unit echoing), list the AIR units' own IPs, comma
       separated. **Radios that wait to be contacted first must be listed**: if Mission
       Planner connects to them with UDPCI, put the IP you type there into Air radios; the GCS
       then sends its heartbeat to them and they answer.

     The GCS keeps the data of each radio apart (a radio may split one message over two
     packets), and sends a command for a drone only to that drone's radio, at its IP, port
     1024; the GCS heartbeat goes to every radio. **Close Mission Planner and the relay
     first**: on Windows the link takes port 1024 for itself, and refuses to open, saying
     so, if another program holds it. Every drone still needs its own `MAV_SYSID`.
   - **TCP client** or **Serial**: one per radio or connection.

   Each UDP page shows its default next to the fields, e.g. *default 0.0.0.0 :
   14550*; click it to put the default back. An address that cannot work (for
   example sending to 0.0.0.0) is refused with the reason in the log. One link
   can carry any number of drones. The open links show as chips on the right
   (`to 192.168.2.1:14550`, `listen :14550`), which scroll sideways when there
   are more than fit.

   Each drone appears in the fleet list when its flight controller's
   heartbeat arrives. Companion computers and gimbals are noted in the log and
   never listed as drones.
3. **Swarm readiness → Check.** This reads each drone's GCS ID setting,
   GCS-loss fail-safe and return altitude.
4. **Apply fail-safe.** On every drone it sets `MAV_GCS_SYSID` = 254 and
   `MAV_GCS_SYSID_HI` = 255, so the drone hears this GCS. 2.5 s later it
   turns on the GCS-loss fail-safe (`FS_GCS_ENABLE` / `FS_GCS_ENABL` = 1).
   The order matters: the other way round, the drone declares the GCS lost
   at once. It then sets the **battery fail-safe** where it is off or made for
   a different pack: return home at 3.5 V per cell and land at 3.3 V per cell
   (see *Battery fail-safe on the drone* below).
5. **Write staggered RTL altitudes,** e.g. 30 / 35 / 40 m, so the drones never
   return home at the same height (`RTL_ALT_M`).
6. **Check again.** Every drone should show **OK**.

## The screen

| Area | What it shows |
| --- | --- |
| **Fleet (left)** | One card per drone, in ID order. The heart lights gold on every heartbeat and turns red when the link is lost. Link state is LIVE / STALE / LOST / ID CONFLICT. Each card also shows mode, armed, altitude, vertical and ground speed, distance home, battery % and volts (the volts turn orange when low and red when critical; hover for volts per cell), GPS fix and satellites, HDOP, EKF and throttle. The tick box includes the drone in group commands; click a card to centre the map on it. |
| **Map (centre)** | Every drone is drawn as the copter (top view, nose turned to its heading, with an arrow in its colour just ahead of the nose) with its body in the drone's own colour (the colour of its card, label and trail), at about the size of the VTOL icon. Its propellers spin all the time. A ring appears round a drone only when it is in focus (gold) or in an alarm (red). A red banner lists live alarms. The map's buttons sit in one column at the top right: zoom in and out, **Fit all drones** (square-corners icon), download the area for offline use, and street / satellite. |
| **Selected drones** | Takeoff height and step, then Arm, Takeoff, Guided, Hold, Auto, Disarm, RTL and Land, acting on the ticked drones only. Each drone is checked separately: link, ID conflict, airframe type, armed state, and pre-arm checks for Arm. One confirmation lists who gets the command and who doesn't, and why. Disarm is refused for drones in the air. |
| **Takeoff heights** | Base height for the lowest ID, plus a step for each drone after it. Heights follow each drone's place in the selection, so an excluded drone never hands its height to another. |
| **Whole fleet** | **RTL ALL** and **LAND ALL**: every connected drone, never locked. |
| **Safety limits** | Minimum horizontal (default 10 m) and vertical (default 3 m, under the 5 m takeoff step) separation, link-lost timeout and low-battery %. The battery voltage alarm needs no setting: it fires at 3.5 V per cell (CRITICAL at 3.3 V), with the cell count worked out by itself. A vertical limit equal to the height step would alarm on every normal staggered takeoff. Alarms stay up until clear for 3 s, so drones sitting at a limit don't flicker. |
| **Event log (under the map)** | Links, drones joining, each drone's own messages (prefixed D1:, D2: …), every command result and every alarm. |

The window fits any screen size. The fleet panel (left) and the control panel (right) run the full height of the window, each about a fifth of the width (250–330 px). The map takes the rest of the width, with the event log under it. Drag the thin gaps between the panels to resize them, or drag a side panel fully closed to give the map the whole width. Drag the gap between the map and the event log to see more of either.

Hold means **Brake** (stop and hold position). RTL means **RTL**. Each command
uses that drone's own
firmware mode numbers.

## Formation flight

The **FORMATION** section (right-hand panel) flies the ticked drones in a shape around a
**leader**. The followers fly in ArduCopter's own **FOLLOW** mode: each flight controller holds
its place relative to the leader by itself, using the leader's position (and speed). The GCS sets
it up, keeps the leader's position coming, watches, and stops it.

1. **Take off first** (Guided, Arm, Takeoff: staggered heights). A formation is refused while any
   drone is on the ground.
2. Tick the drones, choose:
   - **Shape**: V, Line behind, Side by side, Echelon right / left, Grid;
   - **Leader**: auto (the lowest ticked drone) or a drone;
   - **Spacing** (between neighbours, default 15 m) and **height** (each follower this much higher
     than the one before, default 5 m). A shape that would put two drones inside the separation
     limits is refused before anything is sent;
   - **Relay leader position via the GCS** (on): the GCS also sends the leader's position to every
     follower, so the formation works even if the radios do not pass it drone to drone;
   - **Shape turns with the leader** (on): the shape stays behind the leader as it turns. After a
     sharp turn the followers need some seconds to swing round. **Off**: the shape keeps its
     compass orientation (ahead = north): steadier for missions with corners (surveys).
3. **Start formation** (one confirmation listing each follower's place). The GCS writes each
   follower's `FOLL_*` parameters (and checks them), asks the leader for its position 10 times a
   second, and switches the followers to FOLLOW.
4. **Fly the leader as usual**: its own mission (Auto), Guided, or RC. Keep it slow (about 5 m/s or
   less) with gentle turns: in a turn the outer drones must fly faster.
5. The status line shows how far each follower is from its place (`D2 0.8 m off`).
6. **Stop formation**: followers BRAKE and hold where they are. **RTL ALL / LAND ALL** work at any
   time, formation or not.

The GCS stops the formation by itself (followers hold) when the **leader is LOST** or a
**separation alarm** involves a formation drone. A follower that leaves FOLLOW (its fail-safe, an
RC pilot) is reported; the others carry on.

In the simulator (three ArduCopter SITL drones, `tools/swarm_formation_flight.py`): the V forms
in about 8 s; on straight legs the followers hold their places within about a metre; after a 90°
turn a turning V re-forms within seconds, a compass-fixed V stays close all the way round.

## TEST: take off, hover, RTL (temporary)

> **Temporary test feature: it will be removed in the next build.**

The orange **TEST: TAKE OFF, HOVER, RTL** section (under WHOLE FLEET) does a take-off and return
with no other input:

1. Tick the drones, arm them, set the **Hover time** (10 s to 30 min, default 60 s).
2. Press **Take off + RTL**. After one extra confirmation, the normal **Takeoff** runs, unchanged:
   same heights and step, one at a time if the drones stand closer than 8 m, and the usual
   confirmation.
3. Once every drone is at its take-off height, the countdown starts (shown in the section).
4. When it ends, the normal **RTL** goes to the test drones still in the air. They return at
   their RTL heights and land at home.

**Cancel** stops the countdown and sends no RTL; the drones keep hovering. RTL ALL / LAND ALL work
at any time. Every log line of the test starts with **[TEST]**. The countdown runs in the GCS: if
the GCS goes silent, the drones' own fail-safe (Apply fail-safe) brings them home instead.

## Keeping the drones apart (SPACING)

Drones may stand close together on the ground. In the air they spread out and keep their distance,
in four layers. The **SPACING** section (right-hand panel) holds the settings for all four.

1. **Staggered take-off (automatic).** When any two selected drones stand closer than 8 m, Takeoff
   sends them **one at a time, the highest-going drone first**. Each next drone starts once the one
   before is 5 m up (and at least 3 s later). A lower drone therefore never climbs through a height
   another drone is already at. The confirmation shows the order.
   - RTL, LAND or Disarm stops the sequence; drones not yet started stay on the ground.
   - A drone that does not get up stops the rest.
   - A waiting drone that disarms itself (ArduCopter disarms after about 10 s on the ground) is
     armed again just before its turn.
2. **Spread out.** Tick the drones (in the air, holding in Guided or Brake) and choose **Spacing**
   (10–15 m suggested) and **Line** or **Grid**. Each drone flies to the nearest place around the
   group's centre, and no two paths cross. Each flies at its own height, raised where two are
   closer in height than the Min vertical gap.
3. **Keep distance (GCS, on by default).** When two drones in the air are inside the Min
   horizontal **and** Min vertical gap, now or within the next 6 s (from their speeds), **one**
   drone gives way:

   | The drone is … | What keep distance does with it |
   | --- | --- |
   | landing, RTL / Smart RTL, avoiding (AVOID_ADSB), or a fail-safe | never moved |
   | flown by a pilot (Loiter, Alt Hold, Stabilize, PosHold …) | never moved |
   | in a formation (leader or follower) | never moved (the formation stops itself on a separation alarm) |
   | on a mission (Auto, Circle) | **waits**: Brake, then resumes its mission once clear for 3 s. If stopping would not clear it (the other drone is flying at it, head-on), it **moves aside** instead and resumes afterwards. |
   | holding (Guided, Brake) | **moves** out of the way to the spacing. If the other drone is flying through, it moves sideways out of that drone's track. |

   Of the two drones, the one lower in this table gives way. For two drones of the same kind, the
   **higher ID** gives way. A mission drone that waits and is still in the way then moves aside,
   and resumes its mission afterwards. If two drones are already **inside** the limits, the one with
   right of way also stops, if it is moving and may be commanded. If neither drone may be moved,
   the log says so (watch them).
   Changing a drone's mode yourself takes it back from keep distance. Each step is in the event
   log, prefixed "Keep distance:".
4. **On-board avoidance (ArduPilot AVD).** **On-board avoidance** (drones disarmed) turns on each
   drone's own collision avoidance, sized for drones:
   - warning 10 s / 20 m ahead;
   - at 8 s / 10 m ahead (and within 4 m in height), the drone climbs or descends away by itself (the one above climbs, the
     one below descends), then carries on.

   While they fly, the GCS sends each drone the others' positions as ADS-B traffic (**Send drone
   positions…**, on). This layer works even if the GCS is slow or the operator is busy.
   **A drone is never sent its own position.** In the simulator, a drone that got its own position
   avoided itself for ever. So traffic about a drone goes only on links (or DDL radios) on which
   that drone has never been heard. Drones sharing one radio link cannot be told about each other;
   the log says so once, and keep distance still covers them. One radio per drone (or the DDL
   radios link) gives full coverage.

   No traffic goes to a drone below 8 m, or landing near its home (LAND, or RTL within 15 m of
   home). On a shared link, this applies to everyone on it. In the simulator, drones landing at
   homes 3 m apart otherwise kept switching to AVOID_ADSB and back. Staged take-off, staggered RTL
   heights and keep distance cover those phases.

   After avoiding, a drone goes back to its mode: in **Auto** it carries on with its mission; in
   **Guided** it **holds where it is** (its Guided target is dropped). In a head-on in the simulator
   with keep distance off, the drones switched between AVOID_ADSB and Auto several times while
   passing (at least 4.8 m apart). Treat this layer as the backstop; keep distance is the smooth
   one.

In the simulator (three drones standing 3 m apart, `tools/swarm_spacing_flight.py`):
- **Staged take-off:** D3, D2, D1 in that order. Each left the ground with the one before 10 m up
  or more.
- **Spread out:** a 15 m line.
- **A drone sent onto another:** it stepped back. The other was not moved.
- **A mission through a hovering drone:** the hovering drone moved 17 m aside; the mission never
  stopped.
- **Two missions head-on at 5 m/s each:** the higher ID moved aside at once and resumed; closest
  approach 12.9 m.
- **On-board avoidance alone:** separated a head-on pair in height.
- **Traffic routing:** each drone's own traffic list was checked. The drone alone on its link held
  both others; the two sharing a link held only the first drone, never themselves or each other.
- **Landing at homes 3 m apart:** no avoidance was triggered.

**Keep mission speeds moderate (about 5 m/s) where drones' paths meet.** Keep distance acts about
6 s ahead, and a drone needs a few seconds to stop and step aside.

## Camera screen (Cams)

**Cams** at the top right of the Swarm window opens the camera screen, a window of its own. It
works like a video call: **only the camera pictures fill the window**.

- **Cameras, not drones or radios:** five by default, more with **Set up cameras…** (up to 12).
  Each has a name, an **address** and, optionally, the **drone** it rides on (its colour, height
  and battery then show on the picture's name tag). Address: the camera's IP (a UniPod MT11 is
  played from `rtsp://IP:8554/video1`), a full URL (`rtsp://`, `http://`, a video file), or a USB
  camera number. The defaults are `192.168.1.21` … `.25` (pod of drone N at `192.168.1.2N`);
  change them to the pods' real addresses.
- **Only cameras with video get a picture.** Every switched-on camera is tried all the time; the
  moment its video arrives it gets a picture and the others make room. A camera whose video stops
  for 3 s disappears and is tried again every 5 s. Cameras without video are under **Waiting** in
  the settings bar, with what they last said, **Retry now** and **Switch off / on**.
- **Pin** a picture (its Pin button, or double-click it): it fills the window and the other
  pictures shrink into the **bottom-right corner**, over it. **Unpin** (or double-click again):
  back to the gallery.
- **Settings appear on hover.** On a picture: **Pin, Photo, Rec, Off**. Anywhere in the window,
  moving the mouse shows the **settings bar** at the top (it hides again after a few seconds):
  cameras live, **Layout** (Auto grid, 1 large with the others in the corner, 1 / 2 / 3 columns,
  one row), **Spacing** (Tight, Normal, Wide), **Photo all**, **Record all**, **Waiting**,
  **Set up cameras…**.
- Photos and recordings go to `GCS_Project/camera_captures/swarm/`, named after the camera and
  the time.
- **Closing the window stops every stream** (the radio bandwidth is given back, recordings are
  saved); opening it starts them again. Cameras, layout and spacing are remembered
  (`GCS_Project/swarm_cameras.json`).
- Every MT11 needs **its own IP** on the network: all of them come as `192.168.144.25`.
- A camera that is off, or switched on but not streaming yet, is given up after about 2 s and
  shows the reason under **Waiting** (e.g. "192.168.1.21:8554 accepts the connection but does not
  answer"); it does not hold up the other cameras, and the window stays responsive.

## Try it on your PC with simulated drones

A step-by-step guide with screenshots of the whole flight (connect, readiness, plan, upload,
fly, land): [Swarm flight, step by step](swarm-flight-guide.md).


No drones needed. On Windows, double-click **`SWARM_SITL.bat`** in the repository
folder, or run from a command prompt there:

```bash
python tools/run_swarm_sitl.py
```

It starts **3 simulated ArduCopter drones** (system IDs 1–3, take-off spots 15 m
apart at Taxila) and joins them onto **one UDP port, 14550**, the way your
ESP32-S3 would. The first time, if Mission Planner hasn't already downloaded the
simulator, it offers to download it from firmware.ardupilot.org (about 15 MB on
Windows). Windows may ask to let `ArduCopter.exe` through the firewall: allow it.

Then start the GCS (`HIT_GCS.bat`), open the **Swarm** tab, choose
**UDP listen**, port **14550**, and press **Add link**. The three drones appear
within about 20 s. The first Arm may be refused ("Need Position Estimate") until
GPS settles; wait about 30 s and press Arm again.

| Option | Effect |
| --- | --- |
| `--drones 5` | 1–10 drones |
| `--link separate` | One TCP port per drone (5762, 5772, 5782 …): add one TCP link each |
| `--mirror 14551` | Also feed the same drones to Mission Planner (UDP 14551) |
| `--home 33.6844,73.0479,500,0` | Another location (lat, lon, altitude, heading) |
| `--keep` | Keep parameters from the last run (default: fresh each run) |
| `--speedup 2` | Run the simulation faster |

Press **Ctrl+C** in the simulator window to stop all drones. Don't connect the
GCS header to the same UDP port as the Swarm window.

## Planning missions for the drones

Plan each drone's mission on the **Plan** screen: see
[Swarm missions](mission-planning.md#swarm-missions-one-mission-per-drone). Then
**Guided → Arm → Auto** here. **Auto** starts the mission of a drone that is armed on the
ground, takeoff included, without the throttle being raised.

## Two drones on the same system ID

Every drone must have its own `MAV_SYSID` (1, 2, 3 …; `SYSID_THISMAV` before ArduPilot 4.7). Two drones left on
the default ID 1 on one link (for example one ESP32 ground station) look like **one** drone, and a command to
that ID reaches **both** - seen on real hardware, where one Arm armed two drones.

The Swarm window catches this within a few seconds and marks the card **ID CONFLICT**, with a log line
*"TWO flight controllers are sending as system ID 1 …"*; commands to that ID are then refused. It looks for
heartbeats at twice the normal rate, two different uptime clocks under one ID, packet numbers repeated with
different contents, and a packet counter that keeps jumping backwards. The packet-counter checks only compare
packets sent within half a second of each other, so a slow, lossy radio such as LoRa (which drops most packets
and delivers the rest in bursts) does not trigger them. Exact repeats from a duplicating radio and single
garbled heartbeats are ignored. Over LoRa a real duplicate can take a minute or two to be caught.

Every link is recorded from the moment it opens: `swarm_<date>_<time>_link<n>_<port>.tlog` in the flight-log
folder (`~/gcs_flight_logs`). Mission Planner and MAVExplorer open it. Send it with any report of a link problem.

### Renumber the drones with Set ID

The Swarm window can renumber a drone over the radio, one drone at a time:

1. Power **only one** of the drones that share the ID. Every powered drone with that ID would take the new
   one, so the others must be off.
2. Remove the link (✕ on its chip) and add it again. This clears the ID CONFLICT. The card should be
   **LIVE**, with no warning.
3. Tick that drone's card, and press **Set ID** in **SWARM READINESS**. Accept the suggested free ID, or
   type another (1-250).
4. The card changes to the new number:
   - on ArduPilot 4.7 and newer, at once;
   - on older firmware the drone reboots and comes back in about 15 s.
   The ID is saved on the drone.
5. Power the next drone and repeat. Once every drone has its own ID, they can all be powered together.

Set ID is refused while the card shows ID CONFLICT, while the drone is armed, and for an ID that another
drone already uses. You can also set `MAV_SYSID` by hand: connect each drone on its own (USB is easiest),
set it on the Parameter screen or in Mission Planner, and reboot it.

## How the separation and battery alarms decide

**Height gap.** Drones whose take-off points are within 50 m of each other are compared by their **height
above take-off** (barometer, accurate to well under a metre). Each drone's sea-level height starts from its
own GPS, which can be 5-10 m off: on the first real three-drone flight the drones were 5 m apart in height,
but their sea-level heights said 0.2-0.6 m, and every pair alarmed. Drones launched more than 50 m apart may
stand on different ground, so they are compared by sea-level height. The alarm says which it used: "4 m apart,
5.0 m in height (above take-off)". Launch spots within 50 m are assumed to be at about the same ground height:
on a slope, allow for the difference.

**Take-off spacing.** When all drones take off at once, they pass through the same heights at the same time.
For those seconds only the horizontal gap protects them, so place them **at least 15 m apart** (the 10 m limit
plus GPS error), or take off one drone at a time.

**Battery.** The % on the card is ArduPilot's estimate from the current drawn since power-up: it assumes the
pack started full and that `BATT_CAPACITY` is right, so it can show 90 % on a tired pack. The voltage is
measured. The per-cell alarm uses the voltage averaged over a few seconds, so a short sag on a punch-out does
not trip it.

**Battery fail-safe on the drone.** The alarm above only warns you; the drone acts by itself only if its own
battery fail-safe is set. ArduPilot's default is **off** (`BATT_FS_LOW_ACT = 0`), and its default low voltage,
10.5 V, is a 3S value that never triggers on a 6S pack. On the first three-drone flight all three drones had it
off.

- **Check** reads the battery fail-safe of each drone. If it is off, or set for a different pack, the note
  under the table says *"Press Apply fail-safe: battery fail-safe is off (details in the log)"*, and the event log
  names each drone and what Apply fail-safe will set.
- **Apply fail-safe** then sets, from each drone's cell count:

  | Parameter | 6S example | Meaning |
  | --- | --- | --- |
  | `BATT_LOW_VOLT` | 21.0 V | 3.5 V per cell |
  | `BATT_FS_LOW_ACT` | 2 | at the low limit: RTL, at the drone's staggered RTL height |
  | `BATT_CRT_VOLT` | 19.8 V | 3.3 V per cell |
  | `BATT_FS_CRT_ACT` | 1 | at the critical limit: land where it is |

  - ArduPilot acts after 10 s below a limit (`BATT_LOW_TIMER`), so a short sag on a climb does not trigger it.
  - Limits you set yourself are kept if they fit the pack (3.0-3.9 V per cell), and so is a low limit by
    mAh (`BATT_LOW_MAH`).
  - The voltage is written before its action, so the action never runs against an old, wrong voltage.
  - A drone whose battery is not measured (flight battery not connected) is skipped and named in the note.
  - The confirmation dialog stays short; the event log lists the limits per drone, and warns about any pack
    already below its low limit.
- Once it is set, the note reads *"All drones ready for swarm flight."* Set `BATT_CAPACITY` to your pack's mAh as
  well, so the % on the cards means something.

## Flight logs are saved by themselves

From the moment the first drone arms, the Swarm window saves two files in the same folder as the main screen's
flight logs (`gcs_flight_logs` in your user folder, e.g. `C:\Users\<you>\gcs_flight_logs`):

| File | Contents |
| --- | --- |
| `swarm_<date>_<time>_events.log` | the whole event log of the session, including everything before the arm (checks, fail-safe, warnings) |
| `swarm_<date>_<time>_telemetry.csv` | once a second, for every drone: link, mode, armed, position, heights, speeds, battery (V, %, per cell), GPS, EKF, throttle |

There is nothing to press. The files close one minute after the last drone disarms, and the log says
*"Flight log saved: …"*. The next arm starts new files. Any problem the GCS notices (warnings, alarms, a drone
restarting, a battery fail-safe that is off) goes into the event log, so it is in the saved file too.

## When a drone restarts by itself

A flight controller that reboots keeps its ID, so its card used to carry on as if nothing happened. The
Swarm window now notices: the drone's uptime starts again from zero. The log then says *"Drone 2: its flight
controller RESTARTED after running 82 s. This GCS did not ask for it."* If it was armed, or it restarts twice
within 5 minutes, this becomes an alarm. The GCS also asks it for telemetry again, because a restart forgets
the rates the GCS set.

If nobody switched it off and on, look for the cause before flying:

- **Power:** a weak or loose battery lead, power module or BEC (a brown-out).
- **Anything powered from the flight controller:** an ESP32 on a TELEM port's 5 V pin can pull the supply
  down when it transmits. Power it from the BEC, with a common ground. A radio fed from the flight
  controller's 5 V is a known cause of brown-outs on the ArduPilot forum.
- **A software fault:** after a watchdog reset the drone reports **WDG** or **Internal errors**. The
  Swarm window shows that as an error. Download the onboard log and crash_dump.bin, as described on the
  ArduPilot page *Independent Watchdog and Crash Dump*. Setting `LOG_DISARMED = 1` while testing on the
  bench records the moments before a reset.

## ESP32 (DroneBridge, ESP-NOW) on the flight controller

These are the settings from the ArduPilot and DroneBridge documentation for an ESP32 on TELEM2:

| Parameter | Value | Why |
| --- | --- | --- |
| `SERIAL2_PROTOCOL` | 2 | MAVLink 2 |
| `SERIAL2_BAUD` | 115 | 115200 baud, the same as the ESP32's UART setting |
| `BRD_SER2_RTSCTS` | 0 | no flow control, unless RTS/CTS are wired |
| `MAV_SYSID` | 1, 2, 3 … | one per drone (Set ID above) |

Use `SERIAL1_…` and `BRD_SER1_RTSCTS` instead for TELEM1. Give every air ESP32 and the ground ESP32 the
same channel and password. ESP-NOW carries about 250 kbit/s, and that is shared by all the drones.

**Power each ESP32 from its own 5 V BEC, not from the flight controller.** On the real bench, two of three
drones whose ESP32 was fed from the flight controller's TELEM 5 V pin kept restarting or going silent (see
[Current issues](../current-issues.md)). Wire it like this:
- 5 V from the BEC into the ESP32's **5V / VIN** pin (never 3V3);
- GND common to the BEC, ESP32 and flight controller;
- only TX→RX and RX→TX to the flight controller.

You can also set the system IDs in Mission Planner (Full Parameter List → `MAV_SYSID`). Do it with only that
drone powered, or over USB.

## When a drone shows LOST

* **Card says *FC silent … its radio heard*** (and the alarm says *its radio is still heard*): the radio link is
  working - the drone's radio (ESP32 bridge, telemetry radio) still answers - but the flight controller is not
  reaching it. Check the FC-radio wiring, the baud rate on both sides, and the FC's power (a brown-out when the
  motors arm is common on the bench). This is not caused by Apply fail-safe, which only writes fail-safe settings.
* **Card says *heartbeat … ago*** with nothing heard: the whole radio link is gone (range, power to the radio).
  The drone's own GCS fail-safe brings it home.
* A **device using system ID 254** (the GCS's own ID) is reported in the log: ArduPilot counts its heartbeats as
  the GCS. Give that device another ID if its firmware allows.

Serial links time out a write after 1 s, so a radio that stops reading cannot freeze the GCS; the command is
reported as failed.

## Reading command results in the event log

| Log line | Meaning |
| --- | --- |
| `Drone 2: Auto accepted` | The drone replied that it obeyed. |
| `… accepted (sent twice: first reply lost)` | The first try got no reply over the radio; the GCS sent it again and the drone confirmed. |
| `… done - reply lost on the radio, the drone's state confirms it` | No reply came back at all, but the drone's own telemetry shows the command took effect (the new mode, armed state, or climbing after Takeoff). Nothing to do. |
| `… refused by the drone (FAILED): Arm: Need Position Estimate` | The drone got the command and said no. The text after the colon is the drone's own reason. Fix that (here: wait for GPS / EKF) and send again. |
| `… FAILED - no reply after 2 attempts, and the drone's state shows it did not happen` | The command did not reach the drone, usually because the link is weak or out of range. Check the drone's card and link, then send again. |

Mode changes, Arm and Disarm are sent a second time automatically when no reply
comes; they are safe to receive twice. Takeoff is not sent twice, because a
drone that is already climbing would refuse it; it is confirmed by the drone
climbing instead.

## Tested

[`tools/swarm_check.py`](../../tools/swarm_check.py) runs three ArduCopter 4.7
SITL drones. Two share one UDP link through a relay that behaves like a Wi-Fi
or mesh radio, and one is on its own TCP link. The test checks:

- joining and telemetry;
- readiness and the fixes;
- arming, then takeoff to 20 / 25 / 30 m, each drone to its own height;
- separation alarms;
- Hold on one drone only;
- link loss (the drones' own fail-safe brings them home);
- RTL ALL (each lands at its own home);
- a duplicate system ID.

[`tools/swarm_mission_flight.py`](../../tools/swarm_mission_flight.py) flies two
drones through their own missions at once over one emulated **ESP-NOW** link
(one ground ESP32 on a serial port, 250-byte packets, 2 % loss), including Hold
on one drone, one drone flying out of range, and RTL ALL. See
[Swarm flight over ESP-NOW](../development/swarm-esp-now-flight.md).

[`tools/swarm_plan_check.py`](../../tools/swarm_plan_check.py) plans three drones on the Plan
screen (map clicks, Copy route, a deliberate crossing, Check spacing, Fix with height layers),
uploads all three over a lossy shared link, reads each mission back on a separate link, and
flies them at once on 20 / 25 / 30 m.

[`tools/swarm_esp32_sim.py`](../../tools/swarm_esp32_sim.py) simulates the ESP32 demo kit with
three drones: an ESP32-S3 at the ground and an ESP32 DevKit per drone, with packet loss
growing with distance. It covers geofenced missions and a range probe to the edge of the
link. See [Swarm on ESP32 radios](../development/swarm-esp32-simulation.md).
