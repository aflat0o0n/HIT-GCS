# Swarm control: how it will work

[← Documentation home](../Home.md) · [Mesh link design](mesh-link.md)

> **Design proposal, not built yet.** Flowcharts for flying several drones
> from one HIT GCS. GitHub renders the diagrams below. The decisions
> at the end fix which parts get built first.

## 1. A swarm mission, start to finish

What the operator does, in order. Every step that touches the aircraft runs per drone and reports per drone.

```mermaid
flowchart TD
  A["Power on drones<br/>each with a unique SYSID 1, 2, 3 ..."] --> B["Connect links<br/>one radio per drone, or one shared mesh link"]
  B --> C["Fleet check<br/>every drone listed, IDs unique, type detected"]
  C --> D{"All expected drones<br/>present and healthy?"}
  D -- "no" --> D1["Fix: power, radio, SYSID clash<br/>or continue without that drone"]
  D1 --> C
  D -- "yes" --> E["Plan<br/>one mission per drone, or split one survey area"]
  E --> F["Write missions<br/>read back from each drone to verify"]
  F --> G["Pre-flight per drone<br/>GPS, EKF, battery, fail-safes set"]
  G --> H["Arm selected drones"]
  H --> I["Takeoff, staggered altitudes<br/>e.g. 20 / 25 / 30 m"]
  I --> J{"How do they fly?"}
  J -- "independent" --> K["AUTO: each flies its own mission"]
  J -- "together" --> L["Formation: leader + followers"]
  K --> M["RTL all, staggered altitudes<br/>land one by one"]
  L --> M
  M --> N["Disarm, logs saved per drone"]
```

*The operator's path through a multi-drone sortie. The fleet check and the per-drone pre-flight gate come before anything is armed.*

## 2. How the parts connect

Both radio set-ups feed the same pipeline. Messages are sorted by system ID into one state per drone, and commands go back out on the link that drone came in on.

```mermaid
flowchart TB
  subgraph AIR["Drones"]
    direction LR
    D1["Drone 1<br/>SYSID 1 Copter"]
    D2["Drone 2<br/>SYSID 2 Copter"]
    D3["Drone 3<br/>SYSID 3 VTOL"]
  end
  subgraph RADIO["Links"]
    direction LR
    L1["A: own radio<br/>COM3"]
    L2["B: shared mesh link<br/>UDP 14550"]
  end
  D1 -- "MAVLink" --> L1
  D2 -- "MAVLink" --> L2
  D3 -- "MAVLink" --> L2
  subgraph GCS["HIT GCS"]
    LM["Link manager<br/>one reader per link"]
    REG["Vehicle registry<br/>keyed by SYSID"]
    V["Per-drone state<br/>telemetry, mode, mission,<br/>VTOL/Copter lock, command queue"]
    SAFE["Safety supervisor"]
    UI["Fleet panel, map,<br/>HUD of the active drone"]
  end
  L1 --> LM
  L2 --> LM
  LM -- "messages sorted by SYSID" --> REG
  REG --> V
  V -- "state" --> UI
  V -- "positions, battery, link" --> SAFE
  SAFE -- "alarms" --> UI
  UI -- "operator commands" --> V
  V -- "out on that drone's own link" --> LM
```

*Topology A (a radio per drone) and B (a shared link) both end in the vehicle registry. Everything after the registry is per drone.*

## 3. A drone joins the fleet

Every incoming message goes through this. It reuses the rule from the companion-computer fix: only a flight controller's heartbeat can create or update a drone.

```mermaid
flowchart TD
  A["Message arrives on a link"] --> B{"HEARTBEAT?"}
  B -- "no" --> R{"Its SYSID registered?"}
  R -- "yes" --> S["Update that drone's telemetry"]
  R -- "no" --> X["Hold until that drone's heartbeat"]
  B -- "yes" --> C{"From a flight controller?<br/>not companion, gimbal or GCS"}
  C -- "no" --> N["Log once: also on link<br/>ignore for vehicle state"]
  C -- "yes" --> D{"SYSID already in fleet?"}
  D -- "no" --> G["Register new drone<br/>detect VTOL or Copter, give it a colour,<br/>add row and map marker"]
  G --> H["Request its telemetry streams"]
  D -- "yes" --> E{"Same airframe type<br/>and same link?"}
  E -- "yes" --> F["Refresh: mode, armed, last seen"]
  E -- "no" --> W["Alarm: duplicate SYSID<br/>commands to it blocked until resolved"]
```

*Registration by heartbeat. Companion computers and gimbals are noted but never become fleet members, and a SYSID clash is flagged instead of merging two aircraft.*

## 4. One command, several drones

Arm, Takeoff, a mode, RTL or Land sent to a selection. Each drone is checked on its own, and the operator sees who will and won't receive it before anything is sent.

```mermaid
flowchart TD
  A["Operator ticks drones in the fleet panel"] --> B["Chooses a command<br/>Arm, Takeoff, mode, RTL, Land"]
  B --> C["Check each selected drone"]
  C --> D{"Link alive?"}
  D -- "no" --> Z1["Excluded: no link"]
  D -- "yes" --> E{"Command fits its airframe?<br/>VTOL / Copter lock"}
  E -- "no" --> Z2["Excluded: wrong airframe"]
  E -- "yes" --> F{"Pre-arm or pre-takeoff<br/>checks pass?"}
  F -- "no" --> Z3["Flagged with the failing check"]
  F -- "yes" --> G["Ready"]
  G --> H["One confirmation dialog<br/>ready drones + excluded drones and why"]
  Z1 --> H
  Z2 --> H
  Z3 --> H
  H -- "Cancel" --> Q["Nothing sent"]
  H -- "Confirm" --> I["Per-drone values<br/>staggered altitudes, own mode numbers"]
  I --> J["Send to each ready drone on its own link"]
  J --> K["Wait for each drone's ACK"]
  K --> L["Result per drone<br/>accepted / rejected / no reply"]
```

*A group command never goes to a subset silently. Exclusions are listed with reasons in the one confirmation, and every drone's acknowledgement is reported back.*

## 5. Splitting one survey area

One polygon, N drones, N missions. Each drone gets its own strip and its own altitude layer, and every mission is verified by reading it back.

```mermaid
flowchart TD
  A["Draw one survey area"] --> B["Pick N drones"]
  B --> C["Split into N strips<br/>equal area, along the long axis"]
  C --> D["Build one lawnmower mission per strip<br/>each drone on its own altitude layer"]
  D --> E["Preview on the map<br/>one colour per drone"]
  E --> F["Write each mission<br/>read back and compare"]
  F --> G["Takeoff all, staggered<br/>then Auto all"]
```

*Area split. Lanes are flown in parallel and the altitude layers keep the drones apart where lanes meet at the edges.*

## 6. Formation flight loop

> **Built (2026-12-10) differently from the loop below:** the followers fly in ArduCopter's own
> FOLLOW mode, so the loop runs on each flight controller, not in the GCS. The GCS writes the
> `FOLL_*` parameters, relays the leader's position (the DDLmesh may also pass it drone to drone),
> watches each follower's distance from its slot, and stops the formation (followers BRAKE) when the
> leader is lost or a separation alarm involves it. See `GCS/swarm_formation.py` and the user guide.


The GCS-centralised version: the GCS recomputes every follower's target several times a second from the leader's position. (The onboard alternative runs the same loop on each drone's companion computer.)

```mermaid
flowchart TD
  A["Start formation<br/>leader, followers, shape: line, V or grid"] --> B["Every 200 to 500 ms"]
  B --> C["Read leader position and heading"]
  C --> D["Each follower's target =<br/>leader + offset rotated to heading"]
  D --> E{"Follower link alive?"}
  E -- "no" --> H1["That follower holds;<br/>its fail-safe brings it home"]
  E -- "yes" --> F{"Target keeps separation<br/>from every other drone?"}
  F -- "no" --> H2["Hold position, alarm the operator"]
  F -- "yes" --> G["Send GUIDED position target"]
  G --> B
  H1 --> B
  H2 --> B
  S["Operator: Stop formation"] --> T["All followers Brake or Loiter in place"]
```

*Each cycle a follower either gets a safe target or holds. A lost link or a separation conflict stops that follower and never pushes it on.*

## 7. Safety supervisor (always running)

Runs every second for the whole fleet, whatever else is happening. RTL all and Land all are the swarm equivalent of Disarm: always available, never locked.

```mermaid
flowchart TD
  A["Every 1 s"] --> B{"Any two drones closer than<br/>10 m apart and 5 m in height?"}
  B -- "yes" --> W1["Alarm, highlight both on map<br/>stop formation for both"]
  A --> C{"A drone's link silent over 5 s?"}
  C -- "yes" --> W2["Mark LINK LOST<br/>its own fail-safe flies it home"]
  A --> D{"A drone's battery below limit?"}
  D -- "yes" --> W3["Warn, offer RTL for that drone"]
  E["RTL ALL / LAND ALL"] --> F["Always enabled<br/>staggered return altitudes, land one by one"]
```

*The watchdog checks separation between every pair of drones, plus link and battery for each drone. Alarms reach the operator; aircraft-side fail-safes still act on their own.*

> **Built (2026-12-11): keeping the drones apart.** On top of the alarm, four layers (rules in
> `GCS/swarm_spacing.py`, engine `takeoff_staged` / `spread_out` / `spacing_tick` / `traffic_tick`):
> staged take-off when drones stand closer than 8 m (highest first); spread out into a line / grid;
> **keep distance**: about 2.5 times a second, every airborne pair inside the limits now or within
> 6 s gets ONE drone to give way. Landing / returning / avoiding / pilot-flown / formation drones are
> never moved. A mission drone waits (Brake) and resumes, or moves aside if the other is flying at
> it. A holding drone moves out of the way. Same priority: the higher ID gives way. Plus ArduPilot's
> own AVD on each drone, fed ADS-B traffic by the GCS only where it can never reach the drone it
> describes, and not near the ground or landing at home.

```mermaid
flowchart TD
  A["Two airborne drones inside 10 m / 3 m<br/>now or within 6 s"] --> B{"Either may be commanded?<br/>(not RTL / LAND / AVOID / pilot / formation)"}
  B -- "no" --> W["Warn: watch them"]
  B -- "yes" --> C{"Lower priority gives way<br/>holding < mission; tie: higher ID"}
  C --> D{"Giving way: mission drone?"}
  D -- "yes, and stopping clears it" --> E["BRAKE, resume AUTO when clear 3 s"]
  D -- "no / the other is flying at it" --> F["GUIDED: move aside to the spacing<br/>(sideways out of a moving drone's track)"]
  F --> G["Mission drone: resume AUTO when clear 3 s"]
```

## 8. Build order

| Phase | What it delivers |
| --- | --- |
| 1. Fleet | Several drones connected, all on the map, fleet panel, pick the active drone and fly it with today's controls. |
| 2. Group commands | Select drones; Arm, Takeoff (staggered), RTL and Land all; a mission per drone; separation alarms. |
| 3. Survey split | One area divided into one mission per drone. |
| 4. Formation | Leader and followers: first GCS-centralised, then optionally onboard on the companion computers. |

## 9. Decisions needed

1. How many drones at most, and copters only or VTOLs and copters mixed?
2. One telemetry radio per drone, or one shared link (mesh, multipoint, Wi-Fi)? Which hardware?
3. Main goal: fleet control (phases 1–2), survey splitting, or formation flight?
4. Do all drones carry a companion computer, and should swarm logic run on them or in the GCS?
