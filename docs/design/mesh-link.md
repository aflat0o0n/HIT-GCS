# Mesh link for multi-drone flight

[← Documentation home](../Home.md) · [Swarm control design](swarm-flow.md)

> **Design proposal, not built yet.** How one shared radio network carries several
> drones to the HIT GCS. GitHub renders the diagrams below.

## 1. Three ways to link several drones

What changes between them is who can talk to whom. With a radio per drone, each drone has a private line to the GCS. A multipoint link is a star: every drone talks only to the base radio. A true mesh lets every radio forward traffic for the others, so a drone out of the base's range still gets through by hopping via a neighbour.

```mermaid
flowchart LR
  subgraph A["A. Radio per drone"]
    direction TB
    GA["GCS<br/>3 radios, 3 COM ports"]
    A1["Drone 1"]
    A2["Drone 2"]
    A3["Drone 3"]
    GA --- A1
    GA --- A2
    GA --- A3
  end
  subgraph B["B. Multipoint star"]
    direction TB
    GB["GCS<br/>1 base radio"]
    B1["Drone 1"]
    B2["Drone 2"]
    B3["Drone 3"]
    GB --- B1
    GB --- B2
    GB --- B3
  end
  subgraph C["C. True mesh"]
    direction TB
    GC["GCS<br/>1 mesh radio"]
    C1["Drone 1"]
    C2["Drone 2"]
    C3["Drone 3<br/>out of GCS range"]
    GC --- C1
    GC --- C2
    C1 --- C2
    C2 -- "relays for 3" --- C3
  end
  A ~~~ B ~~~ C
```

*A gives each drone its own channel but needs a radio per drone at the ground station. B shares one channel through the base. C adds drone-to-drone links, which carry relayed traffic and, later, formation data between drones.*

## 2. What sits on each drone and at the GCS

The flight controller doesn't know a mesh exists. It talks MAVLink out of one serial port, as it does today. The radio carries the bytes, and every drone's messages arrive mixed together on one connection at the GCS.

```mermaid
flowchart TB
  subgraph D2["Drone 2"]
    direction LR
    FC2["Flight controller<br/>SYSID 2"] -- "MAVLink, serial TELEM1" --> R2["Mesh radio"]
    CC2["Companion computer<br/>optional"] -. "MAVLink" .- FC2
  end
  subgraph D3["Drone 3"]
    direction LR
    FC3["Flight controller<br/>SYSID 3"] -- "MAVLink, serial TELEM1" --> R3["Mesh radio"]
  end
  R2 -. "radio" .- RG
  R3 -. "radio" .- RG
  subgraph G["Ground"]
    direction LR
    RG["Mesh radio<br/>base / gateway"] -- "USB serial COMx<br/>or Ethernet UDP 14550" --> GCS["HIT GCS<br/>ONE connection"]
    GCS --> REG["Sort by SYSID<br/>Drone 2 / Drone 3 state"]
  end
```

*One GCS connection carries every drone. The system ID inside each MAVLink message, not the radio, says which drone it came from. That is why every drone must have a unique MAV_SYSID (SYSID_THISMAV before ArduPilot 4.7).*

## 3. A command's journey: Arm drone 2

On a shared link every radio hears every packet. Only the drone whose system ID matches acts on it. The GCS always names one target drone and never sends a flight command to everyone (target 0).

```mermaid
sequenceDiagram
  participant Op as Operator
  participant G as HIT GCS
  participant M as Mesh network
  participant F1 as FC SYSID 1
  participant F2 as FC SYSID 2
  F1->>M: HEARTBEAT from 1, 1 per s
  F2->>M: HEARTBEAT from 2, 1 per s
  M->>G: both, mixed on one link
  Note over G: registry: drone 1, drone 2
  Op->>G: Arm drone 2, confirm
  G->>M: COMMAND_LONG ARM, target_system 2
  M->>F1: delivered
  Note over F1: not my SYSID, ignored
  M->>F2: delivered
  F2->>F2: arms
  F2->>M: COMMAND_ACK accepted
  M->>G: ACK from 2
  G->>Op: Drone 2 armed
```

*Addressing works by system ID. A radio relaying for a neighbour just forwards the bytes, and only the flight controller with the matching SYSID acts on the command.*

## 4. When a drone drops out of the mesh

On a true mesh, a drone that loses direct contact first tries to reach the GCS through a neighbour. If no route is left, its own fail-safe takes over, and the rest of the fleet carries on.

```mermaid
flowchart TD
  A["Drone 3 loses direct contact with the GCS radio"] --> B{"Can a neighbour drone<br/>still hear it?"}
  B -- "yes, true mesh" --> C["Traffic re-routes through the neighbour<br/>more hops, more delay, link stays up"]
  B -- "no, or star link" --> D["GCS hears nothing from drone 3"]
  D --> E["After 5 s: GCS marks LINK LOST<br/>commands to drone 3 blocked"]
  D --> F["Drone 3 stops hearing GCS heartbeat"]
  F --> G["Its own GCS fail-safe: RTL<br/>at its own staggered altitude"]
  E --> H["Other drones unaffected<br/>operator decides: continue or RTL all"]
```

*Per-drone fail-safes are what make a shared link safe. Each drone must have its GCS-loss fail-safe set, with a different RTL altitude, before a swarm flight.*

## 5. Bandwidth: how many drones fit

Rough planning figures. Measure on your radios before relying on them.

| Telemetry | Per drone | Link | Fits |
| --- | --- | --- | --- |
| Default telemetry rates | about 2–3 KB/s per drone | telemetry radio, 64 kbit/s air rate | about 2 drones, with room for commands |
| Trimmed rates: position 5 Hz, attitude 10 Hz, the rest 1–2 Hz | about 1 KB/s per drone | the same radio | about 5–6 drones |
| Default rates | about 2–3 KB/s per drone | IP mesh radio, several Mbit/s | dozens of drones, plus video if needed |

## 6. Setting it up

1. Every flight controller: unique `MAV_SYSID` (1, 2, 3 …; `SYSID_THISMAV` before ArduPilot 4.7), MAVLink2 on the radio port.
2. Every radio on the same network and channel (net ID / mesh ID / key), each with its own node ID.
3. Telemetry rates trimmed on each drone (`SRx_*` parameters) to fit the link budget.
4. GCS-loss fail-safe on every drone, with staggered RTL altitudes.
5. HIT GCS: one connection, Serial COM for a USB base radio or UDP for an Ethernet mesh radio. The GCS sorts the drones by SYSID.

## 7. Which radio for which job

| Situation | Suggested link |
| --- | --- |
| Up to about 4 drones, all near the GCS | Multipoint telemetry radio (for example RFD900x multipoint firmware). Cheap and simple, but a star, not a relay mesh. |
| More drones, longer range, or formation flight | IP mesh radio (for example Doodle Labs Mesh Rider, Silvus, Microhard). True relaying, much more bandwidth, carries drone-to-drone data. |
| Onboard formation (logic on companion computers) | IP mesh is required. Each companion gets its neighbours' positions directly over the mesh, without a round trip through the GCS. |
