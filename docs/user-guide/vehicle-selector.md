# Vehicle selector (VTOL / Copter)

[← Documentation home](../Home.md) · [User guide](../Home.md#user-guide)

The GCS has two flight interfaces: the **VTOL** interface (QuadPlane / ArduPlane)
and the **Copter / Drone** interface (ArduCopter multirotors). The selector at the
top of the window, left of the connection fields, shows which interface is on
screen and switches between them:

```
Vehicle  [ VTOL | Copter / Drone ]
         [AUTO]  ● Copter detected
```

- The **filled half** of the pair is the interface on screen.
- **AUTO** is lit while the interface follows the connected vehicle.
- The line beside AUTO says what the flight controller is (from its MAVLink
  heartbeat) and whether that matches what you are looking at.

Switching takes effect immediately. It does not restart the app, drop the link or
touch the camera. **Selecting an interface only changes what the GCS displays. It
never writes a parameter or sends a command to the flight controller.**

---

## What each interface shows

| | VTOL | Copter / Drone |
| --- | --- | --- |
| Actions pane | Takeoff, QLand, QRTL | Takeoff, Land, RTL, Brake |
| Flight-modes pane | QStabilize, QHover, QLoiter, Manual, Guided, Cruise, Auto | Stabilize, AltHold, Loiter, PosHold, Guided, Auto, Smart RTL |
| Top telemetry strip | GS, AS, To WP, To Home, Battery, Volts, Current | GS, VS (climb rate), Throttle, To WP, To Home, Battery, Volts, Current |
| Horizon, speed tape | airspeed (`AS`) + VTOL state | vertical speed (`VS`), no VTOL state |
| Mode numbers | ArduPlane | ArduCopter |

Plane and Copter firmware use different numbers for their modes (Plane 20 is
QLAND, Copter 20 is GUIDED_NOGPS). Each interface sends its own firmware's numbers
and nothing else.

The aircraft icon on both maps shows the **connected** vehicle once one is
identified, even while you preview the other interface. With nothing connected, it
follows the interface on screen.

The copter's propellers spin on the map while it flies: from take-off (armed and
leaving the ground) until it has landed. On the ground, armed or not, they are still.
The VTOL icon does not animate.

---

## Automatic and manual selection

**Automatic (AUTO lit).** The default. When a flight controller connects, the GCS
reads its type from the heartbeat and opens the matching interface:

| Heartbeat `MAV_TYPE` | Interface |
| --- | --- |
| Fixed wing (ArduPlane, including a QuadPlane), VTOL types | VTOL |
| Quad, hexa, octo, tri, coaxial, heli, deca, dodeca, generic multirotor | Copter |
| Anything else (rover, boat, sub...) | none. See "Unsupported vehicles" below |

**Manual.** Click **VTOL** or **Copter / Drone** and AUTO goes dark. The GCS keeps
your choice:

- while the same vehicle stays connected, including when the link drops and
  re-connects to that same aircraft (same system ID and type);
- until a **different** vehicle connects, or you connect after choosing with
  nothing connected. Either one returns the selector to automatic, and the GCS
  opens the new vehicle's interface.

Press **AUTO** to go back to automatic selection at any time.

---

## Preview: interface does not match the vehicle

If you pick the interface that does not match the connected vehicle, for example
**Copter** while a VTOL is connected, that interface becomes a **preview**:

- the selector's filled half turns **amber** and the line beside AUTO reads e.g.
  `⚠ VTOL detected - Copter preview`;
- an amber **PREVIEW ONLY** banner appears across the top of the map;
- every flight control in the preview (Takeoff, the action buttons and the mode
  buttons) is **disabled**, and so is **Arm**;
- right-click **Go to this position** is refused.

**Disarm is never locked.** If the vehicle is armed, the Disarm button stays usable
in every state.

The lock is enforced twice. The GUI disables the controls and refuses the command.
Then the MAVLink worker checks each mode, takeoff, go-to and arm command against the
vehicle it is connected to at the moment of sending. A command built for the wrong
airframe is refused there and reported in the status bar and log. It never goes out
on the link.

To fly, select the matching interface or press **AUTO**.

### Companion computers and other devices on the link

A drone's link often carries more than the flight controller, such as a
companion computer, a gimbal, a camera or a smart telemetry unit. Each sends
its own heartbeat. The GCS takes the vehicle type and flight mode only from
the flight controller. Each other device is noted once in the log, for
example:

    Also on the vehicle link: ONBOARD_CONTROLLER (system 1, component 191) -
    not the flight controller; ignored for vehicle type and mode

If **only** such devices answer, Connect fails with "No flight controller
heartbeat … only ONBOARD_CONTROLLER (…)". Check the flight controller is
powered and wired to that link.

### Unsupported vehicles

A vehicle that is neither a VTOL nor a Copter (a rover, say) shows as
`⚠ <type>: not supported`. Both interfaces are previews and no flight command or
Arm can be sent from either.

---

## Related

- **Settings → Fail Safe** holds ArduPlane (QuadPlane) parameters. *Write to Vehicle*
  is refused unless the connected vehicle is a VTOL, because the same parameter
  names mean different things, or do not exist, on a copter.
- The Plan screen is shared by both interfaces. Plan with commands your airframe
  supports (`VTOL_TAKEOFF` / `VTOL_LAND` are QuadPlane-only).
- Automated check: `tools/vehicle_selector_check.py` drives the real window against
  a fake flight controller of each type (see the script's docstring).
