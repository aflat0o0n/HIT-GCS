# Swarm flight, step by step (simulation)

[← Documentation home](../Home.md) · [Swarm user guide](swarm.md) ·
[Mission planning](mission-planning.md#swarm-missions-one-mission-per-drone)

This page covers a whole three-drone swarm flight in simulation:
1. start the simulated drones;
2. connect them in the **Swarm** window and make the swarm ready;
3. plan a mission for each drone on the **Plan** screen and upload them all;
4. fly the missions, then bring every drone home.

Every picture is from a real run of these exact steps on this branch. The
gold boxes mark the controls used in each step.

The same guide, as one offline page, is at
[`reports/swarm-flight-guide.html`](../reports/swarm-flight-guide.html).

## What you need

- **PC:** Windows (or Linux) with Python 3.10 or newer, and the GCS packages:

  ```bash
  python -m pip install PyQt6 PyQt6-WebEngine pymavlink pyserial
  ```

- **Code:** the latest `dev+copter` branch. `tools/run_swarm_sitl.py` and
  `SWARM_SITL.bat` are in it.
- **Copters only:** the Swarm flies copters. A VTOL on a swarm link is shown,
  but it is never commanded. Fly VTOLs from the main screen.

## 1. Start the simulated drones

1. Double-click **`SWARM_SITL.bat`** in the repository folder, or run:

   ```bash
   python tools/run_swarm_sitl.py
   ```

2. The first time, if Mission Planner has not already downloaded the
   simulator, answer **Y** to download it (about 15 MB). If Windows asks to let
   `ArduCopter.exe` through the firewall, allow it.
3. Wait for **"3 drones running, all on ONE link: UDP port 14550"**. Leave the
   window open for the whole flight. Paths will differ on your PC.

```text
  drone 1: starting (system ID 1, TCP 5760-5762)
  drone 2: starting (system ID 2, TCP 5770-5772)
  drone 3: starting (system ID 3, TCP 5780-5782)

================================================================
 3 drones running, all on ONE link: UDP port 14550

 In the HIT GCS:  Swarm tab -> Links: 'UDP listen (Wi-Fi / mesh / forward)'
                  Port 14550 -> Add link
 Do not also connect the GCS header to the same UDP port.
 ...
 Press Ctrl+C here to stop all drones.
================================================================
```

Options: `--drones 5`, `--spacing 20` (metres between take-off spots),
`--mirror 14551` (also feed Mission Planner), `--help` for the rest.

## 2. Start the GCS

1. Double-click **`HIT_GCS.bat`**.
2. **Do not press CONNECT** in the header. The drones connect through the
   Swarm window, and the header must not use the same UDP port.
3. You will use two tabs: **Plan** and **Swarm**.

![Main window, Plan and Swarm tabs](images/swarm-flight-guide/01_main_window.jpg)

## 3. Connect the swarm

1. Click the **Swarm** tab. The Swarm window opens.
2. In **LINKS**, choose **UDP listen (Wi-Fi / mesh / forward)**, port
   **14550**, and press **Add link**.
3. Within about 20 s, three cards appear on the left: **Drone 1, 2, 3**. Each
   is **LIVE**, with a heart that flashes on every heartbeat. The link chip
   shows *3 drones*.
4. Wait until each card's GPS shows a fix and EKF reads **ok**. This takes
   about 30 s.

![Before connecting: link type, port, Add link](images/swarm-flight-guide/02_swarm_empty.jpg)

![Three drones LIVE on one UDP link](images/swarm-flight-guide/03_swarm_connected.jpg)

The fleet cards (left) and the controls (right) run the full height of the
window. The event log sits under the map: drag the line between them to see
more of either.

## 4. Make the swarm ready

1. In **SWARM READINESS**, press **Check**. Fresh drones show three problems:
   - they don't recognise this GCS;
   - the GCS-loss fail-safe is off;
   - they would all return home at the same height.
2. Press **Apply fail-safe** and confirm. From now on, each drone flies home
   by itself if it loses the GCS. Each drone also gets a battery fail-safe:
   it returns home at 3.5 V per cell, and lands at 3.3 V per cell.
3. In **RETURN ALTITUDES**, keep **RTL alt 30 m** and **step 5 m**. Press
   **Write staggered RTL altitudes** and confirm. The drones return at 30 /
   35 / 40 m.
4. Press **Check** again. Every row should read **OK**.

![Check: problems found on fresh drones](images/swarm-flight-guide/04_readiness_before.jpg)

| Apply fail-safe | Write staggered RTL altitudes |
| --- | --- |
| ![Apply fail-safe: confirm](images/swarm-flight-guide/05_dialog_failsafe.png) | ![Write RTL altitudes: confirm](images/swarm-flight-guide/06_dialog_rtl.png) |

![After the fixes: every drone OK](images/swarm-flight-guide/07_readiness_ok.jpg)

## 5. Plan a mission for each drone

1. Click the **Plan** tab. Under the map, the **MISSION FOR** row shows
   **This vehicle** and one chip per drone, in its colour.
2. Click **Drone 1**, then click the map to add its waypoints. Here there are
   four, making a box. New points start at drone 1's height layer, **20 m**.
3. Press **Copy route to others**:
   - drones 2 and 3 get the same box, shifted sideways (15 m, 30 m) and on
     their own heights (25 m, 30 m);
   - click a chip to see or edit that drone's route; the other routes stay on
     the map, faint.
4. Press **Check spacing**. The line under the chips should say
   **Spacing OK**.

You can also plan each drone separately: click its chip, then click the map.
If two routes come too close, **Height layers** puts each mission on its own
height.

![Plan screen: one chip per drone](images/swarm-flight-guide/08_plan_chips.jpg)

![Drone 1: four map clicks, four waypoints at 20 m](images/swarm-flight-guide/09_plan_drone1.jpg)

![Copy route to others: drone 2 selected, drones 1 and 3 faint](images/swarm-flight-guide/10_plan_copied.jpg)

![Check spacing: OK](images/swarm-flight-guide/11_plan_check.jpg)

## 6. Upload all missions

1. Press **Upload all**. The GCS first does two things:
   - it adds a **TAKEOFF** to any mission without one;
   - it checks the spacing again.

   Then it asks you to confirm.
2. Press **Yes**. The missions are written one drone after another. The chips
   show progress, then **✓**.

If routes come too close, the GCS offers **Fix with height layers**. To change
one drone's mission later, edit it and press **Write**: it goes to the selected
drone only.

The TAKEOFF row has no position (latitude and longitude 0), because a copter
climbs where it stands. It stays in the table but is not drawn on the map.

![Upload all: confirm](images/swarm-flight-guide/12_dialog_upload.png)

![All three written: ✓ on every chip](images/swarm-flight-guide/13_plan_uploaded.jpg)

## 7. Take off and fly the missions

1. Go back to the **Swarm** window and make sure all three cards are ticked
   (**All**).
2. Press **Guided**, then **Arm**, and confirm. If Arm is refused with *Need
   Position Estimate*, wait 30 s for GPS and press **Arm** again.
3. Within 10 s of arming, press **Auto** and confirm.
   - Each drone takes off and flies its own mission.
   - An armed drone left on the ground disarms itself after about 10 s.
4. Watch the cards (mode **AUTO**, heights 20 / 25 / 30 m) and the map. The
   Plan screen shows the drones moving over their routes too.

| Arm | Auto |
| --- | --- |
| ![Arm: confirm](images/swarm-flight-guide/14_dialog_arm.png) | ![Auto: confirm](images/swarm-flight-guide/15_dialog_auto.png) |

![Guided, Arm, Auto: all three in AUTO](images/swarm-flight-guide/16_swarm_auto.jpg)

![Flying their missions, each at its own height](images/swarm-flight-guide/17_swarm_flying.jpg)

![Plan screen during the flight](images/swarm-flight-guide/18_plan_flying.jpg)

## 8. Bring them home

1. When the missions are done, press **RTL ALL** and confirm. A drone is done
   when it holds at its last waypoint with ground speed 0.
2. Each drone climbs to its own return height (30 / 35 / 40 m), flies home and
   lands on its own take-off spot. The cards show **disarmed**.
3. Press **Ctrl+C** in the simulator window to stop the drones.

![RTL ALL: confirm](images/swarm-flight-guide/19_dialog_rtl_all.png)

![Returning at their own heights](images/swarm-flight-guide/20_swarm_rtl.jpg)

![Landed and disarmed at their own take-off spots](images/swarm-flight-guide/21_swarm_landed.jpg)

## If something goes wrong

| What you see | What to do |
| --- | --- |
| Two drones are on, but only **one** card appears (or one Arm arms both) | They share a system ID. The card turns **ID CONFLICT** within seconds and commands are blocked. Power only one of them, remove the link and add it again, tick it and press **Set ID** (SWARM READINESS). Repeat for each drone. See [Renumber the drones with Set ID](swarm.md#renumber-the-drones-with-set-id). |
| The log says a drone's flight controller **RESTARTED** | It rebooted by itself (a brown-out, a loose power lead, or a software fault). Don't fly it. Check its power, and power an ESP32 from the BEC rather than the FC's 5 V pin. See [When a drone restarts by itself](swarm.md#when-a-drone-restarts-by-itself). |
| No drones appear in the Swarm window | Check the simulator window says "3 drones running". Don't connect the header (CONNECT) to UDP 14550, and don't add the same port twice: only one program can use it. Allow ArduCopter.exe through the firewall. |
| Arm refused: "Need Position Estimate" | GPS and EKF are still settling. Wait about 30 s after the drones appear, then press Arm again. |
| Armed, but drones disarm before Auto | An armed drone on the ground disarms itself after about 10 s. Press Auto soon after Arm. |
| Upload all says routes are too close | Choose **Fix with height layers**. If the conflict is near the take-off spots, the drones are too close together: start the simulator with `--spacing 20`. |
| A chip shows "offline" or "failed" | The drone's link is lost or the transfer failed. Check its card is LIVE, then press **Write** (that drone) or **Upload all** again. |
| A drone shows **LOST** but the link chip still shows messages per second | The link still carries something - often the radios' own heartbeats (an ESP32 bridge, a telemetry radio). If the drone's card says **FC silent … its radio heard**, the radio link is fine and the flight controller is not reaching its radio: check the FC-radio wiring (TX/RX, ground), the baud rate on both sides (`SERIALx_BAUD` and the bridge's UART), and power to the FC (a brown-out when the motors arm). Then press Check again. |
| The log warns that a device uses **system ID 254, the same as this GCS** | Usually the ground radio (e.g. an ESP32 bridge). ArduPilot counts any heartbeat from its GCS ID as the GCS, so after Apply fail-safe the drone may not notice the GCS itself stopping while that radio is on. If the radio's firmware lets you, give it another system ID. |
| Separation alarm in flight | Two drones came closer than the safety limits. Press **Hold** on one, or **RTL ALL**. Plan routes on separate heights to avoid it. The alarm says which height it compared: "(above take-off)" for drones launched from the same field. |
| Separation alarm right after a group takeoff | The drones climb through the same heights together. Place them at least 15 m apart, or take off one at a time. |
| Battery shows a high % but the volts per cell are low (orange / red) | Trust the voltage: the % is only an estimate. Land, and check `BATT_CAPACITY` and that the packs were fully charged. |

## On real drones, what changes

- **Step 3:** add a **Serial** link on the ESP32-S3's COM port (or your
  radio's) instead of UDP 14550. The drones appear the same way.
- **Before the flight:**
  - give every drone its own system ID (`MAV_SYSID` 1, 2, 3). Use **Set ID**, or Mission
    Planner, with one drone powered at a time;
  - power each drone's ESP32 from its own 5 V BEC, not from the flight controller's TELEM
    port (see [Current issues](../current-issues.md));
  - place the drones at least 15 m apart;
  - set a geofence on each drone (Parameter screen) inside your radio's range;
  - do the props-off range test first.
- **During the flight:** keep the RadioMaster in hand. It controls one drone
  at a time.
