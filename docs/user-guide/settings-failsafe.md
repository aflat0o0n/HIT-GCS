# Settings and Fail Safe

**Settings** is the gear icon on the header row, after the **Data · Plan · Parameter ·
Log** tabs and the Aerial Survey button (hover it for the "Settings" tooltip). It turns gold while the
popup is open. The popup opens over the main window; the window behind it dims and
cannot be clicked until the popup is closed.

- The popup is about 70% of the window's width and height (never smaller than
  620 x 480, and never larger than the window) and stays centred through every
  resize and maximize.
- Close it with the **✕** in its title bar, the **Esc** key, or a click anywhere on
  the dimmed area outside it.
- The left side panel lists the settings pages. **Fail Safe** is the only page today
  and is selected when the popup opens.

## Fail Safe page

The same controls and labels as Mission Planner's Plane fail-safe page, each bound
to one autopilot parameter:

| Group | Control | Parameter | Notes |
| --- | --- | --- | --- |
| Battery | Low Battery | `BATT_LOW_VOLT` | volts |
| Battery | Reserved MAH | `BATT_LOW_MAH` | mAh |
| Battery | Low Timer | `BATT_LOW_TIMER` | seconds below the threshold before it triggers |
| Battery | action list | `BATT_FS_LOW_ACT` | Warn only, RTL, Land, Terminate, QLand, Parachute release, Loiter to QLand, AUTOLAND or RTL |
| Radio | action list | `THR_FAILSAFE` | Disabled, Enabled, EnabledNoFailsafe |
| Radio | FS Pwm | `THR_FS_VALUE` | throttle PWM below which radio fail-safe triggers |
| GCS | GCS FailSafe | `FS_GCS_ENABL` | ticked = 1, unticked = 0 |
| GCS | FailSafe Short (1 sec) | `FS_SHORT_ACTN` | ticked = 1, unticked = 0 |
| GCS | FailSafe Long (20 sec) | `FS_LONG_ACTN` | ticked = 1, unticked = 0 |

**Reading.** When the page opens it shows any values already received, then reads
all nine from the vehicle. Until a value arrives the control is disabled and shows
`--` (a spin box) or a partial tick (a check box), so an unknown setting never looks
like a real one. A parameter the firmware does not have stays disabled, and the
status line names it.

**Writing.** Edits are staged, not sent: an edited control's label turns gold and
**Write to Vehicle (n)** counts the changes. Pressing it lists every old and new value
for confirmation, then writes them through the same verified batch write as the
[Parameters](parameters.md) window. A value goes back to its normal colour only once
the vehicle has read it back. A value the vehicle refused stays gold. **Refresh**
reads all nine values again.

A check box reads as ticked for any non-zero value. Untick and re-tick it and
nothing is staged, so a vehicle holding, say, `FS_LONG_ACTN = 2` (Glide) is not
rewritten as 1 unless you really change it.

Closing the popup discards anything staged but not yet written. The vehicle is not
touched.

### GCS FailSafe and this GCS's ID

ArduPilot's GCS fail-safe watches for a heartbeat from the GCS. It only counts
heartbeats from the IDs in `MAV_GCS_SYSID`..`MAV_GCS_SYSID_HI` (`SYSID_MYGCS` before
ArduPilot 4.7), and those default to Mission Planner's ID, 255. This GCS uses ID 254 on
purpose, so it does not get mixed up with a Mission Planner on the same link.

When you tick **GCS FailSafe** and the aircraft would ignore this GCS, the page says so
in gold under the check boxes. **Write** then also sets `MAV_GCS_SYSID = 254` and
`MAV_GCS_SYSID_HI = 255`, so both this GCS and Mission Planner count. The confirm dialog
lists these too. On firmware before 4.7 there is a single ID, so `SYSID_MYGCS` is set to
254 and Mission Planner stops counting as the GCS; the dialog says so.

The ID is written first. The rest follows 2.5 seconds later, once heartbeats have
reached the aircraft under the new ID. Turning the fail-safe on in the same instant made
the aircraft declare the GCS lost and switch to RTL on the ground.

With GCS FailSafe on, disconnecting this GCS sends the aircraft into the fail-safe
action (normally RTL) after `FS_LONG_TIMEOUT` (5 s), on the ground as well as in the air.

---

Related: [Parameters](parameters.md) · [Flight control](flight-control.md)
