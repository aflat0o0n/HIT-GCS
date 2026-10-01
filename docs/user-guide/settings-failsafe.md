# Settings and Fail Safe

**Settings** is the last item on the header row, in the far-right corner past
Connect and Arm. It opens a popup over the main window; the window behind it dims
and cannot be clicked until the popup is closed.

- The popup is about 70% of the window's width and height (never smaller than
  620 x 480, and never larger than the window) and stays centred through every
  resize and maximize.
- Close it with the **✕** in its title bar, the **Esc** key, or a click anywhere on
  the dimmed area outside it.
- The left side panel lists the settings pages: **Fail Safe** (selected when the popup
  opens) and **ELRS**.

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

## ELRS page

Opens your ExpressLRS module's own settings page (packet rate, telemetry ratio,
power, binding phrase and so on) inside the popup.

1. Put the TX or RX module in WiFi mode.
2. Join its WiFi network on this PC: **ExpressLRS TX** or **ExpressLRS RX**, password
   `expresslrs`.
3. Open **Settings → ELRS**. The page loads `http://10.0.0.1` on its own; press **Open**
   if you changed the address.

The buttons under the address fill in the usual addresses: `10.0.0.1` for the module's
own hotspot, or `elrs_tx.local` / `elrs_rx.local` once the module has joined your WiFi.
The last address you used is remembered. **Open in Browser** opens the same page in your
normal web browser. Only `http://` and `https://` addresses are accepted.

---

Related: [Parameters](parameters.md) · [Flight control](flight-control.md)
