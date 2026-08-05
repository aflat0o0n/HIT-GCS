# Zero-altitude Takeoff on ArduPlane SITL

Result: **the vehicle arms and does not fly.** The FC accepts the command and
the aircraft stays on the ground with the motors running.

## Method

Real ArduPlane SITL (`firmware.ardupilot.org` stable `SITL_x86_64_linux_gnu`),
quadplane model, `Q_GUIDED_MODE 1` / `Q_RTL_MODE 1`, home 33.675, 72.95:

    ./arduplane --model quadplane --home 33.675,72.95,520,0 \
        --defaults quadplane.parm --serial0 tcp:0 --serial1 tcp:1 --serial2 tcp:2

The GCS itself was driven headless (`QT_QPA_PLATFORM=offscreen`) through its own
controls - Connect (127.0.0.1:5762) -> Arm -> **Takeoff button** - with the FC's
command ACKs read out of `MavlinkThread.status`. Two runs, identical but for the
altitude `send_takeoff` sends: 0 m (what is on the branch) and 20 m (control, to
show the sim and the harness do produce a climb).

## Run 1 - altitude 0 (current behaviour)

    [step] TAKEOFF pressed (armed=True, mode=FBWA, alt=0.2)
    [log] Takeoff: switching FBWA -> GUIDED first
    [log] Takeoff sent with altitude 0 m - the GCS commands no climb height
    [status] Mode change accepted
    [status] Takeoff command sent (target altitude 0.0 m)
    [status] Takeoff command accepted
    [t+ 63s] mode=GUIDED armed=True alt=0.2
    [t+ 90s] mode=GUIDED armed=True alt=0.2
    [t+150s] mode=GUIDED armed=True alt=0.2

90 s in GUIDED, armed, at 0.2 m. No climb, no error: ArduPilot **accepts** the
zero-altitude `NAV_TAKEOFF` (`MAV_RESULT_ACCEPTED`) and then has nothing to
climb to, so the GCS reports "Takeoff command accepted" over an aircraft that
never leaves the ground.

## Run 2 - altitude 20 (control)

    [log] Takeoff sent with altitude 20 m
    [status] Takeoff command accepted
    [t+ 63s] mode=GUIDED armed=True alt=3.8
    [t+ 66s] mode=GUIDED armed=True alt=11.4
    [t+ 69s] mode=GUIDED armed=True alt=18.9
    [t+ 72s] mode=GUIDED armed=True alt=20.0   (holds 20.1 for the rest of the run)

Same code path, same sim: a VTOL takeoff to 20 m and a hold. So run 1's flat
line is the zero altitude, not the harness or the simulator.

## Confirmed as working

- No altitude box beside the button (`hasattr(win, 'takeoff_alt_edit')` is False).
- No pre-takeoff dialog - a watcher armed to click "Yes" reported "no dialog was
  shown". (The pre-arm dialog before **Arm** still appears, as intended.)
- Takeoff still switches FBWA -> GUIDED before sending, and the FC accepts the
  mode change.
- The 45.8 m behaviour is gone: nothing in the GCS names a climb height.

## Open

Zero means the aircraft does not take off at all. If Takeoff is meant to fly,
the altitude has to come from somewhere - a `VTOL_TAKEOFF` item in the plan is
the obvious place, and the Plan screen cannot write one yet (it writes every
item as `NAV_WAYPOINT`).
