# Progress

- 42f547c Claude — SITL test of the zero-altitude takeoff (temp/takeoff_zero_sitl_test.md): ArduPlane accepts it and never climbs - 90 s armed in GUIDED at 0.2 m; a 20 m control run over the same path climbs and holds. Takeoff currently does not fly the aircraft
- 7e6c57c Claude — Takeoff sends NAV_TAKEOFF with altitude 0 (TAKEOFF_ALT_M, gcs_frontend_pyqt6.py:146); the GCS names no climb height. Untested: ArduPilot may reject a zero-altitude takeoff or accept it and not climb - check on SITL
- ffb9b2b Claude — Takeoff no longer climbs to a typed altitude: the box beside the button is gone and the height comes from the loaded plan's first waypoint (gcs_frontend_pyqt6.py:4601). No plan loaded = no takeoff. Not run against SITL - no PyQt6 in this environment
- 19e6c37 Claude — Takeoff no longer shows a pre-takeoff dialog; the check only read the arm state and told an FBWA press "All pre-takeoff checks passed" (gcs_frontend_pyqt6.py:4607). Not run against SITL - no PyQt6 in this environment
- 33935db aflat0o0n — added temp/gcs_test_report.md: method, results, the four fixes, six open items, untested surfaces
- 4ead591 aflat0o0n — tools/flaky_link.py cuts the link without stopping the vehicle; full mission flown through a 25 s cut, GCS re-acquired the aircraft on its own
- cd40b3c aflat0o0n — pre-arm no longer passes unchecked (adds fix type + EKF), dropped links reconnect, Takeoff switches to GUIDED, theme toggle stops claiming "Disconnected"
- 5ed25c8 aflat0o0n — tools/button_audit.py clicks every button; 32 audited on live SITL, no exceptions, two theme-toggle defects found
- f072a3f aflat0o0n — flew a real 4-wp plan on real ArduPlane SITL through the app's controls; marker matched the vehicle over 843 fixes, takeoff/AUTO ordering documented
- c04253c aflat0o0n — sim speaks MAVLink 2, takes --link and --mp-noise; verified both MP topologies (SITL tcp 5762, MP forward udp 14550) with MP traffic on the link

Open:
- During a dropout the instruments blank but the MAP still shows the aircraft
  at its last fix with no stale cue. Measured on a 25 s cut: the marker sat
  still for 39 s while the vehicle flew the rest of its mission, then jumped
  home. Needs a stale-position indication on the marker.
- While a TCP link is down, the Bridge rx loop spins on the dead socket:
  787k "EOF on TCP socket" lines from pymavlink in ~20 s, i.e. a busy CPU at
  the moment the link is worst (mavlink_bridge.py:216). Bounded now - the
  reconnect tears the socket down - but it recurs on every drop.
- Day/Night Mode rebuilds the map page, so the flight path drawn so far is
  discarded: 39 polyline points before the toggle, 4 after. Marker and mission
  waypoints come back; the trail does not.
- Plan screen saves lat/lon/alt only and uploads every item as NAV_WAYPOINT, so
  a plan from this GCS has no VTOL_TAKEOFF/VTOL_LAND and cannot be flown in AUTO
  from the ground. mission_upload already takes a per-item command
  (mavlink_bridge.py:723), so the gap is the Plan UI.
- `GCS_Project/Mission Planner/` is a committed copy of an MP user-data folder,
  including a half-finished SITL download (`sitl/ArduHeli.exe.new`, two
  `.dll.new`, no ArduPlane.exe) - 12 MB that is not a usable local SITL. Not
  removed: ask whoever added it first.
- Confirmed in flight, not just at rest: at 44 px the traced SVG reads as a grey
  blob and nose/tail are indistinguishable, so an operator cannot tell heading
  from the marker alone (gcs_frontend_pyqt6.py:189). Needs a nose cue or a
  heading tick, not more pixels.
- Icon built from a single 150x150 pixmap, so ICON_SMALL is soft (gcs_frontend_pyqt6.py:1907)
- GCS/gcs.spec has no icon= entry, so PyInstaller builds ship the default icon
