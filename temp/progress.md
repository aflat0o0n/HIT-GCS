# Progress

- 5ed25c8 aflat0o0n — tools/button_audit.py clicks every button; 32 audited on live SITL, no exceptions, two theme-toggle defects found
- f072a3f aflat0o0n — flew a real 4-wp plan on real ArduPlane SITL through the app's controls; marker matched the vehicle over 843 fixes, takeoff/AUTO ordering documented
- c04253c aflat0o0n — sim speaks MAVLink 2, takes --link and --mp-noise; verified both MP topologies (SITL tcp 5762, MP forward udp 14550) with MP traffic on the link
- ec9d1e7 aflat0o0n — tools/vtol_sim.py + tools/map_marker_flight_check.py; flew the marker end to end, it tracks position, heading and track on both maps
- a02c3e9 aflat0o0n — Plan map creates its marker up front, so it shows before the first GPS fix
- 1a43eb6 aflat0o0n — map marker enlarged: Data 44 px, Plan 42 px
- ce83d4b aflat0o0n — map marker now uses the traced assets/vtol.svg, served from the tile server
- 0587639 aflat0o0n — map glyph redrawn as vector VTOL (superseded by the SVG swap)
- 3d8ecaa aflat0o0n — logged dda76b6
- dda76b6 aflat0o0n — progress log now one attributed line per commit; multi-user rules
- f24ffbe aflat0o0n — added temp/rules.md
- b941077 aflat0o0n — condensed progress log to short bullets

Open:
- Day/Night Mode leaves the status bar reading "Disconnected  |  Offline map
  tiles loaded" while the link is up - thread alive, button says Disconnect,
  telemetry still arriving. Wrong text only, but it reads as a lost link
  mid-flight (gcs_frontend_pyqt6.py:3537).
- Day/Night Mode rebuilds the map page, so the flight path drawn so far is
  discarded: 39 polyline points before the toggle, 4 after. Marker and mission
  waypoints come back; the trail does not.
- Takeoff warns "not in GUIDED" and sends NAV_TAKEOFF anyway; ArduPlane rejects
  it and the aircraft stays armed on the pad. Go-to switches to GUIDED itself
  (gcs_frontend_pyqt6.py:3521) - Takeoff should do the same
  (gcs_frontend_pyqt6.py:4577). Verified on real SITL.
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
