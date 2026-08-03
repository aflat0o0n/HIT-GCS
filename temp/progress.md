# Progress

- ec9d1e7 aflat0o0n — tools/vtol_sim.py + tools/map_marker_flight_check.py; flew the marker end to end, it tracks position, heading and track on both maps
- a02c3e9 aflat0o0n — Plan map creates its marker up front, so it shows before the first GPS fix
- 1a43eb6 aflat0o0n — map marker enlarged: Data 44 px, Plan 42 px
- ce83d4b aflat0o0n — map marker now uses the traced assets/vtol.svg, served from the tile server
- 0587639 aflat0o0n — map glyph redrawn as vector VTOL (superseded by the SVG swap)
- 3d8ecaa aflat0o0n — logged dda76b6
- dda76b6 aflat0o0n — progress log now one attributed line per commit; multi-user rules
- f24ffbe aflat0o0n — added temp/rules.md
- b941077 aflat0o0n — condensed progress log to short bullets
- c54d8a4 aflat0o0n — retracted the AppUserModelID theory; taskbar icon has no defect

Open:
- Confirmed in flight, not just at rest: at 44 px the traced SVG reads as a grey
  blob and nose/tail are indistinguishable, so an operator cannot tell heading
  from the marker alone (gcs_frontend_pyqt6.py:189). Needs a nose cue or a
  heading tick, not more pixels.
- Icon built from a single 150x150 pixmap, so ICON_SMALL is soft (gcs_frontend_pyqt6.py:1907)
- GCS/gcs.spec has no icon= entry, so PyInstaller builds ship the default icon
