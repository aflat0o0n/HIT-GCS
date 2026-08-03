# Progress

- 1a43eb6 aflat0o0n — map marker enlarged: Data 44 px, Plan 42 px
- ce83d4b aflat0o0n — map marker now uses the traced assets/vtol.svg, served from the tile server
- 0587639 aflat0o0n — map glyph redrawn as vector VTOL (superseded by the SVG swap)
- 3d8ecaa aflat0o0n — logged dda76b6
- dda76b6 aflat0o0n — progress log now one attributed line per commit; multi-user rules
- f24ffbe aflat0o0n — added temp/rules.md
- b941077 aflat0o0n — condensed progress log to short bullets
- c54d8a4 aflat0o0n — retracted the AppUserModelID theory; taskbar icon has no defect
- 051e126 aflat0o0n — taskbar icon investigation notes (diagnosis was wrong, see c54d8a4)

Open:
- Icon built from a single 150x150 pixmap, so ICON_SMALL is soft (gcs_frontend_pyqt6.py:1907)
- GCS/gcs.spec has no icon= entry, so PyInstaller builds ship the default icon
