# Progress

- 2026-08-03 Taskbar app icon: RESOLVED, no defect — the HIT logo renders correctly.
- Verified: asset loads; setWindowIcon at gcs_frontend_pyqt6.py:1994/2045/2789/4681; WM_GETICON returns the logo; GCS button located via UIA and captured with PrintWindow.
- Retracted: the AppUserModelID theory in commit 051e126 was untested and wrong; _set_windows_app_id is fine as written.
- No application code changed.
- Added temp/rules.md: progress.md capped at 10 lines, overwritten not appended, updated every commit.
- Open (optional): icon built from a single 150x150 pixmap, so ICON_SMALL is a 7.5x downscale and looks soft.
- Open (optional): GCS/gcs.spec has no icon= entry, so PyInstaller builds ship the default icon.
