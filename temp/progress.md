# Progress — app icon on the Windows taskbar

**Status:** RESOLVED — no defect found. The taskbar icon works.
**Date:** 2026-08-03
**Platform:** Windows 11 Pro for Workstations 10.0.26100, Python 3.13, PyQt6

## Outcome

The HIT logo does appear on the taskbar. Verified by locating the GCS taskbar
button through UI Automation (it reports as `Python - 1 running window` at
physical rect `[1376,1020 55x60]`) and capturing exactly that rect with
`PrintWindow(Shell_TrayWnd, PW_RENDERFULLCONTENT)`. The button renders the red
HIT badge correctly.

No application code was changed. Nothing needs fixing for this issue.

## What was verified along the way

1. **The icon asset is fine.** `GCS_Project/assets/hit_logo.png` is a valid
   150x150 RGBA PNG. `QPixmap` loads it and `QIcon` reports it non-null, so
   the PyQt6 image plugins are present and working.

2. **The code sets the icon everywhere it should.**
   - `gcs_frontend_pyqt6.py:4681` — `app.setWindowIcon(app_icon())`
   - `gcs_frontend_pyqt6.py:2789` — `GroundControlStation`
   - `gcs_frontend_pyqt6.py:1994` — `ToolWindow`
   - `gcs_frontend_pyqt6.py:2045` — `MissionPlannerWindow`

   Every top-level window class sets it. Nothing is missing a call.

3. **The icon reaches Win32 correctly.** With the app running, `WM_GETICON`
   returns non-null handles for `ICON_BIG`, `ICON_SMALL` and `ICON_SMALL2`.
   Rendering the `ICON_BIG` handle to a PNG produces the HIT logo at 40x40.

4. **The shell draws that icon.** Confirmed by the targeted capture described
   under Outcome.

## Correction — a wrong conclusion was recorded here earlier

An earlier revision of this file (commit `051e126`) claimed the taskbar was
showing Windows' generic placeholder, and blamed the explicit AppUserModelID
set in `_set_windows_app_id()` (`gcs_frontend_pyqt6.py:4658`) for it. **That
conclusion was wrong and the AppID theory was never tested.**

The mistake: an early taskbar capture did show a placeholder icon, and it was
assumed to be the GCS button based on its position in the strip, without ever
confirming which window that button belonged to. Once the button was properly
identified through UI Automation and re-captured, it was drawing the HIT logo.
The placeholder was most likely transient — a just-launched window before the
shell resolved its icon, or a stale shell icon cache.

Note that fact 3 above already showed the window icon was correct; that should
have been weighted more heavily than a single ambiguous screenshot.

`_set_windows_app_id()` is fine as written and should be left alone. Setting a
stable AppUserModelID is the correct thing for a Qt app on Windows — it gives
the process its own taskbar identity instead of grouping under the host
interpreter.

## Genuine follow-ups (unrelated to the reported symptom, both optional)

These are real but cosmetic/packaging issues found while looking:

1. **Single-resolution icon.** `app_icon()` builds the `QIcon` from one
   150x150 pixmap, so Qt smooth-scales 150 -> 20 for `ICON_SMALL`. At taskbar
   size the badge holds up acceptably, but a multi-resolution `.ico`
   (16/20/24/32/40/48/64/256) authored from the source art would be crisper at
   the small sizes, particularly the lettering around the rim.

2. **No executable icon in packaged builds.** `GCS/gcs.spec` has no `icon=`
   entry, so a PyInstaller build produces an `.exe` with the default
   PyInstaller icon. Adding `icon=` (pointing at an `.ico`, not the `.png`)
   would fix the icon in Explorer, on shortcuts, and on the taskbar button of
   a frozen build — which is a different code path from the dev run tested
   here.
