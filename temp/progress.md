# Progress — app icon missing from the Windows taskbar

**Status:** root cause identified but NOT yet confirmed; no fix applied yet.
**Date:** 2026-08-03
**Platform:** Windows 11 Pro for Workstations 10.0.26100, Python 3.13, PyQt6

## Symptom

The HIT logo does not appear on the Windows taskbar button for the GCS. The
taskbar shows Windows' generic "unknown application" placeholder instead.

## What was verified (facts, not guesses)

1. **The icon asset is fine.** `GCS_Project/assets/hit_logo.png` is a valid
   150x150 RGBA PNG. `QPixmap` loads it without error and `QIcon` reports it
   non-null, so the PyQt6 image plugins are present and working.

2. **The code sets the icon everywhere it should.**
   - `gcs_frontend_pyqt6.py:4681` — `app.setWindowIcon(app_icon())`
   - `gcs_frontend_pyqt6.py:2789` — `GroundControlStation`
   - `gcs_frontend_pyqt6.py:1994` — `ToolWindow`
   - `gcs_frontend_pyqt6.py:2045` — `MissionPlannerWindow`

   Every top-level window class sets it. Nothing is missing a call.

3. **The icon really does reach Win32.** With the app running, `WM_GETICON`
   on the main window returns non-null handles for `ICON_BIG`, `ICON_SMALL`
   and `ICON_SMALL2`. Rendering the `ICON_BIG` handle to a PNG produces the
   HIT logo at 40x40. So Qt is correctly installing the window icon — the
   window is not the problem.

4. **The taskbar still shows the generic placeholder.** Captured the live
   taskbar with `PrintWindow(Shell_TrayWnd, PW_RENDERFULLCONTENT)` (a plain
   screen grab was useless — the taskbar was occluded by fullscreen VS Code).
   The GCS button renders as the stock white-window-with-gradient icon.

5. **AppUserModelID grouping is definitely active.** Two GCS processes were
   running (one started from `run.py`, one from `gcs_frontend_pyqt6.py`) and
   they collapsed into a *single* taskbar button — which only happens because
   both declare the same explicit AppUserModelID.

## Leading hypothesis

`_set_windows_app_id()` (`gcs_frontend_pyqt6.py:4658`) calls:

```python
ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(
    "HIT.GroundControlStation")
```

Once a process declares an explicit AppUserModelID, the shell resolves the
taskbar button's icon **from that AppID** — it looks for a shortcut carrying a
matching `System.AppUserModel.ID` property. There is no such shortcut
installed for `HIT.GroundControlStation`, so the resolution fails and the
shell falls back to a generic icon instead of using the window icon. Facts 3
and 5 together fit this exactly: correct window icon, ignored by the taskbar,
grouping visibly in effect.

**This is not yet proven.** An A/B test was set up to confirm it and was
interrupted before the result was captured.

## Next step — finish the A/B test

`temp/`-external scratch script launches two minimal PyQt6 windows using the
same `hit_logo.png`, one calling `SetCurrentProcessExplicitAppUserModelID` and
one not, then captures the taskbar. If the no-AppID window shows the logo and
the AppID window shows the placeholder, the hypothesis is confirmed.

## Candidate fixes (in preference order, pending confirmation)

1. **Drop the AppID call**, or only set it when a matching shortcut is
   actually installed. Cheapest fix; the taskbar then falls back to the
   window icon, which is already correct. Cost: loses per-app grouping
   identity and the ability to pin reliably.
2. **Install a Start Menu shortcut** stamped with the
   `System.AppUserModel.ID` property set to `HIT.GroundControlStation` and
   pointing at a real icon file. This is the officially correct fix and the
   one that makes pinning work, but it needs an installer step.
3. **Ship a proper multi-size `.ico`** and set it on the window / in the
   PyInstaller spec. Worth doing regardless of the above — see below.

## Secondary finding (real, independent of the main bug)

`app_icon()` builds the icon from a single 150x150 pixmap, so Qt has to
smooth-scale 150 -> 20 for `ICON_SMALL`. That is a 7.5x downscale of a
detailed circular badge logo, which will look muddy at taskbar and title-bar
size even after the main bug is fixed. A multi-resolution `.ico`
(16/20/24/32/40/48/64/256) built from the source art would render crisply.
`GCS/gcs.spec` also currently has no `icon=` entry, so packaged builds get no
executable icon at all.

## Housekeeping

Test processes were launched during investigation (one GCS instance plus two
minimal A/B windows). These are scratch only — no application code has been
modified. The only change in this commit is this file.
