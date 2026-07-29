@echo off
REM =====================================================================
REM  HIT Ground Control Station - single-file launcher (double-click me)
REM
REM  Runs the WHOLE app in one process: the PyQt6 GUI plus the MAVLink
REM  engine (GCS\mavlink_bridge.py) started in-process. There is no
REM  separate backend/server to launch.
REM
REM  After the window opens, press CONNECT in the app to link to your
REM  drone / Mission Planner SITL.
REM =====================================================================
setlocal
cd /d "%~dp0GCS_Project"

echo Starting HIT Ground Control Station...
python gcs_frontend_pyqt6.py
set EXITCODE=%errorlevel%

if not "%EXITCODE%"=="0" (
    echo.
    echo The app exited with an error (code %EXITCODE%^).
    echo If it says a module is missing, run once:
    echo     python -m pip install PyQt6 PyQt6-WebEngine pymavlink pyserial
    echo.
    pause
)
endlocal
