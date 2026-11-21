@echo off
REM =====================================================================
REM  HIT GCS - simulated drones for the Swarm window (double-click me)
REM
REM  Starts 3 simulated ArduCopter drones on ONE link, UDP port 14550.
REM  The first time, it offers to download the simulator (about 15 MB,
REM  the same files Mission Planner uses) unless Mission Planner already has it.
REM
REM  Then start the GCS (HIT_GCS.bat): Swarm tab -> Links: UDP listen,
REM  Port 14550 -> Add link.
REM
REM  More drones or options, from a command prompt in this folder:
REM     python tools\run_swarm_sitl.py --drones 5
REM     python tools\run_swarm_sitl.py --help
REM =====================================================================
setlocal
cd /d "%~dp0"
python tools\run_swarm_sitl.py %*
set EXITCODE=%errorlevel%
echo.
if not "%EXITCODE%"=="0" echo The simulator stopped with an error (code %EXITCODE%^).
pause
endlocal
