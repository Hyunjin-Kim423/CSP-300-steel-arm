@echo off
rem Headset Grab, all in one window: attach the arm and camera, set the headset port, run run.sh in WSL.
rem   start_grab.bat        print only, the arm never moves (double click does this)
rem   start_grab.bat near   find the bottle, go 4 cm before it
rem   start_grab.bat grab   find the bottle and pick it up
rem WSL name and user are for our PC. Do not run it together with start_steelarm.bat.
set "MODE=%~1"
if "%MODE%"=="" set "MODE=dry"
set "WSL_NAME=Ubuntu-24.04"
set "WSL_USER=faraday6512"

rem WSL must be running before usbipd can attach. "already attached" messages are fine.
wsl -d %WSL_NAME% -u root ip link set lo multicast on
usbipd attach --wsl --hardware-id 1a86:55d3
usbipd attach --wsl --hardware-id 046d:094d
"%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe" reverse tcp:10000 tcp:10000

rem run.sh takes: dry, near, or nothing (pick up)
set "ARG=%MODE%"
if "%MODE%"=="grab" set "ARG="
echo Mode: %MODE%    Ctrl+C stops.
wsl -d %WSL_NAME% -u %WSL_USER% --cd "%~dp0." -e bash run.sh %ARG%
pause
