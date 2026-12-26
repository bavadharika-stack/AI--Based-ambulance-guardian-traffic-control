@echo off
title Start CARLA
set "CARLA=%USERPROFILE%\Downloads\CARLA_0.9.16"
if not exist "%CARLA%\CarlaUE4.exe" (
  echo Could not find CarlaUE4.exe in %CARLA%
  pause
  exit /b 1
)
cd /d "%CARLA%"
start "" CarlaUE4.exe -quality-level=Low
echo CARLA is starting. Wait until you can see the town.
pause
