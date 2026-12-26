@echo off
title Does it really work?
cd /d "%~dp0"
echo Make sure CARLA is open and no other traffic run is active.
echo.
echo   1 = test the ambulance help
echo   2 = test the accident prevention
echo   3 = repeat only the failed runs of the last test
echo.
set "T=1"
set /p "T=Type 1, 2 or 3 and press Enter: "
if "%T%"=="3" goto repair
if "%T%"=="2" goto accidents
py -3.12 run_comparison.py --test ambulance
goto end
:accidents
py -3.12 run_comparison.py --test accidents
goto end
:repair
py -3.12 run_comparison.py --repair
:end
pause
