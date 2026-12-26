@echo off
title Traffic system
cd /d "%~dp0"
echo Make sure CARLA is open and you can see the town.
pause
py -3.12 main.py --vehicles 35 --ambulances 1 --duration 300 --steady-time
pause
