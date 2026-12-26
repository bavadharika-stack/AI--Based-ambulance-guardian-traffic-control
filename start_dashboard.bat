@echo off
title Traffic dashboard
cd /d "%~dp0"
py -3.12 -m streamlit run dashboard\app.py
pause
