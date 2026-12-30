@echo off
rem One double-click: start the dashboard (LIVE: it can move the arm), wait for the robot, open the start menu.
rem Keep the E-stop within reach. Closing this window closes everything it started.
cd /d "%~dp0"
.venv\Scripts\python robot\tracker_app.py
if errorlevel 1 pause
