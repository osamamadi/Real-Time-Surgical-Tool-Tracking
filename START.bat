@echo off
rem One double-click: start the dashboard (DRY RUN until the STOP fix has passed the lab test), wait for the robot, open the page.
rem Keep the E-stop within reach. Close the dashboard window to stop it.
cd /d "%~dp0"
.venv\Scripts\python robot\tracker_app.py
if errorlevel 1 pause
