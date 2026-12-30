@echo off
rem Brings back the version of 30 Dec 2026, before Auto and the new HOME: program + calibration files + robot script v12.
rem The pictures and logs in data\app stay. What is here now is kept as a commit first, so nothing is lost.
rem The ROBOT: start the desktop icon afterwards; it sees the other script and offers v12 (type yes).
cd /d "%~dp0"
netstat -ano | findstr /r /c:":8080 .*LISTENING" >nul && (echo The dashboard is still open. Close its window first, then start this again. & pause & exit /b 1)
git rev-parse -q --verify v7-before-auto >nul || (echo The tag v7-before-auto is missing: nothing was changed. & pause & exit /b 1)
git add -A && git commit -q -m "State before going back to v7-before-auto"
git restore --source=v7-before-auto --staged --worktree -- . ":(exclude)data/app" ":(exclude)data/reports/refused" ":(exclude)BRING_BACK_30DEC.bat" || (echo NOT brought back, see the lines above. & pause & exit /b 1)
git commit -q -m "Back to v7-before-auto (program, calibration, script v12)"
echo Done: the version of 30 Dec 2026 is back on this PC. Now start the desktop icon and type yes when it offers script v12.
pause
