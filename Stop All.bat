@echo off
rem Closes the camera window and stops the arm with RViz.
taskkill /fi "WINDOWTITLE eq Finger control" >nul 2>&1
cd /d "%~dp0ros2_ws"
wsl -d Ubuntu -- bash ./run.sh stop
timeout /t 3 >nul
