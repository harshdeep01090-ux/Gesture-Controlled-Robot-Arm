@echo off
cd /d "%~dp0ros2_ws"
wsl -d Ubuntu -- bash ./run.sh send
pause
