@echo off
title Gesture arm
rem Close RViz or this window to stop the arm.
cd /d "%~dp0ros2_ws"
wsl -d Ubuntu -- bash ./run.sh arm view:=record
if errorlevel 1 pause
