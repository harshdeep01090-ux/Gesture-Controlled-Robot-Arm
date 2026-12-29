@echo off
title Gesture camera
rem Close the camera window or this window to stop the camera.
cd /d "%~dp0finger_control"
if not exist hand_landmarker.task powershell -ExecutionPolicy Bypass -File setup.ps1
.venv\Scripts\python.exe finger_control.py
if errorlevel 1 pause
