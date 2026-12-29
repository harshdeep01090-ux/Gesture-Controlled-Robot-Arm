@echo off
rem Opens the arm on the left half of the screen and the camera on the right half.
cd /d "%~dp0"
start "Gesture arm" cmd /c call "%~dp0Start Arm.bat"
start "Gesture camera" cmd /c call "%~dp0Start Finger Control.bat"
