@echo off
REM Double-click helper: elevate (UAC prompt) and run uninstall.ps1, which
REM removes the WinUSB Kinect drivers that setup-kinect.cmd installed, so
REM the Microsoft Kinect SDK driver (BAM, Kinect Studio...) can take the
REM sensor back. Same signing story as setup-kinect.cmd.
powershell -NoProfile -Command "Start-Process powershell -Verb RunAs -ArgumentList '-NoProfile -ExecutionPolicy RemoteSigned -File \"\"%~dp0uninstall.ps1\"\"'"
