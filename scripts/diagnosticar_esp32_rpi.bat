@echo off
setlocal
title AGV - Diagnostico ESP32 na Raspberry Pi
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0rpi\agv_ssh.ps1" -DiagnoseEsp32 %*
echo.
pause
