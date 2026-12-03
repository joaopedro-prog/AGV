@echo off
setlocal
title AGV - Logs ao Vivo da Raspberry Pi
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0rpi\agv_logs.ps1" %*
echo.
pause
