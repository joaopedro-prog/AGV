@echo off
setlocal
title AGV - SSH Raspberry Pi
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0rpi\agv_ssh.ps1" %*
echo.
pause
