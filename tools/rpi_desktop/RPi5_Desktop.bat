@echo off
title ISDC RPi 5 Desktop Display
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0connect_rpi5_display.ps1" -User pi %*
if %errorlevel% neq 0 pause
