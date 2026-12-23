@echo off
title ISDC 2027 Tactical GCS Builder & Launcher
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_and_run_win.ps1" -BenchMode %*
if %errorlevel% neq 0 pause
