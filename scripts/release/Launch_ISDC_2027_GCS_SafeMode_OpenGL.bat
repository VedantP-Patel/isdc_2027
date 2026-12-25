@echo off
setlocal
cd /d "%~dp0"
title ISDC 2027 Tactical GCS (Safe Mode / GL)
echo ========================================================
echo   ISDC 2027 Tactical GCS - Safe Mode (OpenGL / GLES)
echo ========================================================
if not exist "isdc-gcs.exe" (
    echo [ERROR] isdc-gcs.exe not found in %~dp0
    pause
    exit /b 1
)
set "WGPU_BACKEND=gl"
set "WGPU_POWER_PREF=low"
"isdc-gcs.exe" %*
if errorlevel 1 (
    echo.
    echo [WARN] Safe Mode exited with code %ERRORLEVEL%.
    pause
)
endlocal
