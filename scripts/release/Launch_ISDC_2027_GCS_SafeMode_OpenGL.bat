@echo off
setlocal
cd /d "%~dp0"
title ISDC 2027 Tactical GCS (Safe Mode / GL)
echo ========================================================
echo   ISDC 2027 Tactical GCS - Safe Mode (OpenGL / GLES)
echo ========================================================
if not exist "isdc-gcs.exe" (
    if exist "gcs\target\release\isdc-gcs.exe" (
        set "GCS_EXE=%~dp0gcs\target\release\isdc-gcs.exe"
    ) else if exist "target\release\isdc-gcs.exe" (
        set "GCS_EXE=%~dp0target\release\isdc-gcs.exe"
    ) else (
        echo [ERROR] isdc-gcs.exe not found in %~dp0, gcs\target\release\, or target\release\
        pause
        exit /b 1
    )
) else (
    set "GCS_EXE=%~dp0isdc-gcs.exe"
)
set "WGPU_BACKEND=gl"
set "WGPU_POWER_PREF=low"
"%GCS_EXE%" %*
if errorlevel 1 (
    echo.
    echo [WARN] Safe Mode exited with code %ERRORLEVEL%.
    pause
)
endlocal
