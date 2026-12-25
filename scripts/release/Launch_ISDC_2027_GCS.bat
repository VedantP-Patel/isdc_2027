@echo off
setlocal
cd /d "%~dp0"
title ISDC 2027 Tactical GCS
echo ============================================
echo   ISDC 2027 Tactical Ground Control Station
echo ============================================
if not exist "isdc-gcs.exe" (
    echo [ERROR] isdc-gcs.exe not found in %~dp0
    pause
    exit /b 1
)
set "WGPU_POWER_PREF=high"
"isdc-gcs.exe" %*
if errorlevel 1 (
    echo.
    echo [WARN] GCS exited with error code %ERRORLEVEL%.
    echo        If GPU/DirectX/Vulkan failed on an older laptop, try:
    echo        Launch_ISDC_2027_GCS_SafeMode_OpenGL.bat
    pause
)
endlocal
