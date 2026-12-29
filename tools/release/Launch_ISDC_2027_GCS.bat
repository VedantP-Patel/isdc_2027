@echo off
setlocal
cd /d "%~dp0"
title ISDC 2027 Tactical GCS
echo ============================================
echo   ISDC 2027 Tactical Ground Control Station
echo ============================================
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
set "WGPU_POWER_PREF=high"
"%GCS_EXE%" %*
if errorlevel 1 (
    echo.
    echo [WARN] GCS exited with error code %ERRORLEVEL%.
    echo        If GPU/DirectX/Vulkan failed on an older laptop, try:
    echo        Launch_ISDC_2027_GCS_SafeMode_OpenGL.bat
    pause
)
endlocal
