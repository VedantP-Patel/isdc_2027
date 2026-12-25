@echo off
setlocal
cd /d "%~dp0"
echo =========================================================
echo   ISDC 2027 Optional Companion / Flashing Python Tools
echo =========================================================
echo NOTE: isdc-gcs.exe does NOT need Python.
echo Install these ONLY if flashing ESP32 or running companion scripts.
echo.
where python >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Python 3.10+ not found on PATH.
    echo Download from https://www.python.org/downloads/ and check "Add Python to PATH".
    pause
    exit /b 1
)
if exist "requirements.txt" (
    python -m pip install --upgrade pip
    python -m pip install -r requirements.txt
) else (
    python -m pip install --upgrade pip
    python -m pip install pymavlink pyserial numpy opencv-python-headless esptool
)
echo.
echo [OK] Optional Python tools installed.
pause
endlocal
