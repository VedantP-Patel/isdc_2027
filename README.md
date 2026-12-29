# ISDC 2027 — Drone GCS, LoRa Kill Switch & RPi Companion

Clean, modular repository for the ISDC 2027 quadrotor telemetry, camera/VRX video, BME280 atmospheric logging, and LoRa emergency kill system.

## Repository Structure

| Folder | Purpose |
|---|---|
| `gcs/` | Windows Ground Control Station (`isdc-gcs.exe`, Rust WGPU + MAVLink + USB VRX + RPi UDP + Python exporter) |
| `rpi_companion/` | Raspberry Pi 5 runtime (`isdc_lora_kill.py`, `rpi5_cam_stream.py`, `rpi_camera_backend.py`, `isdc_companion_entry.sh`, `install_autostart.sh`, `setup_companion.sh`) |
| `firmware/` | ESP32 SX1278 LoRa Kill Switch firmware (`esp32-kill-tx/` ground spotter, `esp32-kill-rx/` drone receiver) |
| `pixhawk/` | Pixhawk 6C Mini parameters (`ardupilot_6c_mini.param`) and `scripts/rpi_atmo_bridge.lua` (`#29` + `#137` + `#12920`) |
| `tools/` | Host/Windows helpers (`rpi_desktop/`, `release/`, `bump_version.py`) |
| `tests/` | Unit tests (`test_rpi_camera_backend.py`) |

## Quick Start

- **Run unit tests (Python):**
  ```bash
  make test-py
  ```
- **Run unit tests (Rust GCS):**
  ```bash
  make test-gcs
  ```
- **Deploy to Raspberry Pi from Windows:**
  ```powershell
  .\tools\release\Deploy_To_RPi.ps1 -LocalSync
  ```

## Collaborator Git Workflow

```bash
git clone https://github.com/VedantP-Patel/isdc_2027.git
cd isdc_2027
git checkout -b feat/my-task
# make changes, run tests, then push & open a Pull Request:
git add -A && git commit -m "Describe change" && git push -u origin feat/my-task
```
