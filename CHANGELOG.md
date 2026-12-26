# Changelog

All notable changes to the **ISDC 2027** stack are documented here. Release tags (`vX.Y.Z`) match the root `VERSION` file.

## [0.3.1] - 2026-12-26
### Added
- **Full Raspberry Pi `arm64` Release (`isdc-2027-v0.3.1-rpi-companion.tar.gz` & `.deb`)**: Built natively on GitHub's `ubuntu-22.04-arm` runner with bundled `gcs/exporter/`, `requirements-rpi.txt`, offline `aarch64` Python wheels, `.venv` systemd execution (`isdc_companion_entry.sh`), hardware deps (`spidev`, `lgpio`, `python3-opencv`, `picamera2`), and automatic ROS 2 `colcon build`.
- **Native Raspberry Pi / Linux ARM64 Desktop GCS (`isdc-2027-v0.3.1-gcs-linux-arm64.tar.gz`)**: Pre-built `isdc-gcs` binary for Pi 4B/5 and ARM64 SBCs, plus ARM64 self-updater support in `check_for_updates.sh`.
- **One-Click Laptop-to-Pi Deployers (`Deploy_To_RPi.ps1` / `deploy_to_rpi.sh`)**: Deploys companion updates over Wi-Fi (`10.93.15.97`) or USB-C OTG (`10.55.0.1`) while preserving `.venv`, `/etc/isdc/companion.env`, and `evidence_out/`.

### Changed
- **Merged `best.param` Tuning with Live CH5/CH6/CH7/CH8 & RPi Setup (`configs/ardupilot_6c_mini.param`)**:
  - Kept Channel 6 flight modes (`FLTMODE_CH=6`: `STABILIZE`/`ALT_HOLD`/`LOITER`) untouched; assigned **Channel 5 Payload Servo** (`SERVO5_FUNCTION=55`, `1100..1900`, `SERVO9_FUNCTION=0`, `mission_node.cpp` default `servo_channel=5.0`), **Channel 7** 2 Hz BME280 CSV switch, and **Channel 8** Arm/Disarm.
  - Standardized `TELEM2` (`SERIAL2_BAUD=115`, `configs/mavros_6c_mini.yaml` `/dev/serial0:115200`, `isdc_lora_kill.py` `115200` first probe) and enabled `MAV2_*`/`SR2_*` streams for dual-compass + no-telem 3S battery (`BATT_MONITOR=0`).

## [0.3.0] - 2026-12-25
### Added
- **Cross-Platform GitHub Releases (`.github/workflows/release.yml`)**: Automated zero-dependency release bundles for **Windows x64** (static CRT `.exe`, Firewall + CP210x helper, OpenGL fallback), **Linux x86_64** (`ubuntu-22.04` glibc 2.35+, `install_linux_deps.sh`, GPU/dialout wrapper), **macOS arm64**, **Raspberry Pi 4B/5 Companion** (`setup_companion.sh`), **ESP32 Pre-Built Firmware `.bin`s** (`Flash_ESP32.ps1` / `flash_esp32.sh`), and `SHA256SUMS.txt`.
- **Standalone Native Android GCS APK (`isdc-2027-gcs-android-arm64.apk`)**: Full native Rust `eframe` + `wgpu` GCS UI (`HUD`, `MAP`, `LOG`, `CFG`) with Kotlin `UsbManager` OTG Serial bridge supporting **SiK 433 / 868 / 915 MHz**, **Pixhawk USB-C**, **Spotter ESP32 (CP210x)**, and multi-device USB-C OTG hubs.
- **Version Management & Safe Updaters**: Unified `VERSION` source of truth across Rust crates, ROS 2 packages, and Android APK (`isdc-gcs --version` + title badge), maintainer `scripts/bump_version.py`, and end-user `Check_For_Updates.ps1` / `check_for_updates.sh` preserving `isdc_recordings/`, `map_cache/`, `.param` backups, and `/etc/isdc/companion.env`.

### Fixed
- **Flight Safety & Telemetry**: Unified 2 Hz BME280 Lua (`#137` + `#12920` + `bad_reads >= 5` I2C hot-reprobe), 2s Hover → Safe Land → Disarm Kill FSM across GCS/RPi5/ESP32, RC CH7 2 Hz CSV logging, harmonic notch + FFT logging baseline in `configs/ardupilot_6c_mini.param`, safer `RC6` flight-mode layout (`STABILIZE` / `ALT_HOLD` / `LOITER`), and dual-compass setup.
