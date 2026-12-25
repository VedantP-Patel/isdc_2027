# Changelog

All notable changes to the **ISDC 2027** stack are documented here. Release tags (`vX.Y.Z`) match the root `VERSION` file.

## [0.3.0] - 2026-12-25
### Added
- **Cross-Platform GitHub Releases (`.github/workflows/release.yml`)**: Automated zero-dependency release bundles for **Windows x64** (static CRT `.exe`, Firewall + CP210x helper, OpenGL fallback), **Linux x86_64** (`ubuntu-22.04` glibc 2.35+, `install_linux_deps.sh`, GPU/dialout wrapper), **macOS arm64**, **Raspberry Pi 4B/5 Companion** (`setup_companion.sh`), **ESP32 Pre-Built Firmware `.bin`s** (`Flash_ESP32.ps1` / `flash_esp32.sh`), and `SHA256SUMS.txt`.
- **Standalone Native Android GCS APK (`isdc-2027-gcs-android-arm64.apk`)**: Full native Rust `eframe` + `wgpu` GCS UI (`HUD`, `MAP`, `LOG`, `CFG`) with Kotlin `UsbManager` OTG Serial bridge supporting **SiK 433 / 868 / 915 MHz**, **Pixhawk USB-C**, **Spotter ESP32 (CP210x)**, and multi-device USB-C OTG hubs.
- **Version Management & Safe Updaters**: Unified `VERSION` source of truth across Rust crates, ROS 2 packages, and Android APK (`isdc-gcs --version` + title badge), maintainer `scripts/bump_version.py`, and end-user `Check_For_Updates.ps1` / `check_for_updates.sh` preserving `isdc_recordings/`, `map_cache/`, `.param` backups, and `/etc/isdc/companion.env`.

### Fixed
- **Flight Safety & Telemetry**: Unified 2 Hz BME280 Lua (`#137` + `#12920` + `bad_reads >= 5` I2C hot-reprobe), 2s Hover → Safe Land → Disarm Kill FSM across GCS/RPi5/ESP32, RC CH7 2 Hz CSV logging, harmonic notch + FFT logging baseline in `configs/ardupilot_6c_mini.param`, safer `RC6` flight-mode layout (`STABILIZE` / `ALT_HOLD` / `LOITER`), and dual-compass setup.
