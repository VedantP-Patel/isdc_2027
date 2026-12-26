# ISDC 2027 Science Mission Workspace

Hardware-first, stage-by-stage ROS 2 + Rust WGPU Ground Control Station + ESP32 LoRa stack for **ISDC 2027** (Martian Science Exploration & Sensor Deployment, excluding Solar Panel Cleaning).

## Repository Layout

- `configs/` — Mission & hardware configs (`isdc_organic_mission.yaml`, `isdc_minecraft_mission.yaml`, `ardupilot_6c_mini.param`, `mavros_6c_mini.yaml`, `fastdds_pi4b_shm.xml`).
- `ros2_ws/src/` — Modular 3-package ROS 2 workspace (Ubuntu 22.04 Humble / 24.04 Jazzy / 26.04 Lyrical):
  - `drone_interfaces/` — Custom ROS 2 messages (`Detections`, `WorldObjects`, `TerrainStatus`, `IsdcMissionStatus`, `FlowStatus`, `AtmosphereSample`).
  - `mars_autonomy/` — Headless flight & vision stack (`include/mars_autonomy/{core,vision}/`, `src/nodes/`, `config/`, `launch/`, `test/`). Zero Gazebo build dependencies so Raspberry Pi 4B / Pi 5 builds cleanly.
  - `sim_testbed/` — Gazebo Harmonic Sproscape worlds (`sproscape_organic.sdf` with non-square `.stl` terrain, `sproscape_minecraft.sdf`, `sproscape_mars.sdf`), procedural generator (`generate_mars_world.py`), `sim_twist_relay`, and `gcs_telemetry_bridge.py`.
- `gcs/` — Native Windows Rust WGPU/egui Ground Control Station (`isdc-gcs.exe`, 1-pass direct live dual-cam HUD, multi-band LoRa & MAVLink AUTO link manager) + post-flight Science Report Exporter (`gcs/exporter/`).
- `firmware/` — Anti-replay IN865 (`865.2 MHz`) ESP32-S3 SX1262 LoRa Spotter Kill Switch (`esp32-kill-tx`, `esp32-kill-rx`) + sub-GHz CAD RF frequency catcher (`esp32-rf-scanner`).
- `scripts/` — 1-click Windows RPi 5 Desktop Display launcher (`RPi5_Desktop.bat`, `connect_rpi5_display.ps1`, `setup_rpi5_display.sh`), `diagnose_drone_link.py`, and `run_sim_regression.py`.
- `docs/` — Developer onboarding, code map, and hardware wiring guides (`docs/ONBOARDING.md`, `docs/CODE_MAP.md`, `docs/HARDWARE_SETUP.md`).

> **New to this repo?** Start with [`docs/ONBOARDING.md`](docs/ONBOARDING.md) for the full start-to-finish reading order and architecture graph.

## Download & Run (Zero-Config Quick Start)

### Option A — Prebuilt GitHub Releases (Recommended — Zero Build Tools Needed)
Download the matching archive directly from the [GitHub Releases](https://github.com/VedantP-Patel/isdc_2027/releases) page:

- **Windows 10/11 (`isdc-2027-vX.Y.Z-gcs-windows-x64.zip`)**: Static CRT build (no VC++ Redistributable required). Extract anywhere and double-click **`Launch_ISDC_2027_GCS.bat`** (or **`Launch_ISDC_2027_GCS_SafeMode_OpenGL.bat`** on older GPUs). Run **`Setup_Windows_GCS_Prereqs.ps1`** as Administrator once to allow UDP `:14550`, `:5600`, `:5601` through Windows Firewall, or **`Deploy_To_RPi.ps1`** to 1-click update your Raspberry Pi.
- **Android Phone/Tablet (`isdc-2027-vX.Y.Z-gcs-android-arm64.apk`)**: 100% standalone native WGPU GCS APK. Connect your phone/tablet directly via **USB-C OTG** to any telemetry radio (SiK **433 / 868 / 915 MHz**, CP210x, FTDI, CH340), Pixhawk USB-C, or Spotter ESP32, plus direct Wi-Fi Cam1/Cam2 feeds.
- **Ubuntu 22.04 / 24.04 / Linux x64 (`isdc-2027-vX.Y.Z-gcs-linux-x64.tar.gz`)** & **Raspberry Pi / Linux ARM64 (`isdc-2027-vX.Y.Z-gcs-linux-arm64.tar.gz`)**: Extract, run `./install_linux_deps.sh` once, then launch with `./launch_isdc_gcs.sh`.
- **macOS Apple Silicon (`isdc-2027-vX.Y.Z-gcs-macos-arm64.tar.gz`)**: Extract and launch with `./launch_isdc_gcs_mac.sh` (clears Gatekeeper quarantine automatically).
- **Raspberry Pi 4B / Pi 5 Companion (`isdc-2027-vX.Y.Z-rpi-companion.tar.gz` or `.deb`)**: Pre-bundled with `gcs/exporter/` and offline ARM64 Python wheels. Extract on the Pi and run `./setup_companion.sh` (supports `--usb-gadget`), or push from your laptop using `Deploy_To_RPi.ps1` / `deploy_to_rpi.sh`. Self-update anytime via `./check_for_updates.sh --apply`.
- **ESP32 / ESP32-S3 LoRa Firmware (`isdc-2027-vX.Y.Z-esp32-firmware.zip`)**: Pre-built `.bin` images + `Flash_ESP32.ps1` / `flash_esp32.sh`.

#### Versioning & Safe Updates
- Check updates without touching recordings (`isdc_recordings/`), map tiles (`isdc_map_cache/`), or `.env`:
  - Windows: `.\Check_For_Updates.ps1 -Apply`
  - Linux/macOS: `./check_for_updates.sh --apply`
- Maintainers bumping versions across `VERSION`, `CHANGELOG.md`, Rust `gcs/Cargo.toml`, ROS 2 `package.xml`s, and `android-gcs/app/build.gradle.kts`:
  ```bash
  python3 scripts/bump_version.py patch --commit --tag
  git push origin main --follow-tags
  ```

### Option B — Windows Source Clone (`git clone`)
```powershell
git clone https://github.com/VedantP-Patel/isdc_2027.git
cd isdc_2027
```
1. **Launch GCS:** Double-click **`gcs\Build_And_Run_GCS.bat`** (auto-detects Cargo, compiles release `isdc-gcs.exe`, and starts in `AUTO` link discovery mode for Pixhawk/SiK/RPi UDP/USB + Multi-Band LoRa).
2. **Open RPi 5 Desktop (`pi`):** Double-click **`scripts\RPi5_Desktop.bat`** (discovers the Pi IP automatically on any phone hotspot, Wi-Fi, or Ethernet, sets up `xrdp` on first run, and opens Windows Remote Desktop).

### 1. Build & Test ROS 2 (Ubuntu 22.04 / 24.04 / 26.04)
```bash
make build-sim
make test          # Runs ROS 2 GTests + Python exporter & world generator checks
```

For headless Raspberry Pi 4B / Pi 5 builds (skips Gazebo `sim_testbed`):
```bash
make build-pi
```

### 2. Run Autonomous Mission in Gazebo
```bash
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
ros2 launch mars_autonomy sim_organic.launch.py target_altitudes_ft:="[10.0, 15.0, 20.0]"
```
- **Hover Sanity** (`sim_hover.launch.py`): Vertical takeoff -> hover (`10.0 ft`) -> velocity touchdown + `23.0 ft` ceiling guard.
- **Voxel Arena** (`sim_voxel.launch.py`): `1.5 m` Minecraft Martian world with autonomous marker search.
- **Organic Non-Square Arena** (`sim_organic.launch.py`): Non-zero `home_z = 1.5 m` plateau, negative valleys, continuous `.stl` terrain, non-square `PolygonSearchPlanner`, and front optical-flow TTC obstacle avoidance.

See [`docs/CODE_MAP.md`](docs/CODE_MAP.md) for a 1-page module map.

### 3. Launch Windows Ground Control Station
Double-click `gcs\Build_And_Run_GCS.bat` (or `Launch_ISDC_2027_GCS.bat` from `C:\D Folder\Projects\isdc_2027_win`).
- **MAVLink v2 UDP / Serial / TCP**: `:14550` + automatic COM/USB-C/SiK/RPi probing
- **Front Camera (`Cam 1`)**: `:5600` (`"ISDC"` chunked JPEG)
- **Downward Camera (`Cam 2`) + Detection Boxes**: `:5601` (`"ISDC"` chunked JPEG + JSON)
