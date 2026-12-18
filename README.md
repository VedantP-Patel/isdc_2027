# ISDC 2027 Science Mission Workspace

Hardware-first, stage-by-stage ROS 2 + Rust WGPU Ground Control Station + ESP32 LoRa stack for **ISDC 2027** (Martian Science Exploration & Sensor Deployment, excluding Solar Panel Cleaning).

## Repository Layout

- `configs/` — Mission & hardware configs (`isdc_science_mission.yaml`, `isdc_minecraft_mission.yaml`, `ardupilot_6c_mini.param`, `mavros_6c_mini.yaml`, `fastdds_pi4b_shm.xml`).
- `ros2_ws/src/` — Modular 3-package ROS 2 workspace (Ubuntu 22.04 Humble / 24.04 Jazzy / 26.04 Lyrical):
  - `drone_interfaces/` — Custom ROS 2 messages (`Detections`, `WorldObjects`, `TerrainStatus`, `IsdcMissionStatus`, `FlowStatus`, `MonoScan`, `AtmosphereSample`, `MissionState`).
  - `mars_autonomy/` — Headless flight & vision stack (`include/mars_autonomy/{core,vision}/`, `src/`, `config/`, `launch/`, `test/`). Zero Gazebo build dependencies so Raspberry Pi 4B / Pi 5 builds cleanly.
  - `sim_testbed/` — Gazebo Harmonic Sproscape worlds (`sproscape_mars.sdf`, `1.5 m` voxel `sproscape_minecraft.sdf`), procedural terrain generator (`generate_sproscape_world.py`), `sim_twist_relay`, and `isdc_gcs_bridge.py`.
- `gcs/` — Native Windows Rust WGPU/egui Ground Control Station (`isdc-gcs.exe`, 1-pass direct live dual-cam HUD) + post-flight Science Report Exporter (`gcs/exporter/`).
- `firmware/` — Anti-replay IN865 (`865.2 MHz`) ESP32-S3 SX1262 LoRa Spotter Kill Switch (`esp32-kill-tx`, `esp32-kill-rx`).
- `docs/` — Hardware wiring & field setup guides (`docs/HARDWARE_SETUP.md`).

## Quick Start

### 1. Build & Test (Single Command)
```bash
make build-sim
make test          # Runs ROS 2 GTests + Python exporter & world generator checks
```

For headless Raspberry Pi 4B / Pi 5 builds (skips Gazebo `sim_testbed`):
```bash
make build-pi
```

### 2. Run Stage 2 Autonomous Marker Finder in Gazebo
```bash
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
ros2 launch mars_autonomy stage2_sim.launch.py world:=minecraft target_altitudes_ft:="[10.0, 15.0, 20.0]"
```
- **Stage 1** (`stage1_sim.launch.py`): Vertical takeoff -> hover (`10.0 ft`) -> land + `23.0 ft` ceiling guard.
- **Stage 2** (`stage2_sim.launch.py`): Comfortable-altitude (`14.0 ft`) spiral marker search + `16`-pt PyrLK `/terrain_status` + `1..N` user-fed altitude sampling + white `drop_ring` lock + Home landing.

### 3. Launch Windows Ground Control Station
Run `Launch_ISDC_2027_GCS.bat` from `C:\D Folder\Projects\isdc_2027_win` (or build with `cargo build --release --bin isdc-gcs`).
- **MAVLink v2 UDP**: `:14550`
- **Front Camera (`Cam 1`)**: `:5600` (`"ISDC"` chunked JPEG)
- **Downward Camera (`Cam 2`) + Detection Boxes**: `:5601` (`"ISDC"` chunked JPEG + JSON)
