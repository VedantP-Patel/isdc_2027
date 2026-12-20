# ISDC 2027 Science Mission Workspace

Hardware-first, stage-by-stage ROS 2 + Rust WGPU Ground Control Station + ESP32 LoRa stack for **ISDC 2027** (Martian Science Exploration & Sensor Deployment, excluding Solar Panel Cleaning).

## Repository Layout

- `configs/` — Mission & hardware configs (`isdc_organic_mission.yaml`, `isdc_minecraft_mission.yaml`, `ardupilot_6c_mini.param`, `mavros_6c_mini.yaml`, `fastdds_pi4b_shm.xml`).
- `ros2_ws/src/` — Modular 3-package ROS 2 workspace (Ubuntu 22.04 Humble / 24.04 Jazzy / 26.04 Lyrical):
  - `drone_interfaces/` — Custom ROS 2 messages (`Detections`, `WorldObjects`, `TerrainStatus`, `IsdcMissionStatus`, `FlowStatus`, `AtmosphereSample`).
  - `mars_autonomy/` — Headless flight & vision stack (`include/mars_autonomy/{core,vision}/`, `src/nodes/`, `config/`, `launch/`, `test/`). Zero Gazebo build dependencies so Raspberry Pi 4B / Pi 5 builds cleanly.
  - `sim_testbed/` — Gazebo Harmonic Sproscape worlds (`sproscape_organic.sdf` with non-square `.stl` terrain, `sproscape_minecraft.sdf`, `sproscape_mars.sdf`), procedural generator (`generate_mars_world.py`), `sim_twist_relay`, and `gcs_telemetry_bridge.py`.
- `gcs/` — Native Windows Rust WGPU/egui Ground Control Station (`isdc-gcs.exe`, 1-pass direct live dual-cam HUD) + post-flight Science Report Exporter (`gcs/exporter/`).
- `firmware/` — Anti-replay IN865 (`865.2 MHz`) ESP32-S3 SX1262 LoRa Spotter Kill Switch (`esp32-kill-tx`, `esp32-kill-rx`).
- `docs/` — Developer onboarding, code map, and hardware wiring guides (`docs/ONBOARDING.md`, `docs/CODE_MAP.md`, `docs/HARDWARE_SETUP.md`).

> **New to this repo?** Start with [`docs/ONBOARDING.md`](docs/ONBOARDING.md) for the full start-to-finish reading order and architecture graph.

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
Run `Launch_ISDC_2027_GCS.bat` from `C:\D Folder\Projects\isdc_2027_win` (or build with `cargo build --release --bin isdc-gcs`).
- **MAVLink v2 UDP**: `:14550`
- **Front Camera (`Cam 1`)**: `:5600` (`"ISDC"` chunked JPEG)
- **Downward Camera (`Cam 2`) + Detection Boxes**: `:5601` (`"ISDC"` chunked JPEG + JSON)
