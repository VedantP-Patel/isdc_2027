# ISDC 2027 Science Mission Workspace

Unified real-hardware-first stack for **ISDC 2027** (Aerospace Science & Autonomous/Assisted Flight, excluding Solar Panel Cleaning).

## Directory Layout

- `configs/` — Single-source-of-truth mission YAML (`isdc_science_mission.yaml`), ArduCopter Pixhawk 6C Mini parameters (`ardupilot_6c_mini.param`), MAVROS config (`mavros_6c_mini.yaml`), and Pi 4B FastDDS SHM profile.
- `ros2_ws/` — Lean 5-package ROS 2 Lyrical autonomy/telemetry stack (`drone_interfaces`, `drone_common`, `vision_pkg`, `autopilot_bridge_pkg`, `isdc_science_pkg`).
- `gcs/` — Windows native Rust WGPU/egui Tactical GCS (`isdc-gcs.exe`) + offline Bengaluru DSU map tiles + 15-min post-flight Science Report Exporter (`gcs/exporter/`).
- `firmware/` — Anti-replay IN865 (`865.2 MHz`) ESP32-S3 SX1262 LoRa Spotter Kill Switch (`esp32-kill-tx` & `esp32-kill-rx`).

## Quick Start

### 1. Run Simulation + Gazebo Sproscape Arena (Linux / WSL)
```bash
source /opt/ros/lyrical/setup.bash
source /home/vedan/isdc_2027/ros2_ws/install/setup.bash
ros2 launch isdc_science_pkg isdc_sproscape_sim.launch.py auto_execute:=true
```

### 2. Launch Windows Ground Control Station
```powershell
powershell.exe -ExecutionPolicy Bypass -File .\gcs\build_and_run_win.ps1 -BenchMode
```
Stream endpoints received automatically:
- **MAVLink v2 UDP**: `:14550`
- **Front FPV Camera**: `:5600` (`"ISDC"` chunked JPEG)
- **Downward Nadir Camera + Cone/Ring Boxes**: `:5601` (`"ISDC"` chunked JPEG + JSON)

### 3. Deploy on Real Raspberry Pi 4B + Pixhawk 6C Mini
- Competition Manual-Assist (zero `/cmd_vel` writes):
  `ros2 launch isdc_science_pkg isdc_pi4b_manual.launch.py gcs_host:=<LAPTOP_IP>`
- Autonomous Field Practice:
  `ros2 launch isdc_science_pkg isdc_pi4b_auto.launch.py gcs_host:=<LAPTOP_IP>`
