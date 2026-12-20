# ISDC 2027 System Architecture

```mermaid
flowchart LR
  subgraph AIR["Airborne Stack (Pi 4B / Pi 5 + Pixhawk 6C Mini, or Gazebo Sim)"]
    CAM_D["downward_camera (640x480)"] --> DET["perception_node<br/>(320x240 integer scan + 16-pt PyrLK + Front TTC)"]
    CAM_F["front_camera (640x480)"] --> DET
    ODOM["/odom (Any home_z)"] --> DET
    ODOM --> NAV["mission_node<br/>(MissionControllerFsm + PolygonSearchPlanner)"]
    DET -->|"/science/discovered_marks"| NAV
    DET -->|"/terrain_status"| NAV
    DET -->|"/science/flow_status"| NAV
    NAV -->|"/science/vision_mode (Power Gate)"| DET
    NAV -->|"auto_execute=true -> /cmd_vel"| RELAY["sim_twist_relay (wind) / MAVROS"]
    NAV -->|"/science/deploy_payload"| DROP["sim_payload_dropper.py"]
    DET -->|"/science/detections"| BRIDGE["gcs_telemetry_bridge.py"]
    NAV -->|"/science/mission_status"| BRIDGE
  end

  subgraph GCS["Ground Station (Windows Rust isdc-gcs.exe)"]
    BRIDGE -->|"UDP :14550"| MAV["gcs-autopilot"]
    BRIDGE -->|"UDP :5600/:5601"| VIS["gcs-vision EdgeRpiLink"]
    LORA_TX["esp32-kill-tx (IN865)"] -->|"USB CDC"| LORA_RX["gcs-lora-bridge"]
    MAV --> UI["gcs-ui (1-Pass Direct WGPU HUD)"]
    VIS --> UI
    LORA_RX --> UI
  end

  subgraph KILL["Spotter Kill Switch"]
    LORA_TX <-->|"865.2 MHz AES / BootEpoch"| SW_RX["esp32-kill-rx GPIO5 Relay"]
  end
```

## Safety & Engineering Invariants

1. **Competition Manual-Assist Interlock (`auto_execute:=false`)**: `mission_node` publishes `/science/mission_status` and `/science/vision_mode` without writing `/cmd_vel` when `auto_execute` is `false`.
2. **Hard 25 ft AGL Compliance**: Every fed altitude in `target_altitudes_ft` and `search_agl_ft` is clamped to `<= 23.0 ft` (`7.01 m`), enforced by `clampCeilingVz()` and `computeSafeTargetZ()` (supporting non-zero `home_z` and signed valley `terrain_z`), backed by ArduCopter `FENCE_ALT_MAX=7.2`.
3. **Zero-Alloc Pi 4B/5 Budget & Pixhawk Offload**: `perception_node` pre-allocates `320×240` / `320×144` / `320×120` buffers, classifies `Cone` + `DropRing` in one pixel pass, and gates compute via `/science/vision_mode`. `mission_node` uses Pixhawk 6C Mini's `/mavros/wind_estimation` first (falling back to lightweight `WindEstimator` in sim).
4. **Drop-On-Sight Weight Shedding & Ballistic Center Drop**: `MissionControllerFsm` drops the payload dead-center (`<= 0.06 m` upwind-compensated aim) as soon as `drop_ring` is spotted to shed load early, then resumes `SEARCH_SWEEP` in one continuous pass.
4. **Spotter LoRa Anti-Replay**: NVS `Preferences` `boot_epoch` + monotonic `seq_nonce`, `1500 ms` dead-man fail-safe, instant `0x02` kill relay trigger, and real RF ACK RSSI/SNR reporting.
5. **Direct Live GCS Video**: `gcs-ui` renders `Cam 1` and `Cam 2` in a single WGPU pass directly from live GPU textures (`ChunkAssembler` handles sender restarts cleanly from `seq = 1`).
