# ISDC 2027 System Architecture

```mermaid
flowchart LR
  subgraph AIR["Airborne Node (Pi 4B + Pixhawk 6C Mini / Gazebo Sim)"]
    BME["bme280_sensor_node.py<br/>(/dev/i2c-1 / FluidPressure)"] --> CTRL["isdc_science_controller<br/>(MANUAL_ASSIST / AUTO_GUIDED <=25ft)"]
    DOWN["downward_vision_node<br/>(Optical Flow AGL)"] --> CTRL
    VIS["isdc_vision_node<br/>(9-in Cone + 30cm Ring + Stills)"] --> CTRL
    CTRL -->|"AUTO_GUIDED only"| HAL["ardupilot_mavros_bridge<br/>(Ceiling Clamp + SERVO9)"]
    CTRL --> BRIDGE["isdc_gcs_bridge.py<br/>(MAVLink v2 + ISDC Chunked Cam + Exporter)"]
  end

  subgraph GCS["Ground Station (Windows Native Rust isdc-gcs.exe)"]
    BRIDGE -->|"UDP :14550"| MAV["gcs-autopilot"]
    BRIDGE -->|"UDP :5600/:5601"| CAM["gcs-vision EdgeRpiLink"]
    LORA_TX["esp32-kill-tx (IN865)"] -->|"USB CDC"| LORA_RX["gcs-lora-bridge"]
    MAV --> UI["gcs-ui WGPU HUD"]
    CAM --> UI
    LORA_RX --> UI
  end

  subgraph KILL["Spotter Kill Switch"]
    LORA_TX <-->|"865.2 MHz AES/BootEpoch"| SW_RX["esp32-kill-rx GPIO5 Relay"]
  end
```

## Safety & Competition Invariants
1. **Manual Competition Guarantee (`auto_execute:=false`)**: `isdc_science_controller` creates no `/cmd_vel` publisher and transmits zero movement commands to the Pixhawk.
2. **Hard 25 ft AGL Compliance**: ArduCopter `FENCE_ALT_MAX=7.2`, HAL `max_agl_ceiling_m=7.15`, and `clampAutoAglVelocity` (`23.0 ft`) prevent altitude fence overshoot.
3. **Spotter LoRa Anti-Replay**: NVS `Preferences` `boot_epoch` + monotonic `seq_nonce`, `1500 ms` dead-man fail-safe, instant `0x02` kill relay trigger, and real RF ACK RSSI/SNR reporting.
4. **Honest Disconnect Telemetry**: Disconnected sensors report `valid=False` (ROS 2), `KillSwitchState::Unknown` (LoRa), and `0.0V / NO LINK` (GCS) — zero synthesized data.
