# Hardware Setup Guide (Pi 4B/5 + Pixhawk 6C Mini + ESP32 Kill Switch)

## Airborne Stack
- **Companion Computer**: Raspberry Pi 4B or Pi 5 (8 GB RAM, Ubuntu 22.04/24.04 Server 64-bit).
- **Flight Controller**: Pixhawk 6C Mini running ArduCopter (`configs/ardupilot_6c_mini.param`) over `TELEM2` UART (`/dev/serial0:921600`, configured in `configs/mavros_6c_mini.yaml`).
- **FastDDS Profile**: Export `FASTRTPS_DEFAULT_PROFILES_FILE=/home/vedan/isdc_2027/configs/fastdds_pi4b_shm.xml` on the Pi to enable shared-memory transport.
- **Cameras (Zero LiDAR)**:
  - Forward RGB camera (`/camera/front/image_raw`)
  - Downward nadir RGB camera (`/camera/downward/image_raw`, mounted `0.155 m` below CG to clear airframe)

## Build on Raspberry Pi (Headless, No Gazebo)
```bash
make build-pi
```

## Spotter Kill Switch (`firmware/`)
- Flash `firmware/esp32-kill-tx` to the ground Spotter ESP32-S3 SX1262 (connected via USB CDC to the GCS laptop).
- Flash `firmware/esp32-kill-rx` to the airborne ESP32-S3 SX1262 (GPIO5 connected to relay / flight-termination cut).
- Operates on **IN865 (`865.2 MHz`)** with anti-replay `boot_epoch` + monotonic `seq_nonce` and `1500 ms` dead-man failsafe.
