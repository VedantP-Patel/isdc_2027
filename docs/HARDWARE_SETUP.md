# Hardware Setup & Multi-Link Guide (GCS + Pi 4B/5 + Pixhawk 6C Mini + SiK)

## Supported Drone Connection Paths (`AUTO` Enabled by Default)

`isdc-gcs.exe` runs in **`AUTO` mode** by default (`--link-mode auto`) and simultaneously monitors all transports, OR lets you override port, baud (`1200`–`3,000,000`), TCP host, UDP port, and stream rates in **Settings -> Drone Telemetry & RPi Link**:

| Topology | Air Wiring / Device | Laptop GCS Setting (`isdc-gcs.exe`) | Typical Rate / Baud |
| :--- | :--- | :--- | :--- |
| **1. SiK Dongle -> Pixhawk `TELEM1/2/3`** | Air SiK on `TELEM1` (`SERIAL1_BAUD=57`), Ground SiK in laptop USB | **`AUTO`** or `Serial COMx @ 57600` (or `115200` / `230400`) | `57600` (`SiK 5Hz` stream) |
| **2. Direct USB-C -> Pixhawk** | USB-C cable from Pixhawk 6C Mini to Windows laptop | **`AUTO`** or `Serial COMx @ 115200` (supports up to `1500000`) | `115200` (`Full 15Hz` stream) |
| **3. Pixhawk `TELEM2` -> Pi -> Wi-Fi/LAN** | Pi `/dev/serial0` or `/dev/ttyAMA0` (`921600`) + `hardware.launch.py` | **`AUTO`** (LAN `"ISDC_HELLO"` discovery) or `UDP :14550` / `TCP <pi_ip>:5760` | `921600` FC / `15Hz` LAN |
| **4. Direct USB-C -> Pi -> Wi-Fi/LAN** | USB-C from Pixhawk to Pi (`/dev/ttyACM0`) + `fcu_url:=auto` | **`AUTO`** or `RPi Host = <pi_ip>` (`14550` + `:5600/:5601`) | `115200` ACM / `15Hz` LAN |
| **5. Dual Failover (SiK + Pi Wi-Fi)** | Both SiK Dongle (`COMx`) AND RPi Wi-Fi active | Keep `AUTO` or `Serial + UDP :14550` listening together | Auto-selects active link |
| **6. WSL2 Ubuntu ROS 2 + Dongle** | Pass Windows USB into WSL2 via `usbipd attach --wsl --busid <ID>` | Inside WSL2: `fcu_url:=auto` or `scripts/diagnose_drone_link.py` | Auto-probes `57.6k..921.6k` |

---

## Troubleshooting SiK Dongle Not Connecting
1. **Close Mission Planner / QGroundControl:** Windows locks each `COMx` exclusively to one app. If another GCS is open, **Settings** and **Bench & Logs** display `COMx busy (Access Denied)`.
2. **Check Ground & Air SiK LEDs:**
   - **Solid green** = RF link paired; if still 0 telemetry packets, check **`TELEM1` TX->RX crossover** and `SERIAL1_BAUD` (`57` = `57600`, `115` = `115200`) in [`configs/ardupilot_6c_mini.param`](file:///home/vedan/isdc_2027/configs/ardupilot_6c_mini.param).
   - **Blinking green/red** = Air and Ground SiK radios are not paired (`NETID`, `MIN_FREQ`, `MAX_FREQ`, `AIR_SPEED` mismatch) or air Pixhawk isn't powering `TELEM1`. If `RADIO_STATUS` arrives in GCS, the banner reports `SiK Ground USB OK — waiting for Air Radio / Pixhawk HEARTBEAT`.
3. **MAVLink v1 vs v2 & Stream Rates:** `isdc-gcs` accepts both MAVLink `v1` (`0xFE`) and `v2` (`0xFD`) frames and automatically sends passive `1 Hz` GCS `HEARTBEAT` + `REQUEST_DATA_STREAM` (toggleable via **Silent RX**).
4. **Run CLI Diagnostics (Linux / Pi / WSL2):**
   ```bash
   python3 /home/vedan/isdc_2027/scripts/diagnose_drone_link.py
   ```

---

## Companion Computer Launch & Boot Auto-Start (`Raspberry Pi 4B / 5`, Headless)
- **Zero-Touch Boot Service (`systemd: isdc-companion.service`):**
  - Run `bash /home/vedan/isdc_2027/scripts/install_rpi5_autostart.sh` once on the Pi to install `isdc-companion.service`, disable Wi-Fi power saving (`wifi.powersave = 2`), disable USB camera autosuspend (`usbcore.autosuspend=-1` + udev), and cap `journald` to `80M`.
  - Mode & defaults live in `/etc/isdc/companion.env` (`ISDC_MODE=auto`, `SINGLE_CAMERA_ROLE=front`, `AUTO_EXECUTE=false`, `CAM_W=640`, `CAM_H=480`, `CAM_FPS=15`).
  - Automatically runs `ros2 launch mars_autonomy hardware.launch.py` if ROS 2 is installed, or falls back to zero-dependency `scripts/rpi5_cam_stream.py` (native V4L2 `mmap` MJPG + CSI `rpicam-vid` + `comp_id = 191` RPi health telemetry) on Debian Trixie.
- **Auto-detect FCU port, baud (`57.6k..921.6k`), CSI/USB Camera, and Laptop GCS IP:**
  ```bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=/home/vedan/isdc_2027/configs/fastdds_pi4b_shm.xml
  ros2 launch mars_autonomy hardware.launch.py companion_mode:=auto single_camera_role:=front
  ```
- **Live Camera Resolution / FPS / Quality & LAN Check (`isdc-gcs.exe`):**
  - In **Settings -> Drone Telemetry & RPi Link**, click **`LAN / Hotspot RPi`** or **`Scan LAN`** to discover the Pi across dynamic hotspot IP changes, toggle **`Auto (Hide CAM 2 if offline) | 1-Cam Focus | Dual`**, or click the resolution/FPS readout in HUD / Settings to change Pi camera resolution & FPS live mid-stream.
  - Headless camera CLI check: `isdc-gcs.exe --verify-cam` (or `--set-cam 1280x720@15`).
- **Build Pi Packages:** `make build-pi`

## Spotter & RPi 5 Kill Switch Architecture (`firmware/` + `scripts/isdc_lora_kill.py`)
- **Ground Spotter TX (`firmware/esp32-kill-tx`):** Supports both classic ESP32 (`ESP-WROOM-32`) and ESP32-S3 under Core 2.x/3.x; auto-probes SX1278 (`433.2 MHz`), SX1262 (`865.2 MHz`), and gracefully falls back to USB-Serial JSON + Wi-Fi UDP `:14555` broadcast with NVS `boot_epoch` + `seq_nonce` anti-replay and AES-128 ECB encryption.
- **Airborne RPi 5 RX + Pixhawk UART (`scripts/isdc_lora_kill.py`):** Runs inside `isdc-companion.service`, enables SPI0 (`dtparam=spi=on`, `dtoverlay=spi0-1cs`, SX1278 `CS=GPIO8 / RST=GPIO25` @ `433.2 MHz`), listens on UDP `:14555`, and bridges Pixhawk GPIO14/15 `/dev/ttyAMA0` (`dtparam=uart0=on`, auto-bauding `57.6k..921.6k`).
- **Safe-Land-Then-Disarm Policy:** Triggering Kill (`GPIO4`, Spotter UI/Serial `KILL`, or LoRa RX) commands `MAV_CMD_DO_SET_MODE` (`LAND = 9`), monitors `EXTENDED_SYS_STATE.landed_state == ON_GROUND`, and then disarms cleanly (`MAV_CMD_COMPONENT_ARM_DISARM`). Dedicated Hard Force Cut (`21196`) remains separate in **Settings**. CLI check: `isdc-gcs.exe --verify-kill --serial COM19 --baud 115200`.

---

## External I2C BME280 on Pixhawk 6C Mini -> ISDC GCS
- **Wiring (Pixhawk 6C Mini I2C port):** `VCC -> 3.3V` *(verify onboard regulator if connecting to 5V pin)*, `GND -> GND`, `SCL -> SCL`, `SDA -> SDA` (`0x76` or `0x77`).
- **Mode A — Native ArduPilot Driver (Zero Lua, Pressure + Temperature only):**
  - Set `BARO_EXT_BUS = -1`, `BARO_PROBE_EXT = 2` (`AP_Baro_BMP280`), `BARO_PRIMARY = 0`, and `SR*_RAW_SENS = 2` (included in [`configs/ardupilot_6c_mini.param`](file:///home/vedan/isdc_2027/configs/ardupilot_6c_mini.param)), then reboot.
  - Streams `SCALED_PRESSURE2` (`#137`) live to `isdc-gcs` (`BARO2 <T>°C • <P>hPa`), alongside internal MS5611 `Baro1 (#29)`. ArduPilot's native `AP_Baro_BMP280` does not read BME280 relative humidity.
- **Mode B — Full Temperature + Pressure + Relative Humidity (%) via 1-Click GCS MAVFTP (or RPi I2C):**
  - Open `isdc-gcs.exe` -> **Bench & Logs -> Health & Logs** -> **Unlock Bench Writes (Disarmed)** -> click **1-Click Deploy BME280 Humidity Lua -> Pixhawk SD (MAVFTP)**, then click **Reboot FC** *(or run `python3 scripts/deploy_bme280_lua.py --serial COM19 --reboot`)*.
  - Automatically backs up Pixhawk parameters to `fc_backup_<epoch>.param`, uploads [`configs/ardupilot_scripts/bme280_atmo.lua`](file:///home/vedan/isdc_2027/configs/ardupilot_scripts/bme280_atmo.lua) to `APM/scripts/bme280_atmo.lua`, keeps **`BARO_PROBE_EXT = 2`** (so BOTH Baro 1 & Baro 2 stay active natively in ArduPilot) and sets **`SCR_ENABLE = 1`**, scans I2C buses `0..3` (`0x76`/`0x77`), streams `hum_pct`, and verifies Chip ID (`0x60` BME280 vs `0x58` BMP280 clone publishing `100%` sentinel).
  - Alternatively, wiring BME280 to Raspberry Pi 5 `/dev/i2c-1` (`GPIO 2/3`) is auto-detected by `gcs_telemetry_bridge.py` (`use_rpi_bme280:=true`).
