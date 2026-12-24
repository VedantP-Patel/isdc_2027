# Code Map (`isdc_2027`)

A 1-page guide to where every responsibility lives across the repository.

## 1. `ros2_ws/src/mars_autonomy/` (Pi 4B / Pi 5 Portable C++17 Package)

| Layer | File | Responsibility |
|---|---|---|
| **Core Math** | [`core/math_projection.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/math_projection.hpp) | Quaternions, ENU->FLU velocity transform, pinhole nadir & front IPM |
| **Core Safety** | [`core/altitude_safety.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/altitude_safety.hpp) | `HomeDatumEstimator`, `TouchdownDetector`, `23 ft` ceiling clamp, signed terrain `computeSafeTargetZ` |
| **Core Planner** | [`core/coverage_planner.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/coverage_planner.hpp) | `PolygonSearchPlanner` (non-square coverage + ray-cast geofence) & `VisitedMarkMemory` |
| **Core Tracker** | [`core/marker_tracker.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/marker_tracker.hpp) | `WorldTrackTable<16>` temporal persistence |
| **Core Wind** | [`core/wind_estimator.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/wind_estimator.hpp) | Lightweight velocity-residual wind estimator (fallback when Pixhawk EKF3 wind absent) |
| **Core FSM** | [`core/mission_fsm.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/mission_fsm.hpp) | Pure ROS-free `MissionControllerFsm` (drop-on-sight weight shedding + ballistic center drop) |
| **Vision** | [`vision/marker_classifier.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/marker_classifier.hpp) | Single-pass integer RGB/BGR classifier + metric size gate |
| **Vision** | [`vision/terrain_flow_agl.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/terrain_flow_agl.hpp) | Signed `16`-pt downward PyrLK `terrain_z` estimator |
| **Vision** | [`vision/obstacle_flow_ttc.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/obstacle_flow_ttc.hpp) | `3`-sector (`Left`/`Center`/`Right`) front PyrLK TTC & `steer_bias` |
| **Node** | [`src/nodes/hover_safety_node.cpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/src/nodes/hover_safety_node.cpp) | Minimal takeoff -> hover -> touchdown sanity node |
| **Node** | [`src/nodes/perception_node.cpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/src/nodes/perception_node.cpp) | Publishes `/science/detections`, `/science/discovered_marks`, `/terrain_status`, `/science/flow_status`, saves `.jpg` stills |
| **Node** | [`src/nodes/mission_node.cpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/src/nodes/mission_node.cpp) | Wraps `MissionControllerFsm`, reads `/mavros/state`, `/mavros/wind_estimation` (with `WindEstimator` fallback), `/mavros/mission/waypoints`, `/battery`, `/gcs/uploaded_polygon`, publishes `/cmd_vel`, `/science/mission_status`, `/science/deploy_payload` |
| **Bridge / Cam** | [`scripts/rpi_camera_backend.py`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/scripts/rpi_camera_backend.py) | Shared CSI (`Picamera2` / `rpicam-vid`) + non-ISP V4L2 USB (`mmap` MJPG + OpenCV) discovery and live resolution reconfiguration |
| **Bridge / Cam** | [`scripts/gcs_telemetry_bridge.py`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/scripts/gcs_telemetry_bridge.py) | Unified sim & RPi 5 MAVLink (`:14550`, `comp_id=191` RPi health), bound `:5600`/`:5601` chunked JPEG, `12s` peer TTL, live `SET_CAM_CFG` relay, LoRa & report exporter |
| **Bridge / Cam** | [`scripts/dual_camera_v4l2_node.py`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/scripts/dual_camera_v4l2_node.py) | CSI + USB UVC ROS 2 publisher with `single_camera_role`, `3s` hotplug recovery, and runtime `/camera/control` resolution/FPS switching |
| **Bridge / Cam** | [`scripts/isdc_lora_kill.py`](file:///home/vedan/isdc_2027/scripts/isdc_lora_kill.py) | RPi 5 SPI0 SX1278 (`433.2 MHz`) + AES-128 UDP `:14555` kill monitor + non-blocking `/dev/ttyAMA0` Pixhawk Safe-Land-Disarm bridge |
| **Launch** | [`launch/hardware.launch.py`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/launch/hardware.launch.py) | Zero-Gazebo Raspberry Pi 4B/5 launch (`companion_mode:=auto\|camera_only\|flight`, `single_camera_role:=front`, `auto_execute:=false` default) |

## 2. `ros2_ws/src/sim_testbed/` (Gazebo Harmonic Testbed)
- `scripts/generate_mars_world.py`: Generates organic `.stl` non-square terrain (`sproscape_organic.sdf`) + `0.75 m` greedy-merged voxel terrain (`sproscape_minecraft.sdf`) + mission YAMLs.
- `scripts/sim_moving_obstacle.py`: Spawns patrolling `moving_rover` obstacle in Gazebo to stress-test 3-sector TTC avoidance.
- `scripts/sim_payload_dropper.py`: Spawns dynamic `aa_battery_payload` in Gazebo on `/science/deploy_payload`, publishes center miss distance on `/science/drop_error_m`, and streams BME280 `/science/atmosphere`.
- `src/sim_twist_relay.cpp`: Relays `TwistStamped /cmd_vel` -> `Twist /gz_cmd_vel` with configurable wind disturbance (`/sim/wind_vel`).
