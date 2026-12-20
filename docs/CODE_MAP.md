# Code Map (`isdc_2027`)

A 1-page guide to where every responsibility lives across the repository.

## 1. `ros2_ws/src/mars_autonomy/` (Pi 4B / Pi 5 Portable C++17 Package)

| Layer | File | Responsibility |
|---|---|---|
| **Core Math** | [`core/math_projection.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/math_projection.hpp) | Quaternions, ENU->FLU velocity transform, pinhole nadir & front IPM |
| **Core Safety** | [`core/altitude_safety.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/altitude_safety.hpp) | `HomeDatumEstimator`, `TouchdownDetector`, `23 ft` ceiling clamp, signed terrain `computeSafeTargetZ` |
| **Core Planner** | [`core/coverage_planner.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/coverage_planner.hpp) | `PolygonSearchPlanner` (non-square coverage + ray-cast geofence) & `VisitedMarkMemory` |
| **Core Tracker** | [`core/marker_tracker.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/marker_tracker.hpp) | `WorldTrackTable<16>` temporal persistence |
| **Core FSM** | [`core/mission_fsm.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/core/mission_fsm.hpp) | Pure ROS-free `MissionControllerFsm` |
| **Vision** | [`vision/marker_classifier.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/marker_classifier.hpp) | Single-pass integer RGB/BGR classifier + metric size gate |
| **Vision** | [`vision/terrain_flow_agl.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/terrain_flow_agl.hpp) | Signed `16`-pt downward PyrLK `terrain_z` estimator |
| **Vision** | [`vision/obstacle_flow_ttc.hpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/obstacle_flow_ttc.hpp) | `3`-sector (`Left`/`Center`/`Right`) front PyrLK TTC & `steer_bias` |
| **Node** | [`src/nodes/hover_safety_node.cpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/src/nodes/hover_safety_node.cpp) | Minimal takeoff -> hover -> touchdown sanity node |
| **Node** | [`src/nodes/perception_node.cpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/src/nodes/perception_node.cpp) | Publishes `/science/detections`, `/science/discovered_marks`, `/terrain_status`, `/science/flow_status` |
| **Node** | [`src/nodes/mission_node.cpp`](file:///home/vedan/isdc_2027/ros2_ws/src/mars_autonomy/src/nodes/mission_node.cpp) | Wraps `MissionControllerFsm`, publishes `/cmd_vel`, `/science/mission_status`, `/science/vision_mode` |

## 2. `ros2_ws/src/sim_testbed/` (Gazebo Harmonic Testbed)
- `scripts/generate_mars_world.py`: Generates organic `.stl` non-square terrain (`sproscape_organic.sdf`) + mission YAML (`isdc_organic_mission.yaml`).
- `scripts/gcs_telemetry_bridge.py`: Streams MAVLink v2 (`:14550`) + `"ISDC"` chunked JPEG (`:5600`, `:5601`) + exports HTML/MD/JSON science reports.
- `src/sim_twist_relay.cpp`: Relays `TwistStamped /cmd_vel` -> `Twist /gz_cmd_vel`.
