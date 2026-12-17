# autopilot_bridge_pkg

Hardware Abstraction Layer (HAL) translating ROS 2 `autonomous_drone_ws` commands, visual odometry, landing targets, and monocular pseudo-scans to **Holybro Pixhawk 6C Mini** firmware stacks.

## Nodes

### 1. `ardupilot_mavros_bridge` (`src/ardupilot_mavros_bridge.cpp`)
- **Subscribes:** `/cmd_vel` (Body FLU), `/odom`, `/landing_target`, `/visual_odom`, `/mono_scan`, `/mavros/extended_state`, `/mavros/distance_sensor/rangefinder_pub`
- **Publishes:** `/mavros/setpoint_velocity/cmd_vel` (World ENU at 20 Hz; uses `GUIDED` + `EK3_SRC1_POSXY=6` when `gps_denied:=true`), `/mavros/landing_target/raw`, `/mavros/vision_pose/pose` (with finite/unit-quaternion guards), `/mavros/obstacle/send` (`sensor_msgs/LaserScan` → `MAVLink OBSTACLE_DISTANCE` emitting `NaN` for invalid rays), `/rangefinder`, `/land_detected`
- **Configs:** `config/mavros_6c_mini.yaml` (enables `obstacle_distance` & `distance_sensor` plugins), `config/ardupilot_6c_mini.param` (`PRX1_TYPE,2`, `AVOID_ENABLE,2`, `AVOID_BEHAVE,0`, `AVOID_MARGIN,1.2`, `EK3_SRC1_POSXY,6` VIO support)

### 2. `px4_offboard_bridge` (`src/px4_offboard_bridge.cpp`)
- *(Built automatically when `px4_msgs` is available in the workspace)*
- **Subscribes:** `/cmd_vel` (Body FLU), `/landing_target`, `/visual_odom`, `/mono_scan`, `/fmu/out/vehicle_odometry`, `/fmu/out/vehicle_land_detected`, *(optional)* `/fmu/out/distance_sensor`
- **Publishes:** `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint` (NED), `/fmu/in/landing_target_pose`, `/fmu/in/vehicle_visual_odometry` (validated quaternion & variances when `relay_visual_odom:=true`), `/fmu/in/obstacle_distance` (`CP_DIST` Collision Prevention relay), *(optional)* `/rangefinder`, `/odom`, `/land_detected`
