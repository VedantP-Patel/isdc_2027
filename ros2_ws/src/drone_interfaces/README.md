# drone_interfaces

Custom ROS 2 message definitions for the autonomous drone perception, tracking, monocular pseudo-scan, world model, and mission stack.

## Messages

### `Detection.msg` & `Detections.msg`
Single object detection (`id`, `label`, `confidence`, bbox `(x, y, width, height)`, `(center_x, center_y)`, `stamp`) and array wrapper `Detections.msg`.

### `TrackedObject.msg` & `TrackedObjects.msg`
Kalman-filtered & Hungarian-matched object (`track_id`, `label`, `confidence`, bbox, center, `(velocity_x, velocity_y)`, `estimated_distance`, `threat_score`).

### `FlowStatus.msg`
Monocular front optical-flow metrics:
- `float32 left_ttc`, `center_ttc`, `right_ttc`
- `float32 steer_bias`, `center_distance_est`
- `bool obstacle_looming`, `bool texture_dropout`, `builtin_interfaces/Time stamp`

### `MonoScan.msg`
24-ray horizontal monocular pseudo-LiDAR range strip (`std_msgs/Header header`, `angle_min`, `angle_increment`, `range_max`, `float32[] ranges`, `bool[] valid`) fused from optical-flow motion stereo, ground-plane projection, and optional ONNX depth.

### `WorldObject.msg` & `WorldObjects.msg`
World-frame (`odom`) object memory entry (`track_id`, `label`, `x_world`, `y_world`, `distance`, `velocity_x`, `velocity_y`, `threat_score`, `last_seen`).

### `MissionState.msg`
Mission telemetry (`state`, `current_waypoint_idx`, `geometry_msgs/Point current_target`, `battery_percent`, `failsafe_active`).

## Build

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces
```
