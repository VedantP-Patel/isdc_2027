# drone_interfaces

Custom ROS 2 message definitions for the ISDC 2027 autonomous drone perception, tracking, terrain estimation, and mission stack.

## Messages

- `Detection.msg` & `Detections.msg`: Single object detection (`id`, `label`, `confidence`, bbox `(x, y, width, height)`, `(center_x, center_y)`, `stamp`) and array wrapper.
- `WorldObject.msg` & `WorldObjects.msg`: World-frame (`odom`) persistent marker entry (`track_id`, `label`, `x_world`, `y_world`, `distance`, `threat_score`, `last_seen`).
- `TerrainStatus.msg`: Downward optical-flow AGL & terrain elevation (`agl_m`, `terrain_z_m`, `slope_pitch_rad`, `slope_roll_rad`, `under_belly_clearance_m`, `safe_to_land`, `confidence`).
- `IsdcMissionStatus.msg`: Mission telemetry (`autonomy_mode`, `phase`, `active_zone_idx`, `agl_m`, `within_25ft_ceiling`, `drop_zone_locked`, `payload_released`, `saved_stills_count`, `status_text`).
- `FlowStatus.msg` & `AtmosphereSample.msg`: Front 3-sector optical-flow TTC (`left_ttc`, `center_ttc`, `right_ttc`, `steer_bias`) and BME280 atmosphere sample.

## Build

```bash
cd /home/vedan/isdc_2027/ros2_ws
colcon build --packages-select drone_interfaces
```
