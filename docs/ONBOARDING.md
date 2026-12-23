# Developer Onboarding Guide (`isdc_2027`)

Welcome to **ISDC 2027**! This guide takes you from **minute 0** (building and flying your first autonomous mission in Gazebo) all the way through **every subsystem** in exact reading order so you can understand the entire codebase and make safe changes quickly.

---

## 1. First 15 Minutes (Build, Test & Fly)

1. **Build & Run All ROS 2 + Python Tests:**
   ```bash
   cd /home/vedan/isdc_2027
   make build-sim
   make test
   ```
   *(On a Raspberry Pi 4B / Pi 5 without Gazebo, run `make build-pi` instead.)*

2. **Run the Rust GCS Workspace Tests:**
   ```bash
   make test-gcs
   ```

3. **Fly Your First Autonomous Mission in Gazebo:**
   ```bash
   source /opt/ros/lyrical/setup.bash   # or humble / jazzy on Ubuntu 22.04 / 24.04
   source ros2_ws/install/setup.bash
   ros2 launch mars_autonomy sim_organic.launch.py target_altitudes_ft:="[10.0, 15.0, 20.0]"
   ```
   This spawns the drone on a `1.5 m` elevated plateau (`home_z`), searches a non-square pentagon arena for orange science cones, samples at the requested altitudes (`<= 23.0 ft` safety cap below the `25.0 ft` competition ceiling), locates the `drop_ring`, returns home, and lands.

---

## 2. System & Reading-Order Graph (Start → Finish)

Read the codebase **left-to-right, bottom-to-top** following the dependency arrows:

```mermaid
flowchart LR
    subgraph P1["1. Configs & Contracts"]
        CFG["configs/isdc_organic_mission.yaml<br/>configs/ardupilot_6c_mini.param"]
        MSG["drone_interfaces/msg/*.msg"]
    end

    subgraph P2["2. Pure C++17 Core (mars_autonomy/core)"]
        MATH["math_projection.hpp"] --> ALT["altitude_safety.hpp"]
        MATH --> COV["coverage_planner.hpp"]
        ALT --> FSM["mission_fsm.hpp"]
        COV --> FSM
        TRK["marker_tracker.hpp"] --> FSM
    end

    subgraph P3["3. Vision & Flow (mars_autonomy/vision)"]
        CV["cv_compat.hpp"] --> CLS["marker_classifier.hpp"]
        CV --> TFLOW["terrain_flow_agl.hpp"]
        CV --> OFLOW["obstacle_flow_ttc.hpp"]
    end

    subgraph P4["4. Live ROS 2 Nodes & Bridges (mars_autonomy)"]
        PERC["perception_node.cpp"]
        MISS["mission_node.cpp"]
        HOV["hover_safety_node.cpp"]
        CAM["dual_camera_v4l2_node.py"]
        BRG["gcs_telemetry_bridge.py"]
    end

    subgraph P5["5. Sim Testbed & GCS"]
        SIM["sim_testbed<br/>generate_mars_world.py<br/>sim_twist_relay.cpp"]
        GCS["gcs/crates/<br/>gcs-protocol → gcs-autopilot → gcs-vision → gcs-ui → isdc-gcs"]
        FW["firmware/<br/>esp32-kill-tx / rx"]
    end

    CFG --> MISS
    MSG --> PERC
    MSG --> MISS
    CLS --> PERC
    TFLOW --> PERC
    OFLOW --> PERC
    PERC --> MISS
    FSM --> MISS
    MISS --> SIM
    SIM --> GCS
    FW -. "IN865 Kill Interlock" .-> GCS
```

---

## 3. Step-by-Step Reading Order (Start to Finish)

### Phase 1 — Rules, Hardware & Mission Configs
1. [`docs/HARDWARE_SETUP.md`](HARDWARE_SETUP.md) — Pixhawk 6C Mini, Raspberry Pi 4B/5, dual cameras, and IN865 LoRa kill-switch wiring.
2. [`configs/isdc_organic_mission.yaml`](../configs/isdc_organic_mission.yaml) — Competition ceiling (`25.0 ft` hard DQ, `23.0 ft` auto cap), search polygon, and camera/dropper offsets.
3. [`configs/ardupilot_6c_mini.param`](../configs/ardupilot_6c_mini.param) & [`configs/mavros_6c_mini.yaml`](../configs/mavros_6c_mini.yaml) — Flight controller & MAVROS parameters.

### Phase 2 — ROS 2 Message Contracts (`drone_interfaces`)
Read [`ros2_ws/src/drone_interfaces/README.md`](../ros2_ws/src/drone_interfaces/README.md) and the 8 `.msg` files in `ros2_ws/src/drone_interfaces/msg/`:
- `Detection.msg` / `Detections.msg` — 2D camera detections.
- `WorldObject.msg` / `WorldObjects.msg` — World-frame (`odom`) tracked cones and `drop_ring`.
- `TerrainStatus.msg` — Signed downward optical-flow `terrain_z_m` and true AGL.
- `FlowStatus.msg` — Front 3-sector (`left_ttc`, `center_ttc`, `right_ttc`, `steer_bias`) collision risk.
- `IsdcMissionStatus.msg` & `AtmosphereSample.msg` — High-level FSM phase and BME280 telemetry.

### Phase 3 — Pure C++17 Core (`ros2_ws/src/mars_autonomy/include/mars_autonomy/core/`)
These headers have **zero ROS or Gazebo dependencies** and are all unit-tested on CPU:
1. [`math_projection.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/core/math_projection.hpp) — Quaternions, ENU→FLU velocity transforms, pinhole nadir & front ground projections.
2. [`altitude_safety.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/core/altitude_safety.hpp) — `HomeDatumEstimator` (non-zero `home_z`), `TouchdownDetector`, `23 ft` ceiling clamp, signed terrain `computeSafeTargetZ`.
3. [`coverage_planner.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/core/coverage_planner.hpp) — `PolygonSearchPlanner` (ray-casting `isInside()` + boustrophedon sweep) and `VisitedMarkMemory`.
4. [`marker_tracker.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/core/marker_tracker.hpp) — Fixed-size `WorldTrackTable<16>` temporal persistence filter.
5. [`wind_estimator.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/core/wind_estimator.hpp) — Lightweight velocity-residual wind estimator (fallback when Pixhawk 6C Mini `/mavros/wind_estimation` is absent).
6. [`mission_fsm.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/core/mission_fsm.hpp) — Complete ROS-free `MissionControllerFsm` (`TAKEOFF` → `SEARCH_SWEEP` with drop-on-sight early weight shedding & ballistic center release → `SAMPLE_ZONE` → `RTL_HOME` → `LAND` → `DONE`).

### Phase 4 — Vision & Optical Flow (`ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/`)
1. [`cv_compat.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/cv_compat.hpp) — Cross-distro `cv_bridge` compatibility (Ubuntu 22/24/26).
2. [`marker_classifier.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/marker_classifier.hpp) — Single-pass integer RGB/BGR cone & drop-ring classifier + AGL metric size gate.
3. [`terrain_flow_agl.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/terrain_flow_agl.hpp) — 16-point downward PyrLK `terrain_z` estimator (supports negative valleys).
4. [`obstacle_flow_ttc.hpp`](../ros2_ws/src/mars_autonomy/include/mars_autonomy/vision/obstacle_flow_ttc.hpp) — 15-point 3-sector front PyrLK Time-To-Collision & `steer_bias`.

### Phase 5 — Live ROS 2 Nodes, Launches & Tests (`ros2_ws/src/mars_autonomy/`)
1. [`src/nodes/hover_safety_node.cpp`](../ros2_ws/src/mars_autonomy/src/nodes/hover_safety_node.cpp) — Simplest node (takeoff → hover → touchdown) to learn the ROS 2 node pattern.
2. [`src/nodes/perception_node.cpp`](../ros2_ws/src/mars_autonomy/src/nodes/perception_node.cpp) — Dual-camera callbacks, phase-gated compute (`/science/vision_mode`), and world-frame tracking.
3. [`src/nodes/mission_node.cpp`](../ros2_ws/src/mars_autonomy/src/nodes/mission_node.cpp) — Thin `20 Hz` loop feeding `MissionControllerFsm`, MAVROS `/mavros/state` guard, and publishing `/cmd_vel`.
4. [`scripts/dual_camera_v4l2_node.py`](../ros2_ws/src/mars_autonomy/scripts/dual_camera_v4l2_node.py) & [`scripts/gcs_telemetry_bridge.py`](../ros2_ws/src/mars_autonomy/scripts/gcs_telemetry_bridge.py) — Lightweight RPi 5 V4L2 camera publisher + unified MAVLink/UDP/LoRa telemetry bridge.
5. `launch/sim_*.launch.py`, `launch/hardware.launch.py`, `config/mission_*.yaml`, and `test/test_*.cpp` — Sim/Pi launch wiring, parameters, and GTest suites.

### Phase 6 — Simulation Testbed (`ros2_ws/src/sim_testbed/`)
1. [`scripts/generate_mars_world.py`](../ros2_ws/src/sim_testbed/scripts/generate_mars_world.py) — Procedural `.stl` organic terrain + tilted rocks + non-square polygon world generator.
2. [`src/sim_twist_relay.cpp`](../ros2_ws/src/sim_testbed/src/sim_twist_relay.cpp) — Bridges `TwistStamped /cmd_vel` to Gazebo `Twist /gz_cmd_vel` with configurable wind disturbance.
3. [`scripts/sim_payload_dropper.py`](../ros2_ws/src/sim_testbed/scripts/sim_payload_dropper.py) — Spawns `aa_battery_payload` in Gazebo on `/science/deploy_payload` and publishes `/science/drop_error_m`.

### Phase 7 — Ground Control Station (`gcs/`)
1. `gcs/crates/gcs-protocol/src/lib.rs` — Wire structs (`NormalizedTelemetry`, `DetectionBoxSet`, `LoraInterlockFrame`, `PowerProfile`).
2. `gcs/crates/gcs-autopilot/src/` — `mavlink_reader.rs` (UDP telemetry), `param_meta.rs` (parameter catalog), `calibration.rs` (competition write-guard, 6-axis accel solver, `.bin`/`.ulg` parser).
3. `gcs/crates/gcs-vision/src/` — UDP `"ISDC"` frame reassembly (`edge_rx.rs`), optical loupe, flight recorder (`recorder.rs`).
4. `gcs/crates/gcs-ui/src/` — `hud_shader.rs` (WGPU shader), `widgets.rs` (Bento cards & docks), `mission_geo.rs` (survey/QGC export), `tabs/{hud,map,bench_logs,settings}.rs`, and `lib.rs` (`GcsApp`).
5. `gcs/crates/isdc-gcs/src/main.rs` — Binary entrypoint & thread orchestration.
6. `gcs/exporter/` — Python post-flight science report & battery analyzer (`mission_exporter.py`, `battery.py`).

### Phase 8 — Hardware Kill Switch (`firmware/`)
1. [`firmware/esp32-kill-tx/src/main.cpp`](../firmware/esp32-kill-tx/src/main.cpp) & [`firmware/esp32-kill-rx/src/main.cpp`](../firmware/esp32-kill-rx/src/main.cpp) — Anti-replay IN865 (`865.2 MHz`) SX1262 LoRa spotter kill switch.

---

## 4. Quick Reference: Where to Make Your First Change

| Goal | File(s) to Edit | Test Command |
| :--- | :--- | :--- |
| Tune cone HSV/RGB or size gates | `vision/marker_classifier.hpp` + `config/mission_organic.yaml` | `make test` |
| Add/adjust a mission state or safety rule | `core/mission_fsm.hpp` + `test/test_mission_fsm.cpp` | `make test` |
| Change search polygon or altitude list | `config/mission_organic.yaml` or launch args | `ros2 launch mars_autonomy sim_organic.launch.py` |
| Edit a GCS cockpit tab (`HUD`, `MAP`, `LOG`, `CFG`) | `gcs/crates/gcs-ui/src/tabs/*.rs` | `make test-gcs` |
| Change MAVLink/FC safety guard | `gcs/crates/gcs-autopilot/src/calibration.rs` | `make test-gcs` |
