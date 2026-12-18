# Contributing to ISDC 2027

## Code Organization Rules
- **Pure logic in headers (`include/mars_autonomy/{core,vision}/`)**: Keep math, state machines, planners, trackers, and classifiers decoupled from ROS 2 pub/sub so every module has direct GTest coverage without needing Gazebo.
- **Zero dynamic allocation in `20 Hz` / camera callbacks**: Pre-allocate `cv::Mat`, `std::array`, and ROS message buffers in constructors.
- **Cross-distro ROS 2 portability**: Use `mars_autonomy/compat.hpp`, `mars_autonomy/cv_compat.hpp`, and `link_ros_pkg()` in `CMakeLists.txt` so builds succeed identically on Ubuntu 22.04 Humble, 24.04 Jazzy, and 26.04 Lyrical.

## Pre-Commit Checklist
1. Format C++ and Rust code:
   ```bash
   make fmt
   cd gcs && cargo fmt --check
   ```
2. Run all unit tests:
   ```bash
   make build-pi
   make test
   ```
3. If modifying `sim_testbed` or `mars_autonomy` flight control, verify in isolated Gazebo (`ROS_DOMAIN_ID` + `GZ_PARTITION`) before committing.
