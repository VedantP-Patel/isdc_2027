cmake_minimum_required(VERSION 3.16)
project(mars_autonomy)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Cross-distro helper: uses modern *_TARGETS on 24.04/26.04 and falls back cleanly on 22.04 Humble.
function(link_ros_pkg target pkg)
  if(DEFINED ${pkg}_TARGETS)
    target_link_libraries(${target} PUBLIC ${${pkg}_TARGETS})
  elseif(TARGET ${pkg}::${pkg})
    target_link_libraries(${target} PUBLIC ${pkg}::${pkg})
  elseif(COMMAND ament_target_dependencies)
    ament_target_dependencies(${target} ${pkg})
  endif()
endfunction()

# --- Node 1: Minimal Takeoff / Hover / Touchdown Sanity Node ---
add_executable(hover_safety_node src/nodes/hover_safety_node.cpp)
target_include_directories(hover_safety_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
link_ros_pkg(hover_safety_node rclcpp)
link_ros_pkg(hover_safety_node geometry_msgs)
link_ros_pkg(hover_safety_node nav_msgs)

# --- Node 2: Zero-Alloc Dual-Cam Perception (Markers + Terrain AGL + Front TTC) ---
add_executable(perception_node src/nodes/perception_node.cpp)
target_include_directories(perception_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
link_ros_pkg(perception_node rclcpp)
link_ros_pkg(perception_node cv_bridge)
link_ros_pkg(perception_node drone_interfaces)
link_ros_pkg(perception_node nav_msgs)
link_ros_pkg(perception_node sensor_msgs)
link_ros_pkg(perception_node std_msgs)
target_link_libraries(perception_node PUBLIC ${OpenCV_LIBRARIES})

# --- Node 3: Autonomous Mission Navigator (Polygon Coverage + Non-Zero Datum + Avoidance) ---
add_executable(mission_node src/nodes/mission_node.cpp)
target_include_directories(mission_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
link_ros_pkg(mission_node rclcpp)
link_ros_pkg(mission_node drone_interfaces)
link_ros_pkg(mission_node geometry_msgs)
link_ros_pkg(mission_node nav_msgs)
link_ros_pkg(mission_node sensor_msgs)
link_ros_pkg(mission_node std_msgs)
find_package(mavros_msgs QUIET)
if(mavros_msgs_FOUND)
  if(DEFINED mavros_msgs_TARGETS)
    target_link_libraries(mission_node PUBLIC ${mavros_msgs_TARGETS})
  else()
    ament_target_dependencies(mission_node mavros_msgs)
  endif()
endif()

install(TARGETS
  hover_safety_node
  perception_node
  mission_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/rpi_camera_backend.py
  scripts/dual_camera_v4l2_node.py
  scripts/gcs_telemetry_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_math_and_safety test/test_math_and_safety.cpp)
  target_include_directories(test_math_and_safety PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(test_math_and_safety cv_bridge::cv_bridge ${OpenCV_LIBRARIES})

  ament_add_gtest(test_planner_and_vision test/test_planner_and_vision.cpp)
  target_include_directories(test_planner_and_vision PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(test_planner_and_vision ${OpenCV_LIBRARIES})

  ament_add_gtest(test_mission_fsm test/test_mission_fsm.cpp)
  target_include_directories(test_mission_fsm PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
endif()

ament_package()
