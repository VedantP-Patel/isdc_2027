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

# --- Stage 1: Minimal Zero-Alloc Takeoff / Hover / Ceiling Guard ---
add_executable(stage1_takeoff_hover src/stage1_takeoff_hover.cpp)
target_include_directories(stage1_takeoff_hover PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
link_ros_pkg(stage1_takeoff_hover rclcpp)
link_ros_pkg(stage1_takeoff_hover geometry_msgs)
link_ros_pkg(stage1_takeoff_hover nav_msgs)

# --- Stage 2A: Power-Optimized Dual-Cam Marker + Sparse PyrLK Terrain Node ---
add_executable(marker_detector_node src/marker_detector_node.cpp)
target_include_directories(marker_detector_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
link_ros_pkg(marker_detector_node rclcpp)
link_ros_pkg(marker_detector_node cv_bridge)
link_ros_pkg(marker_detector_node drone_interfaces)
link_ros_pkg(marker_detector_node nav_msgs)
link_ros_pkg(marker_detector_node sensor_msgs)
link_ros_pkg(marker_detector_node std_msgs)
target_link_libraries(marker_detector_node PUBLIC ${OpenCV_LIBRARIES})

# --- Stage 2B: Comfortable-Altitude Autonomous Marker Finder + Multi-Altitude Sampler ---
add_executable(stage2_autonomous_finder src/stage2_autonomous_finder.cpp)
target_include_directories(stage2_autonomous_finder PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
link_ros_pkg(stage2_autonomous_finder rclcpp)
link_ros_pkg(stage2_autonomous_finder drone_interfaces)
link_ros_pkg(stage2_autonomous_finder geometry_msgs)
link_ros_pkg(stage2_autonomous_finder nav_msgs)
link_ros_pkg(stage2_autonomous_finder std_msgs)

install(TARGETS
  stage1_takeoff_hover
  marker_detector_node
  stage2_autonomous_finder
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

  ament_add_gtest(test_stage1 test/test_stage1.cpp)
  target_include_directories(test_stage1 PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(test_stage1
    cv_bridge::cv_bridge
    ${OpenCV_LIBRARIES}
  )

  ament_add_gtest(test_vision_and_planner test/test_vision_and_planner.cpp)
  target_include_directories(test_vision_and_planner PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
endif()

ament_package()
