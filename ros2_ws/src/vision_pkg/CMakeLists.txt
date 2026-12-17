cmake_minimum_required(VERSION 3.20)
project(vision_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(vision_core SHARED
  src/core/optical_flow_estimators.cpp
)
target_include_directories(vision_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(downward_vision_component SHARED
  src/nodes/downward_vision_node.cpp
)
target_include_directories(downward_vision_component PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(downward_vision_component PUBLIC
  vision_core
  cv_bridge::cv_bridge
  ${drone_interfaces_TARGETS}
  Eigen3::Eigen
  ${geometry_msgs_TARGETS}
  image_geometry::image_geometry
  ${nav_msgs_TARGETS}
  ${OpenCV_LIBRARIES}
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

rclcpp_components_register_node(downward_vision_component
  PLUGIN "vision_pkg::DownwardVisionNode"
  EXECUTABLE downward_vision_node
)

install(TARGETS vision_core downward_vision_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_optical_flow_agl test/test_optical_flow_agl.cpp)
  target_include_directories(test_optical_flow_agl PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_optical_flow_agl vision_core)
endif()

ament_package()
