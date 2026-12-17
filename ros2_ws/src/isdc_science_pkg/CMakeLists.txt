cmake_minimum_required(VERSION 3.20)
project(isdc_science_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(drone_common REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(isdc_science_core SHARED
  src/science_core.cpp
)
target_include_directories(isdc_science_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(isdc_science_core PUBLIC
  Eigen3::Eigen
  ${OpenCV_LIBRARIES}
)

add_executable(isdc_vision_node src/isdc_vision_node.cpp)
target_link_libraries(isdc_vision_node PUBLIC
  isdc_science_core
  cv_bridge::cv_bridge
  ${drone_interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${OpenCV_LIBRARIES}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

add_executable(isdc_science_controller src/isdc_science_controller.cpp)
target_link_libraries(isdc_science_controller PUBLIC
  isdc_science_core
  ${drone_interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

add_executable(sim_twist_relay src/sim_twist_relay.cpp)
target_link_libraries(sim_twist_relay PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
)

install(TARGETS isdc_science_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS isdc_vision_node isdc_science_controller sim_twist_relay
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/bme280_sensor_node.py
  scripts/generate_sproscape_world.py
  scripts/isdc_gcs_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_isdc_science test/test_isdc_science.cpp)
  target_link_libraries(test_isdc_science isdc_science_core)
endif()

ament_package()
