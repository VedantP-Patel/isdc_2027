cmake_minimum_required(VERSION 3.16)
project(sim_testbed)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(sim_twist_relay src/sim_twist_relay.cpp)
if(DEFINED geometry_msgs_TARGETS)
  target_link_libraries(sim_twist_relay PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS})
else()
  ament_target_dependencies(sim_twist_relay rclcpp geometry_msgs nav_msgs)
endif()

install(TARGETS sim_twist_relay DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/generate_mars_world.py
  scripts/gcs_telemetry_bridge.py
  scripts/sim_moving_obstacle.py
  scripts/sim_payload_dropper.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY models worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
