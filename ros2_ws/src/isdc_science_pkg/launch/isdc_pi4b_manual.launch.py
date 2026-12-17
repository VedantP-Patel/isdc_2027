from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    mission_yaml = "/home/vedan/isdc_2027/configs/isdc_science_mission.yaml"
    mavros_yaml = "/home/vedan/isdc_2027/configs/mavros_6c_mini.yaml"
    gcs_host = LaunchConfiguration("gcs_host")

    return LaunchDescription([
        DeclareLaunchArgument("gcs_host", default_value="192.168.1.50"),
        Node(
            package="mavros",
            executable="mavros_node",
            parameters=[mavros_yaml],
            output="screen",
        ),
        Node(
            package="autopilot_bridge_pkg",
            executable="ardupilot_mavros_bridge",
            parameters=[{"auto_arm": False, "gps_denied": False, "no_position_mode": False}],
            output="screen",
        ),
        Node(
            package="vision_pkg",
            executable="downward_vision_node",
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="bme280_sensor_node.py",
            parameters=[{"sim_mode": False}],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="isdc_vision_node",
            parameters=[mission_yaml],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="isdc_science_controller",
            parameters=[mission_yaml, {"auto_execute": False}],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="isdc_gcs_bridge.py",
            parameters=[mission_yaml, {"auto_execute": False, "gcs_host": gcs_host}],
            output="screen",
        ),
    ])
