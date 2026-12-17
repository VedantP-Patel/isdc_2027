import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("isdc_science_pkg")
    world_path = os.path.join(pkg_share, "worlds", "sproscape_mars.sdf")
    models_path = os.path.join(pkg_share, "models")
    ros_gz_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
    )
    mission_yaml = "/home/vedan/isdc_2027/configs/isdc_science_mission.yaml"

    auto_execute = LaunchConfiguration("auto_execute")
    gz_args = LaunchConfiguration("gz_args")
    gcs_host = LaunchConfiguration("gcs_host")

    return LaunchDescription([
        DeclareLaunchArgument("auto_execute", default_value="false"),
        DeclareLaunchArgument("gcs_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("gz_args", default_value=f"-r {world_path}"),
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=models_path + ":" + os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ros_gz_launch),
            launch_arguments={"gz_args": gz_args}.items(),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/world/sproscape_mars/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
                "/sim/air_pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure",
                "/gz_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/camera/front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/camera/front/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                "/camera/downward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/camera/downward/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ],
            remappings=[("/world/sproscape_mars/clock", "/clock")],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="sim_twist_relay",
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="vision_pkg",
            executable="downward_vision_node",
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="bme280_sensor_node.py",
            parameters=[{"use_sim_time": True, "sim_mode": True}],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="isdc_vision_node",
            parameters=[mission_yaml, {"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="isdc_science_controller",
            parameters=[mission_yaml, {"use_sim_time": True, "auto_execute": auto_execute}],
            output="screen",
        ),
        Node(
            package="isdc_science_pkg",
            executable="isdc_gcs_bridge.py",
            parameters=[
                mission_yaml,
                {"use_sim_time": True, "auto_execute": auto_execute, "gcs_host": gcs_host},
            ],
            output="screen",
        ),
    ])
