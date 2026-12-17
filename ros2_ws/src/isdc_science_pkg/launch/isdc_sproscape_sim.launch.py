import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("isdc_science_pkg")
    models_path = os.path.join(pkg_share, "models")
    ros_gz_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
    )

    world_type = LaunchConfiguration("world").perform(context).strip().lower()
    seed_val = int(LaunchConfiguration("seed").perform(context))
    auto_execute = LaunchConfiguration("auto_execute")
    gcs_host = LaunchConfiguration("gcs_host")
    gz_args_override = LaunchConfiguration("gz_args").perform(context).strip()

    if world_type == "minecraft":
        world_path = "/home/vedan/isdc_2027/ros2_ws/src/isdc_science_pkg/worlds/sproscape_minecraft.sdf"
        mission_yaml = "/home/vedan/isdc_2027/configs/isdc_minecraft_mission.yaml"
        if seed_val >= 0 or not os.path.exists(world_path) or not os.path.exists(mission_yaml):
            use_seed = seed_val if seed_val >= 0 else 42
            scripts_dir = "/home/vedan/isdc_2027/ros2_ws/src/isdc_science_pkg/scripts"
            if scripts_dir not in sys.path:
                sys.path.insert(0, scripts_dir)
            from generate_sproscape_world import generate_minecraft_world
            generate_minecraft_world(seed=use_seed, out_sdf=world_path, out_yaml=mission_yaml)
    else:
        world_path = os.path.join(pkg_share, "worlds", "sproscape_mars.sdf")
        mission_yaml = "/home/vedan/isdc_2027/configs/isdc_science_mission.yaml"

    gz_args_final = gz_args_override if gz_args_override else f"-r {world_path}"

    return [
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=models_path + ":" + os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ros_gz_launch),
            launch_arguments={"gz_args": gz_args_final}.items(),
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
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("auto_execute", default_value="false"),
        DeclareLaunchArgument("gcs_host", default_value="auto"),
        DeclareLaunchArgument("world", default_value="default", description="default or minecraft"),
        DeclareLaunchArgument("seed", default_value="-1", description="Minecraft generator seed (>=0 regenerates)"),
        DeclareLaunchArgument("gz_args", default_value="", description="Optional override for Gazebo gz sim args"),
        OpaqueFunction(function=_launch_setup),
    ])
