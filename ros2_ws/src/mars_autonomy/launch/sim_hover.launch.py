import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *args, **kwargs):
    sim_share = get_package_share_directory("sim_testbed")
    models_path = os.path.join(sim_share, "models")
    ros_gz_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
    )

    world_type = LaunchConfiguration("world").perform(context).strip().lower()
    world_map = {
        "organic": "sproscape_organic.sdf",
        "minecraft": "sproscape_minecraft.sdf",
        "mars": "sproscape_mars.sdf",
    }
    world_path = os.path.join(sim_share, "worlds", world_map.get(world_type, "sproscape_organic.sdf"))
    gz_override = LaunchConfiguration("gz_args").perform(context).strip()
    gz_args_final = gz_override if gz_override else f"-r {world_path}"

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
                "/gz_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/camera/front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/camera/downward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            ],
            remappings=[("/world/sproscape_mars/clock", "/clock")],
            output="screen",
        ),
        Node(
            package="sim_testbed",
            executable="sim_twist_relay",
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="mars_autonomy",
            executable="gcs_telemetry_bridge.py",
            parameters=[{"use_sim_time": True, "auto_execute": True, "gcs_host": LaunchConfiguration("gcs_host")}],
            output="screen",
        ),
        Node(
            package="mars_autonomy",
            executable="hover_safety_node",
            parameters=[{
                "use_sim_time": True,
                "target_agl_ft": ParameterValue(LaunchConfiguration("target_agl_ft"), value_type=float),
                "hover_sec": ParameterValue(LaunchConfiguration("hover_sec"), value_type=float),
            }],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="organic", description="organic, minecraft, or mars"),
        DeclareLaunchArgument("gcs_host", default_value="auto"),
        DeclareLaunchArgument("target_agl_ft", default_value="10.0"),
        DeclareLaunchArgument("hover_sec", default_value="5.0"),
        DeclareLaunchArgument("gz_args", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
