import ast
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _parse_altitudes(raw_str: str):
    try:
        parsed = ast.literal_eval(raw_str)
        if isinstance(parsed, (int, float)):
            return [float(parsed)]
        if isinstance(parsed, (list, tuple)) and len(parsed) > 0:
            return [float(v) for v in parsed]
    except Exception:
        pass
    parts = [p.strip() for p in raw_str.strip("[] ").split(",") if p.strip()]
    return [float(p) for p in parts] if parts else [10.0, 15.0, 20.0]


def _launch_setup(context, *args, **kwargs):
    sim_share = get_package_share_directory("sim_testbed")
    mars_share = get_package_share_directory("mars_autonomy")
    params_yaml = os.path.join(mars_share, "config", "mission_organic.yaml")
    models_path = os.path.join(sim_share, "models")
    worlds_path = os.path.join(sim_share, "worlds")
    ros_gz_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
    )

    world_path = os.path.join(worlds_path, "sproscape_organic.sdf")
    gz_override = LaunchConfiguration("gz_args").perform(context).strip()
    gz_args_final = gz_override if gz_override else f"-r {world_path}"

    alts_list = _parse_altitudes(LaunchConfiguration("target_altitudes_ft").perform(context))
    auto_exec = LaunchConfiguration("auto_execute").perform(context).strip().lower() in ("1", "true", "yes")
    ceiling_local = LaunchConfiguration("ceiling_is_local_agl").perform(context).strip().lower() in ("1", "true", "yes")
    visit_ring = LaunchConfiguration("visit_drop_ring").perform(context).strip().lower() in ("1", "true", "yes")
    with_mover = LaunchConfiguration("with_moving_obstacle").perform(context).strip().lower() in ("1", "true", "yes")

    actions = [
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=models_path + ":" + worlds_path + ":" + os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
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
                "/moving_rover_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/camera/front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/camera/downward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            ],
            remappings=[("/world/sproscape_mars/clock", "/clock")],
            output="screen",
        ),
        Node(
            package="sim_testbed",
            executable="sim_twist_relay",
            parameters=[{
                "use_sim_time": True,
                "wind_speed_mps": ParameterValue(LaunchConfiguration("wind_speed_mps"), value_type=float),
                "wind_dir_deg": ParameterValue(LaunchConfiguration("wind_dir_deg"), value_type=float),
                "gust_amp_mps": ParameterValue(LaunchConfiguration("gust_amp_mps"), value_type=float),
            }],
            output="screen",
        ),
        Node(
            package="sim_testbed",
            executable="sim_payload_dropper.py",
            parameters=[{
                "use_sim_time": True,
                "world_name": "sproscape_mars",
                "drop_ring_x": 6.5,
                "drop_ring_y": -6.2,
                "wind_drag_coeff": 0.18,
            }],
            output="screen",
        ),
        Node(
            package="mars_autonomy",
            executable="gcs_telemetry_bridge.py",
            parameters=[{
                "use_sim_time": True,
                "auto_execute": auto_exec,
                "gcs_host": LaunchConfiguration("gcs_host"),
            }],
            output="screen",
        ),
        Node(
            package="mars_autonomy",
            executable="perception_node",
            parameters=[params_yaml, {"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="mars_autonomy",
            executable="mission_node",
            parameters=[params_yaml, {
                "use_sim_time": True,
                "auto_execute": auto_exec,
                "target_altitudes_ft": alts_list,
                "search_agl_ft": ParameterValue(LaunchConfiguration("search_agl_ft"), value_type=float),
                "ceiling_is_local_agl": ceiling_local,
                "visit_drop_ring": visit_ring,
            }],
            output="screen",
        ),
    ]
    if with_mover:
        actions.append(
            Node(
                package="sim_testbed",
                executable="sim_moving_obstacle.py",
                parameters=[{"use_sim_time": True, "world_name": "sproscape_mars"}],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gcs_host", default_value="auto"),
        DeclareLaunchArgument("target_altitudes_ft", default_value="[10.0, 15.0, 20.0]"),
        DeclareLaunchArgument("search_agl_ft", default_value="14.0"),
        DeclareLaunchArgument("auto_execute", default_value="true"),
        DeclareLaunchArgument("ceiling_is_local_agl", default_value="false"),
        DeclareLaunchArgument("visit_drop_ring", default_value="true"),
        DeclareLaunchArgument("with_moving_obstacle", default_value="true"),
        DeclareLaunchArgument("wind_speed_mps", default_value="2.0"),
        DeclareLaunchArgument("wind_dir_deg", default_value="35.0"),
        DeclareLaunchArgument("gust_amp_mps", default_value="0.4"),
        DeclareLaunchArgument("gz_args", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
