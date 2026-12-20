import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    mars_share = get_package_share_directory("mars_autonomy")
    params_yaml = os.path.join(mars_share, "config", "mission_organic.yaml")
    repo_root = os.path.abspath(os.path.join(mars_share, "..", "..", "..", "..", ".."))
    fastdds_xml = os.path.join(repo_root, "configs", "fastdds_pi4b_shm.xml")
    mavros_yaml = os.path.join(repo_root, "configs", "mavros_6c_mini.yaml")

    auto_exec = LaunchConfiguration("auto_execute").perform(context).strip().lower() in ("1", "true", "yes")
    with_mavros = LaunchConfiguration("with_mavros").perform(context).strip().lower() in ("1", "true", "yes")
    with_gcs_bridge = LaunchConfiguration("with_gcs_bridge").perform(context).strip().lower() in ("1", "true", "yes")
    use_servo = LaunchConfiguration("use_mavros_servo").perform(context).strip().lower() in ("1", "true", "yes")

    actions = []
    if os.path.isfile(fastdds_xml):
        actions.append(SetEnvironmentVariable(name="FASTRTPS_DEFAULT_PROFILES_FILE", value=fastdds_xml))

    if with_mavros:
        mav_params = [mavros_yaml] if os.path.isfile(mavros_yaml) else []
        actions.append(
            Node(
                package="mavros",
                executable="mavros_node",
                parameters=mav_params,
                remappings=[
                    ("/mavros/local_position/odom", "/odom"),
                    ("/mavros/battery", "/battery"),
                    ("/mavros/setpoint_velocity/cmd_vel", "/cmd_vel"),
                ],
                output="screen",
            )
        )

    actions.extend([
        Node(
            package="mars_autonomy",
            executable="perception_node",
            parameters=[params_yaml],
            output="screen",
        ),
        Node(
            package="mars_autonomy",
            executable="mission_node",
            parameters=[params_yaml, {
                "auto_execute": auto_exec,
                "use_mavros_servo": use_servo,
            }],
            output="screen",
        ),
    ])
    if with_gcs_bridge:
        actions.append(
            Node(
                package="sim_testbed",
                executable="gcs_telemetry_bridge.py",
                parameters=[{
                    "auto_execute": auto_exec,
                    "gcs_host": LaunchConfiguration("gcs_host"),
                }],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("auto_execute", default_value="false", description="Competition-legal Manual Assist when false"),
        DeclareLaunchArgument("with_mavros", default_value="true", description="Launch mavros_node for Pixhawk 6C Mini"),
        DeclareLaunchArgument("with_gcs_bridge", default_value="true", description="Stream MAVLink & dual cameras to GCS"),
        DeclareLaunchArgument("use_mavros_servo", default_value="false", description="Trigger MAV_CMD_DO_SET_SERVO on drop"),
        DeclareLaunchArgument("gcs_host", default_value="auto"),
        OpaqueFunction(function=_launch_setup),
    ])
