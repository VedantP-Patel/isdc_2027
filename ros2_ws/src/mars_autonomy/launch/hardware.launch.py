import glob
import os
import select
import socket
import termios
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_PROBE_BAUDS = [
    (921600, getattr(termios, "B921600", termios.B115200)),
    (115200, termios.B115200),
    (57600, termios.B57600),
    (460800, getattr(termios, "B460800", termios.B115200)),
    (230400, getattr(termios, "B230400", termios.B115200)),
    (38400, termios.B38400),
    (19200, termios.B19200),
    (9600, termios.B9600),
]


def _sniff_mavlink(dev_path: str, baud_const: int, wait_s: float = 0.35) -> bool:
    """Return True if raw MAVLink v1 (0xFE) or v2 (0xFD) bytes arrive on dev_path."""
    fd = None
    try:
        fd = os.open(dev_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = baud_const
        attrs[5] = baud_const
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            r, _, _ = select.select([fd], [], [], max(0.02, deadline - time.monotonic()))
            if fd in r:
                chunk = os.read(fd, 256)
                if b"\xfd" in chunk or b"\xfe" in chunk:
                    return True
    except OSError:
        return False
    finally:
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
    return False


def _candidate_devices() -> list:
    seen = set()
    devs = []
    # Prioritize RPi 5 GPIO 14/15 (/dev/ttyAMA0) + USB ACM/USB; skip ttyAMA10 debug UART
    for pattern in (
        "/dev/serial/by-id/*",
        "/dev/ttyAMA0",
        "/dev/ttyACM*",
        "/dev/ttyUSB*",
        "/dev/ttyAMA*",
        "/dev/serial0",
        "/dev/ttyS0",
    ):
        for p in sorted(glob.glob(pattern)):
            real = os.path.realpath(p)
            if os.path.basename(p) == "ttyAMA10" or os.path.basename(real) == "ttyAMA10":
                continue
            if real not in seen and os.path.exists(real):
                seen.add(real)
                devs.append(p)
    return devs


def _default_baud_for_dev(dev: str) -> int:
    low = dev.lower()
    if "ttyacm" in low or "ardupilot" in low or "pixhawk" in low or "cube" in low:
        return 115200
    if "ttyusb" in low:
        return 57600
    return 921600


def _resolve_fcu_url(raw_url: str, raw_baud: str) -> str:
    url = raw_url.strip()
    baud_req = raw_baud.strip().lower()
    if url and url.lower() != "auto":
        if "://" not in url and ":" not in url:
            b = int(baud_req) if baud_req.isdigit() else _default_baud_for_dev(url)
            return f"{url}:{b}"
        return url

    devs = _candidate_devices()
    if baud_req.isdigit():
        target_b = int(baud_req)
        matching_pair = [p for p in _PROBE_BAUDS if p[0] == target_b]
        if matching_pair:
            for d in devs:
                if _sniff_mavlink(d, matching_pair[0][1]):
                    return f"{d}:{target_b}"
        if devs:
            return f"{devs[0]}:{target_b}"
        return "/dev/serial0:921600"

    # Auto-baud probe across detected Pi USB-C ACM / SiK USB / GPIO UARTs
    for d in devs:
        for baud_val, baud_const in _PROBE_BAUDS[:5]:
            if _sniff_mavlink(d, baud_const):
                return f"{d}:{baud_val}"

    # Check local mavlink-router TCP port (:5760) if running on the Pi
    try:
        with socket.create_connection(("127.0.0.1", 5760), timeout=0.2):
            return "tcp://127.0.0.1:5760"
    except OSError:
        pass

    if devs:
        return f"{devs[0]}:{_default_baud_for_dev(devs[0])}"
    return "/dev/serial0:921600"


def _launch_setup(context, *args, **kwargs):
    mars_share = get_package_share_directory("mars_autonomy")
    params_yaml = os.path.join(mars_share, "config", "mission_organic.yaml")
    repo_root = os.path.abspath(os.path.join(mars_share, "..", "..", "..", "..", ".."))
    fastdds_xml = os.path.join(repo_root, "configs", "fastdds_pi4b_shm.xml")
    mavros_yaml = os.path.join(repo_root, "configs", "mavros_6c_mini.yaml")

    auto_exec = LaunchConfiguration("auto_execute").perform(context).strip().lower() in ("1", "true", "yes")
    companion_mode = LaunchConfiguration("companion_mode").perform(context).strip().lower() or "auto"
    single_role = LaunchConfiguration("single_camera_role").perform(context).strip().lower() or "front"
    with_mavros = LaunchConfiguration("with_mavros").perform(context).strip().lower() in ("1", "true", "yes")
    with_cameras = LaunchConfiguration("with_cameras").perform(context).strip().lower() in ("1", "true", "yes")
    with_gcs_bridge = LaunchConfiguration("with_gcs_bridge").perform(context).strip().lower() in ("1", "true", "yes")
    use_servo = LaunchConfiguration("use_mavros_servo").perform(context).strip().lower() in ("1", "true", "yes")

    fcu_req = LaunchConfiguration("fcu_url").perform(context)
    fcu_baud_req = LaunchConfiguration("fcu_baud").perform(context)
    if companion_mode == "camera_only":
        with_mavros = False
        fcu_url = ""
    else:
        fcu_url = _resolve_fcu_url(fcu_req, fcu_baud_req)
        if companion_mode == "auto" and fcu_req.strip().lower() == "auto":
            # Skip mavros startup error loop if no FCU device or MAVLink stream is attached to Pi
            has_fcu = fcu_url.startswith("tcp://") or (fcu_url.startswith("/") and _sniff_mavlink(fcu_url.split(":")[0], termios.B115200, 0.25))
            if not has_fcu and not glob.glob("/dev/ttyACM*"):
                with_mavros = False
    fcu_dev_only = fcu_url.split(":")[0] if fcu_url.startswith("/") else ""
    fcu_protocol = LaunchConfiguration("fcu_protocol").perform(context).strip() or "v2.0"
    gcs_url = LaunchConfiguration("gcs_url").perform(context).strip()
    telemetry_hz = float(LaunchConfiguration("telemetry_hz").perform(context) or 10.0)
    cam_fps = float(LaunchConfiguration("cam_fps").perform(context) or 15.0)
    jpeg_quality = int(LaunchConfiguration("jpeg_quality").perform(context) or 55)

    actions = []
    if os.path.isfile(fastdds_xml):
        actions.append(SetEnvironmentVariable(name="FASTRTPS_DEFAULT_PROFILES_FILE", value=fastdds_xml))

    if with_cameras:
        actions.append(
            Node(
                package="mars_autonomy",
                executable="dual_camera_v4l2_node.py",
                parameters=[{"fps": cam_fps, "single_camera_role": single_role}],
                output="screen",
            )
        )

    if with_mavros:
        mav_params = [mavros_yaml] if os.path.isfile(mavros_yaml) else []
        mav_params.append({
            "fcu_url": fcu_url,
            "gcs_url": gcs_url,
            "fcu_protocol": fcu_protocol,
        })
        actions.append(
            Node(
                package="mavros",
                executable="mavros_node",
                parameters=mav_params,
                remappings=[
                    ("/mavros/local_position/odom", "/odom"),
                    ("/mavros/battery", "/battery"),
                    ("/mavros/global_position/global", "/drone/gps_wgs84"),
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
                "use_mavros_state_guard": True,
                "wind_feedforward_gain": 0.0,
            }],
            output="screen",
        ),
    ])
    if with_gcs_bridge:
        actions.append(
            Node(
                package="mars_autonomy",
                executable="gcs_telemetry_bridge.py",
                parameters=[{
                    "auto_execute": auto_exec,
                    "gcs_host": LaunchConfiguration("gcs_host"),
                    "telemetry_hz": telemetry_hz,
                    "cam_fps": cam_fps,
                    "jpeg_quality": jpeg_quality,
                    "lora_rx_port": LaunchConfiguration("lora_rx_port"),
                    "exclude_serial_port": fcu_dev_only,
                }],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("auto_execute", default_value="false", description="Competition-legal Manual Assist when false"),
        DeclareLaunchArgument("companion_mode", default_value="auto", description="Companion startup mode: auto, camera_only, or flight"),
        DeclareLaunchArgument("single_camera_role", default_value="front", description="Slot for single-camera setup: front (:5600) or downward (:5601)"),
        DeclareLaunchArgument("with_mavros", default_value="true", description="Launch mavros_node for Pixhawk 6C Mini"),
        DeclareLaunchArgument("with_cameras", default_value="true", description="Launch dual V4L2 camera publisher on Pi 5"),
        DeclareLaunchArgument("with_gcs_bridge", default_value="true", description="Stream MAVLink & dual cameras to GCS"),
        DeclareLaunchArgument("use_mavros_servo", default_value="false", description="Trigger MAV_CMD_DO_SET_SERVO on drop"),
        DeclareLaunchArgument("fcu_url", default_value="auto", description="FCU URL (auto, /dev/ttyACM0:115200, /dev/ttyUSB0:57600, /dev/serial0:921600, udp://, tcp://)"),
        DeclareLaunchArgument("fcu_baud", default_value="auto", description="FCU baud rate override (auto, 57600, 115200, 921600, etc.)"),
        DeclareLaunchArgument("fcu_protocol", default_value="v2.0", description="MAVLink protocol version (v2.0 or v1.0)"),
        DeclareLaunchArgument("gcs_url", default_value="", description="Optional native MAVROS gcs_url (e.g. udp://@192.168.4.2:14550)"),
        DeclareLaunchArgument("gcs_host", default_value="auto", description="GCS IP/comma list, or auto for LAN/WSL discovery"),
        DeclareLaunchArgument("lora_rx_port", default_value="auto", description="Optional esp32-kill-rx USB serial port (auto, none, /dev/ttyACM1)"),
        DeclareLaunchArgument("telemetry_hz", default_value="10.0", description="GCS telemetry stream rate (Hz)"),
        DeclareLaunchArgument("cam_fps", default_value="15.0", description="GCS video stream rate cap (FPS)"),
        DeclareLaunchArgument("jpeg_quality", default_value="55", description="GCS JPEG compression quality (20..90)"),
        OpaqueFunction(function=_launch_setup),
    ])
