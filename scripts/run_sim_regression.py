#!/usr/bin/env python3
"""Automated end-to-end headless Gazebo regression check (`make test-sim`)."""
import glob
import os
import signal
import subprocess
import sys
import time

import rclpy
from drone_interfaces.msg import AtmosphereSample, IsdcMissionStatus, WorldObjects
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32


class SimRegressionNode(Node):
    def __init__(self) -> None:
        super().__init__("sim_regression_runner")
        self.odom_count = 0
        self.atmo_count = 0
        self.payload_released = False
        self.saved_stills = 0
        self.drop_error_m = None
        self.cones = []
        self.last_phase = ""
        self.phases = []
        self.done = False
        self.final_xy = (0.0, 0.0)

        self.create_subscription(Odometry, "/odom", self._odom, qos_profile_sensor_data)
        self.create_subscription(IsdcMissionStatus, "/science/mission_status", self._status, 10)
        self.create_subscription(WorldObjects, "/science/discovered_marks", self._marks, 10)
        self.create_subscription(Float32, "/science/drop_error_m", self._drop_err, 10)
        self.create_subscription(AtmosphereSample, "/science/atmosphere", self._atmo, 10)

    def _odom(self, msg: Odometry) -> None:
        self.odom_count += 1
        self.final_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _atmo(self, msg: AtmosphereSample) -> None:
        if msg.valid:
            self.atmo_count += 1

    def _drop_err(self, msg: Float32) -> None:
        self.drop_error_m = float(msg.data)
        print(f"[DROP_SCORE] center_err={self.drop_error_m:.3f}m", flush=True)

    def _marks(self, msg: WorldObjects) -> None:
        for obj in msg.objects:
            if obj.label == "cone":
                if not any((abs(c[0] - obj.x_world) < 2.0 and abs(c[1] - obj.y_world) < 2.0) for c in self.cones):
                    self.cones.append((round(obj.x_world, 2), round(obj.y_world, 2)))
                    print(f"[MARK] cone: ({obj.x_world:.2f}, {obj.y_world:.2f})", flush=True)

    def _status(self, msg: IsdcMissionStatus) -> None:
        self.payload_released = self.payload_released or bool(msg.payload_released)
        self.saved_stills = max(self.saved_stills, int(msg.saved_stills_count))
        if msg.phase != self.last_phase:
            self.last_phase = msg.phase
            self.phases.append(msg.phase)
            print(
                f"[PHASE] {msg.phase} zone={msg.active_zone_idx} agl={msg.agl_m:.2f}m "
                f"released={msg.payload_released} stills={msg.saved_stills_count} text='{msg.status_text}'",
                flush=True,
            )
            if msg.phase == "DONE":
                self.done = True


def main() -> int:
    for f in glob.glob("/home/vedan/isdc_2027/evidence_out/still_*.jpg"):
        os.remove(f)

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "87"
    env["GZ_PARTITION"] = "isdc_ci_sim"
    world_sdf = "/home/vedan/isdc_2027/ros2_ws/install/sim_testbed/share/sim_testbed/worlds/sproscape_organic.sdf"
    cmd = (
        "source /opt/ros/lyrical/setup.bash && "
        "source /home/vedan/isdc_2027/ros2_ws/install/setup.bash && "
        "ros2 launch mars_autonomy sim_organic.launch.py "
        "wind_speed_mps:=2.0 wind_dir_deg:=35.0 gust_amp_mps:=0.4 "
        "with_moving_obstacle:=true "
        "target_altitudes_ft:='[10.0, 18.0]' "
        f"gz_args:='-s -r {world_sdf}'"
    )
    proc = subprocess.Popen(["bash", "-c", cmd], env=env, preexec_fn=os.setsid)

    os.environ["ROS_DOMAIN_ID"] = "87"
    rclpy.init()
    node = SimRegressionNode()
    t0 = time.monotonic()
    timeout_s = 200.0
    try:
        while rclpy.ok() and (time.monotonic() - t0) < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.done:
                break
    finally:
        elapsed = time.monotonic() - t0
        stills = sorted(glob.glob("/home/vedan/isdc_2027/evidence_out/still_*.jpg"))
        print(
            f"[SUMMARY] elapsed={elapsed:.1f}s odom={node.odom_count} atmo={node.atmo_count} "
            f"payload_released={node.payload_released} drop_error_m={node.drop_error_m} "
            f"saved_stills={node.saved_stills} jpg_files={len(stills)} cones={len(node.cones)} "
            f"final_xy=({node.final_xy[0]:.2f}, {node.final_xy[1]:.2f})",
            flush=True,
        )
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=10)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass

    ok = (
        node.done
        and node.payload_released
        and node.drop_error_m is not None
        and node.drop_error_m <= 0.15
        and node.atmo_count > 0
        and node.saved_stills >= 3
        and len(stills) >= 3
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
