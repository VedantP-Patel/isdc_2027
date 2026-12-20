#!/usr/bin/env python3
"""Spawns a patrolling dynamic Martian rover/obstacle in Gazebo Harmonic to stress-test TTC avoidance."""
import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class SimMovingObstacle(Node):
    def __init__(self) -> None:
        super().__init__("sim_moving_obstacle")
        self.world_name = self.declare_parameter("world_name", "sproscape_mars").value
        self.patrol_y = float(self.declare_parameter("patrol_y", 2.0).value)
        self.patrol_z = float(self.declare_parameter("patrol_z", 3.6).value)
        self.speed_mps = float(self.declare_parameter("speed_mps", 0.9).value)
        self.period_sec = float(self.declare_parameter("period_sec", 14.0).value)

        self.pub = self.create_publisher(Twist, "/moving_rover_cmd_vel", 10)
        self.t0 = time.monotonic()
        self.spawned = False
        self.create_timer(1.5, self._ensure_spawned)
        self.create_timer(0.10, self._tick)

    def _ensure_spawned(self) -> None:
        if self.spawned:
            return
        self.spawned = True
        sdf = (
            "<sdf version='1.9'><model name='moving_rover'>"
            f"<pose>-5.0 {self.patrol_y:.2f} {self.patrol_z:.2f} 0 0 0</pose>"
            "<link name='rover_body'>"
            "<gravity>false</gravity>"
            "<inertial><mass>2.0</mass><inertia>"
            "<ixx>0.2</ixx><iyy>0.2</iyy><izz>0.2</izz>"
            "</inertia></inertial>"
            "<collision name='c'><geometry><box><size>0.9 0.9 1.1</size></box></geometry></collision>"
            "<visual name='v'><geometry><box><size>0.9 0.9 1.1</size></box></geometry>"
            "<material><ambient>0.20 0.22 0.26 1</ambient><diffuse>0.28 0.30 0.36 1</diffuse></material></visual>"
            "<visual name='stripe'><pose>0 0 0.35 0 0 0</pose>"
            "<geometry><box><size>0.94 0.94 0.18</size></box></geometry>"
            "<material><ambient>0.95 0.65 0.10 1</ambient><diffuse>1.0 0.72 0.15 1</diffuse></material></visual>"
            "</link>"
            "<plugin filename='gz-sim-velocity-control-system' name='gz::sim::systems::VelocityControl'>"
            "<topic>/moving_rover_cmd_vel</topic>"
            "</plugin></model></sdf>"
        )
        try:
            subprocess.Popen(
                [
                    "gz", "service", "-s", f"/world/{self.world_name}/create",
                    "--reqtype", "gz.msgs.EntityFactory",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "1000",
                    "--req", f'sdf: "{sdf}"',
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self.get_logger().info(f"Spawned patrolling moving_rover at y={self.patrol_y:.1f}, z={self.patrol_z:.1f}")
        except Exception as exc:
            self.get_logger().warn(f"moving_rover spawn failed: {exc}")

    def _tick(self) -> None:
        t = time.monotonic() - self.t0
        phase = (t % max(2.0, self.period_sec)) / max(2.0, self.period_sec)
        vx = self.speed_mps if phase < 0.5 else -self.speed_mps
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(0.15 * math.sin(t * 0.8))
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = SimMovingObstacle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
