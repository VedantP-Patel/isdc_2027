#!/usr/bin/env python3
"""Simulates physical AA-battery package release in Gazebo and scores drop-ring center accuracy."""
import math
import subprocess
import time

import rclpy
from drone_interfaces.msg import AtmosphereSample, TerrainStatus
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32


class SimPayloadDropper(Node):
    def __init__(self) -> None:
        super().__init__("sim_payload_dropper")
        self.world_name = self.declare_parameter("world_name", "sproscape_mars").value
        self.ring_x = float(self.declare_parameter("drop_ring_x", 0.0).value)
        self.ring_y = float(self.declare_parameter("drop_ring_y", 0.0).value)
        self.wind_drag_coeff = float(self.declare_parameter("wind_drag_coeff", 0.18).value)

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_z = 0.0
        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_t = None
        self.vx = 0.0
        self.vy = 0.0
        self.agl_m = 1.4
        self.wind_vx = 0.0
        self.wind_vy = 0.0
        self.dropped = False

        self.err_pub = self.create_publisher(Float32, "/science/drop_error_m", 10)
        self.atmo_pub = self.create_publisher(AtmosphereSample, "/science/atmosphere", 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(TerrainStatus, "/terrain_status", self._terrain_cb, 10)
        self.create_subscription(Vector3Stamped, "/sim/wind_vel", self._wind_cb, 10)
        self.create_subscription(Bool, "/science/deploy_payload", self._deploy_cb, 10)
        self.create_timer(0.5, self._atmo_tick)

    def _atmo_tick(self) -> None:
        alt_m = max(0.0, self.odom_z)
        temp_c = 24.5 - 0.0065 * alt_m
        hum_pct = 28.0 + 0.8 * math.sin(time.monotonic() * 0.15)
        press_hpa = 1013.25 * ((1.0 - 2.25577e-5 * alt_m) ** 5.25588)
        temp_k = temp_c + 273.15
        rho = (press_hpa * 100.0) / (287.05 * temp_k)
        dew_c = temp_c - ((100.0 - hum_pct) / 5.0)

        msg = AtmosphereSample()
        msg.stamp = self.get_clock().now().to_msg()
        msg.temperature_c = float(temp_c)
        msg.humidity_pct = float(hum_pct)
        msg.pressure_hpa = float(press_hpa)
        msg.air_density_kg_m3 = float(rho)
        msg.dew_point_c = float(dew_c)
        msg.agl_m = float(self.agl_m)
        msg.source = "SIM_BME280"
        msg.valid = True
        self.atmo_pub.publish(msg)

    def _odom_cb(self, msg: Odometry) -> None:
        now = time.monotonic()
        nx = msg.pose.pose.position.x
        ny = msg.pose.pose.position.y
        self.odom_z = msg.pose.pose.position.z
        if self.prev_t is not None:
            dt = now - self.prev_t
            if 0.005 < dt < 0.25:
                self.vx = 0.5 * self.vx + 0.5 * ((nx - self.prev_x) / dt)
                self.vy = 0.5 * self.vy + 0.5 * ((ny - self.prev_y) / dt)
        self.prev_x = nx
        self.prev_y = ny
        self.prev_t = now
        self.odom_x = nx
        self.odom_y = ny

    def _terrain_cb(self, msg: TerrainStatus) -> None:
        if math.isfinite(msg.agl_m) and msg.agl_m > 0.2:
            self.agl_m = float(msg.agl_m)

    def _wind_cb(self, msg: Vector3Stamped) -> None:
        self.wind_vx = float(msg.vector.x)
        self.wind_vy = float(msg.vector.y)

    def _deploy_cb(self, msg: Bool) -> None:
        if not msg.data or self.dropped:
            return
        self.dropped = True

        h = max(0.35, self.agl_m)
        t_fall = math.sqrt((2.0 * h) / 9.81)
        impact_x = self.odom_x + self.vx * t_fall + self.wind_drag_coeff * self.wind_vx * t_fall
        impact_y = self.odom_y + self.vy * t_fall + self.wind_drag_coeff * self.wind_vy * t_fall
        impact_z = self.odom_z - h + 0.04
        miss_m = math.hypot(impact_x - self.ring_x, impact_y - self.ring_y)

        self._spawn_gz_package(self.odom_x, self.odom_y, self.odom_z - 0.12)
        out = Float32()
        out.data = float(miss_m)
        self.err_pub.publish(out)
        self.get_logger().info(
            f"[DROP] release=({self.odom_x:.2f}, {self.odom_y:.2f}, agl={h:.2f}m) "
            f"impact=({impact_x:.2f}, {impact_y:.2f}, z={impact_z:.2f}) "
            f"ring=({self.ring_x:.2f}, {self.ring_y:.2f}) center_err={miss_m:.3f}m"
        )

    def _spawn_gz_package(self, x: float, y: float, z: float) -> None:
        sdf = (
            "<sdf version='1.9'><model name='aa_battery_payload'>"
            f"<pose>{x:.3f} {y:.3f} {z:.3f} 0 1.5708 0</pose>"
            "<link name='body'>"
            "<inertial><mass>0.045</mass><inertia>"
            "<ixx>0.00005</ixx><iyy>0.00005</iyy><izz>0.00001</izz>"
            "</inertia></inertial>"
            "<collision name='c'><geometry><cylinder><radius>0.025</radius><length>0.08</length></cylinder></geometry></collision>"
            "<visual name='v'><geometry><cylinder><radius>0.025</radius><length>0.08</length></cylinder></geometry>"
            "<material><ambient>0.1 0.85 0.95 1</ambient><diffuse>0.1 0.9 1.0 1</diffuse></material></visual>"
            "</link></model></sdf>"
        )
        req = f'sdf: "{sdf}"'
        try:
            subprocess.Popen(
                [
                    "gz", "service", "-s", f"/world/{self.world_name}/create",
                    "--reqtype", "gz.msgs.EntityFactory",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "1000",
                    "--req", req,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except Exception as exc:
            self.get_logger().warn(f"gz create failed: {exc}")


def main() -> None:
    rclpy.init()
    node = SimPayloadDropper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
