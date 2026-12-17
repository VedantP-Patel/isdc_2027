#!/usr/bin/env python3
"""Real /dev/i2c-1 Bosch BME280 driver (with Gazebo FluidPressure sim fallback)."""

import fcntl
import math
import os
import struct
import time
from typing import Optional, Tuple

import rclpy
from drone_interfaces.msg import AtmosphereSample, TerrainStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import Float64

I2C_SLAVE = 0x0703


class LinuxBme280I2C:
    """Zero-dependency Linux ioctl driver implementing Bosch BME280 datasheet compensation."""

    def __init__(self, bus_num: int = 1, address: int = 0x76) -> None:
        self.bus_path = f"/dev/i2c-{bus_num}"
        self.address = address
        self.fd = os.open(self.bus_path, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, self.address)

        chip_id = self._read_u8(0xD0)
        if chip_id not in (0x60, 0x58):
            raise RuntimeError(f"Unexpected BME280/BMP280 chip_id=0x{chip_id:02x}")
        self.has_humidity = (chip_id == 0x60)

        # Read calibration coefficients (0x88..0xA1 and 0xE1..0xE7)
        cal1 = self._read_block(0x88, 26)
        self.dig_T1, self.dig_T2, self.dig_T3 = struct.unpack("<Hhh", cal1[0:6])
        (
            self.dig_P1, self.dig_P2, self.dig_P3,
            self.dig_P4, self.dig_P5, self.dig_P6,
            self.dig_P7, self.dig_P8, self.dig_P9,
        ) = struct.unpack("<Hhhhhhhhh", cal1[6:24])
        self.dig_H1 = cal1[25]
        if self.has_humidity:
            cal2 = self._read_block(0xE1, 7)
            self.dig_H2 = struct.unpack("<h", cal2[0:2])[0]
            self.dig_H3 = cal2[2]
            e4, e5, e6 = cal2[3], cal2[4], cal2[5]
            self.dig_H4 = self._signed12((e4 << 4) | (e5 & 0x0F))
            self.dig_H5 = self._signed12((e6 << 4) | (e5 >> 4))
            self.dig_H6 = struct.unpack("<b", cal2[6:7])[0]
        self._t_fine = 0

    @staticmethod
    def _signed12(val: int) -> int:
        return val - 4096 if (val & 0x800) else val

    def _read_u8(self, reg: int) -> int:
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, 1)[0]

    def _read_block(self, reg: int, length: int) -> bytes:
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, length)

    def _write_u8(self, reg: int, val: int) -> None:
        os.write(self.fd, bytes([reg, val]))

    def read_sample(self) -> Tuple[float, float, float]:
        if self.has_humidity:
            self._write_u8(0xF2, 0x01)  # ctrl_hum osrs_h = x1
        self._write_u8(0xF4, 0x25)      # forced mode, osrs_t=x1, osrs_p=x1
        time.sleep(0.012)
        raw = self._read_block(0xF7, 8 if self.has_humidity else 6)

        adc_p = (raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4)
        adc_t = (raw[3] << 12) | (raw[4] << 4) | (raw[5] >> 4)

        var1 = ((((adc_t >> 3) - (self.dig_T1 << 1))) * self.dig_T2) >> 11
        var2 = (((((adc_t >> 4) - self.dig_T1) * ((adc_t >> 4) - self.dig_T1)) >> 12) * self.dig_T3) >> 14
        self._t_fine = var1 + var2
        temp_c = ((self._t_fine * 5 + 128) >> 8) / 100.0

        p_v1 = self._t_fine - 128000
        p_v2 = p_v1 * p_v1 * self.dig_P6 + ((p_v1 * self.dig_P5) << 17) + (self.dig_P4 << 35)
        p_v1 = ((p_v1 * p_v1 * self.dig_P3) >> 8) + ((p_v1 * self.dig_P2) << 12)
        p_v1 = (((1 << 47) + p_v1) * self.dig_P1) >> 33
        if p_v1 == 0:
            pressure_hpa = 0.0
        else:
            p = 1048576 - adc_p
            p = (((p << 31) - p_v2) * 3125) // p_v1
            p_v1 = (self.dig_P9 * (p >> 13) * (p >> 13)) >> 25
            p_v2 = (self.dig_P8 * p) >> 19
            p = ((p + p_v1 + p_v2) >> 8) + (self.dig_P7 << 4)
            pressure_hpa = (p / 256.0) / 100.0

        rh_pct = 0.0
        if self.has_humidity:
            adc_h = (raw[6] << 8) | raw[7]
            v_x1 = self._t_fine - 76800
            v_x1 = (((((adc_h << 14) - (self.dig_H4 << 20) - (self.dig_H5 * v_x1)) + 16384) >> 15) *
                    (((((((v_x1 * self.dig_H6) >> 10) * (((v_x1 * self.dig_H3) >> 11) + 32768)) >> 10) + 2097152) *
                      self.dig_H2 + 8192) >> 14))
            v_x1 = v_x1 - (((((v_x1 >> 15) * (v_x1 >> 15)) >> 7) * self.dig_H1) >> 4)
            v_x1 = max(0, min(419430400, v_x1))
            rh_pct = (v_x1 >> 12) / 1024.0
        return temp_c, pressure_hpa, rh_pct

    def close(self) -> None:
        if hasattr(self, "fd") and self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


def compute_dew_point_c(temp_c: float, rh_pct: float) -> float:
    rh = max(1.0, min(100.0, rh_pct))
    gamma = math.log(rh / 100.0) + (17.625 * temp_c) / (243.04 + temp_c)
    return (243.04 * gamma) / (17.625 - gamma)


def compute_air_density_kg_m3(temp_c: float, pressure_hpa: float) -> float:
    return (max(10.0, pressure_hpa * 100.0)) / (287.05 * max(50.0, temp_c + 273.15))


class Bme280SensorNode(Node):
    def __init__(self) -> None:
        super().__init__("bme280_sensor_node")
        self.declare_parameter("sim_mode", False)
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_addr", 0x76)

        self.sim_mode = bool(self.get_parameter("sim_mode").value)
        self.driver: Optional[LinuxBme280I2C] = None
        self.last_sim_pressure_hpa: Optional[float] = None
        self.last_agl_m = 0.0
        self.last_odom_z = 0.0

        if not self.sim_mode:
            bus = int(self.get_parameter("i2c_bus").value)
            addr = int(self.get_parameter("i2c_addr").value)
            for candidate in (addr, 0x77 if addr != 0x77 else 0x76):
                try:
                    self.driver = LinuxBme280I2C(bus, candidate)
                    self.get_logger().info(f"Connected BME280 on /dev/i2c-{bus} addr 0x{candidate:02x}")
                    break
                except OSError:
                    continue
            if self.driver is None:
                self.get_logger().warn(
                    "No BME280 found on /dev/i2c-1 (0x76/0x77); publishing valid=False (never synthesizing hardware readings)"
                )
        else:
            self.create_subscription(
                FluidPressure, "/sim/air_pressure", self._sim_pressure_cb, qos_profile_sensor_data
            )
            self.get_logger().info("BME280 node started in sim_mode (listening to Gazebo /sim/air_pressure)")

        self.create_subscription(TerrainStatus, "/terrain_status", self._terrain_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(Float64, "/drone/rel_alt_m", self._rel_alt_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(AtmosphereSample, "/science/atmosphere", 10)
        self.timer = self.create_timer(0.25, self._tick)

    def _sim_pressure_cb(self, msg: FluidPressure) -> None:
        if math.isfinite(msg.fluid_pressure) and msg.fluid_pressure > 100.0:
            self.last_sim_pressure_hpa = msg.fluid_pressure / 100.0

    def _terrain_cb(self, msg: TerrainStatus) -> None:
        if math.isfinite(msg.agl_m) and msg.agl_m > 0.05:
            self.last_agl_m = float(msg.agl_m)

    def _rel_alt_cb(self, msg: Float64) -> None:
        if math.isfinite(msg.data) and self.last_agl_m <= 0.1:
            self.last_agl_m = max(0.0, float(msg.data))

    def _odom_cb(self, msg: Odometry) -> None:
        self.last_odom_z = max(0.0, float(msg.pose.pose.position.z))
        if self.last_agl_m <= 0.1:
            self.last_agl_m = self.last_odom_z

    def _tick(self) -> None:
        msg = AtmosphereSample()
        msg.stamp = self.get_clock().now().to_msg()
        msg.agl_m = float(self.last_agl_m if self.last_agl_m > 0.05 else self.last_odom_z)

        if self.driver is not None:
            try:
                t_c, p_hpa, rh = self.driver.read_sample()
                msg.temperature_c = float(t_c)
                msg.pressure_hpa = float(p_hpa)
                msg.humidity_pct = float(rh)
                msg.dew_point_c = float(compute_dew_point_c(t_c, rh))
                msg.air_density_kg_m3 = float(compute_air_density_kg_m3(t_c, p_hpa))
                msg.source = "BME280_I2C"
                msg.valid = True
            except OSError as exc:
                self.get_logger().warn(f"BME280 read failed: {exc}", throttle_duration_sec=5.0)
                msg.source = "BME280_ERROR"
                msg.valid = False
        elif self.sim_mode and self.last_sim_pressure_hpa is not None:
            # Gazebo FluidPressure provides live barometric pressure at elevation z; derive dry lapse temp
            t_c = 28.0 - 0.0065 * msg.agl_m
            rh = 42.0
            p_hpa = self.last_sim_pressure_hpa
            msg.temperature_c = float(t_c)
            msg.pressure_hpa = float(p_hpa)
            msg.humidity_pct = float(rh)
            msg.dew_point_c = float(compute_dew_point_c(t_c, rh))
            msg.air_density_kg_m3 = float(compute_air_density_kg_m3(t_c, p_hpa))
            msg.source = "GAZEBO_FLUID_PRESSURE"
            msg.valid = True
        else:
            msg.source = "DISCONNECTED"
            msg.valid = False

        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Bme280SensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.driver is not None:
            node.driver.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
