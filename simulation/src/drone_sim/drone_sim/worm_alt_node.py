#!/usr/bin/env python3
"""worm_alt_node — оценка высоты в трубах на стенде (TASK-223). Только при WORM_ALT=1.

ВХОД:  /worm/height               sensor_msgs/Range        нижний дальномер (height_worm_node)
       /drone/tf_luna_up          sensor_msgs/LaserScan    дальномер вверх (gz)
       /mavros/imu/static_pressure sensor_msgs/FluidPressure барометр автопилота
       /mavros/imu/data           sensor_msgs/Imu          крен и тангаж
       /krot/noise_reset          std_msgs/Empty           новый эпизод: всё заново
ВЫХОД: /worm/alt                  std_msgs/Float32MultiArray [z, vz, σz, виден пол, видна крышка],
                                  30 Гц; пока не обнулён барометр — ничего.
Математика — drone_sim/altitude.py, числа — разделы up/baro/alt_est config/tof_model.yaml.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu, LaserScan, Range
from std_msgs.msg import Empty, Float32MultiArray

from drone_sim.altitude import AltConfig, StandAlt, vertical_accel
from drone_sim.tof_model import _DEFAULT_YAML


def _sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class WormAltNode(Node):
    def __init__(self) -> None:
        super().__init__("worm_alt_node")
        self.alt = StandAlt(AltConfig.load(_DEFAULT_YAML))
        q = qos_profile_sensor_data
        self.create_subscription(Range, "/worm/height", self._down, q)
        self.create_subscription(LaserScan, "/drone/tf_luna_up", self._up, q)
        self.create_subscription(FluidPressure, "/mavros/imu/static_pressure", self._pressure, q)
        self.create_subscription(Imu, "/mavros/imu/data", self._imu, q)
        self.create_subscription(Empty, "/krot/noise_reset", lambda _m: self.alt.reset(), 10)
        self.pub = self.create_publisher(Float32MultiArray, "/worm/alt", 10)
        self.create_timer(1.0 / 30.0, self._tick)
        self.get_logger().info("worm_alt_node: /worm/alt = [z, vz, sigma_z, floor, lid]")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _down(self, m: Range) -> None:
        self.alt.down(_sec(m.header.stamp), float(m.range))

    def _up(self, m: LaserScan) -> None:
        if m.ranges:
            r = float(m.ranges[0])
            ok = math.isfinite(r) and self.alt.c.up_min <= r <= self.alt.c.up_max
            self.alt.up(_sec(m.header.stamp), r if ok else math.nan)

    def _pressure(self, m: FluidPressure) -> None:
        self.alt.pressure(self._now(), float(m.fluid_pressure))

    def _imu(self, m: Imu) -> None:
        q = m.orientation
        self.alt.roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.alt.pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        a = m.linear_acceleration
        self.alt.accel(self._now(), vertical_accel((q.w, q.x, q.y, q.z), (a.x, a.y, a.z)))

    def _tick(self) -> None:
        if self.alt.ready:
            self.alt._advance(self._now())
            self.pub.publish(Float32MultiArray(data=self.alt.state()))


def main() -> None:
    rclpy.init()
    node = WormAltNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
