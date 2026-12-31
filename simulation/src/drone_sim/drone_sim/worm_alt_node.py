#!/usr/bin/env python3
"""worm_alt_node — оценка высоты в трубах на стенде (TASK-223). Только при WORM_ALT=1.

ВХОД:  /worm/height               sensor_msgs/Range        нижний дальномер (height_worm_node)
       /drone/tf_luna_up          sensor_msgs/LaserScan    дальномер вверх (gz)
       /mavros/imu/static_pressure sensor_msgs/FluidPressure барометр автопилота
       /mavros/imu/data           sensor_msgs/Imu          крен и тангаж
       /krot/noise_reset          std_msgs/Empty           новый эпизод: всё заново
ВЫХОД: /worm/alt                  std_msgs/Float32MultiArray [z, vz, σz, виден пол, видна крышка, state_est, верить,
                                  перепад пола Δ, его σ] (два последних — событие: число в ОДНОМ сообщении, иначе nan;
                                  ключ alt_est.floor_step_event),
                                  30 Гц; пока не обнулён барометр — ничего.
Математика — drone_sim/altitude.py, числа — разделы up/baro/alt_est config/tof_model.yaml.
"""
from __future__ import annotations

import dataclasses
import math
import os

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu, LaserScan, Range
from std_msgs.msg import Empty, Float32MultiArray

from drone_sim.altitude import AltConfig, StandAlt, vertical_accel
from drone_sim.flight_state import FlightState, StateConfig
from drone_sim.tof_model import _DEFAULT_YAML


def _sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class WormAltNode(Node):
    def __init__(self) -> None:
        super().__init__("worm_alt_node")
        cfg = AltConfig.load(_DEFAULT_YAML)
        if os.environ.get("WORM_ALT_FLOOR_STEP") == "1":       # событие «перепад пола» без правки yaml
            cfg = dataclasses.replace(cfg, floor_step_event=True)
        self.alt = StandAlt(cfg)
        q = qos_profile_sensor_data
        self.create_subscription(Range, "/worm/height", self._down, q)
        self.create_subscription(LaserScan, "/drone/tf_luna_up", self._up, q)
        self.create_subscription(FluidPressure, "/mavros/imu/static_pressure", self._pressure, q)
        self.create_subscription(Imu, "/mavros/imu/data", self._imu, q)
        self.create_subscription(Empty, "/krot/noise_reset", lambda _m: self.alt.reset(), 10)
        cfg = StateConfig.load(_DEFAULT_YAML)
        self.fs, self.fs_cfg = FlightState(cfg, 1), cfg          # состояние по борту (TASK-224)
        self._z_rest, self._f_max, self._a, self._cmd, self._tick_t = None, 0.0, 0.0, (0.0, 0.0), None
        self.create_subscription(Float32MultiArray, "/worm/cmd_applied", self._cmd_cb, 10)
        self.create_subscription(Empty, "/krot/noise_reset", lambda _m: self._reset_state(), 10)
        self.pub = self.create_publisher(Float32MultiArray, "/worm/alt", 10)
        self.create_timer(1.0 / 30.0, self._tick)
        self.get_logger().info("worm_alt_node: /worm/alt = [z, vz, sigma_z, floor, lid, state, valid]")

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
        az = vertical_accel((q.w, q.x, q.y, q.z), (a.x, a.y, a.z))
        self.alt.accel(self._now(), az)
        f = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        self._f_max = max(self._f_max, f) if self._f_max >= 0 else f       # всплеск между тактами не терять
        g = 9.80665
        up = (2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y))
        self._a = math.sqrt(sum((v - g * u) ** 2 for v, u in zip((a.x, a.y, a.z), up)))

    def _cmd_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 2:
            self._cmd = (float(m.data[0]), float(m.data[1]))

    def _reset_state(self) -> None:
        self.fs.reset(np.ones(1, bool))
        self._z_rest, self._tick_t = None, None

    def _tick(self) -> None:
        if self.alt.ready:
            now = self._now()
            self.alt._advance(now)
            out = self.alt.state()
            if self._z_rest is None:
                self._z_rest = out[0]
            dt = 0.0 if self._tick_t is None else max(now - self._tick_t, 0.0)
            self._tick_t = now
            roll, pitch = self.alt.roll, self.alt.pitch
            tilt = math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch))))
            err = math.hypot(roll - self._cmd[0], pitch - self._cmd[1])
            f = self._f_max if self._f_max > 0 else 9.80665
            state = self.fs.update(dt, np.array([out[0] - self._z_rest]), np.array([tilt]), np.array([err]),
                                   np.array([f]), np.array([self._a]))
            self._f_max = 0.0
            if not self.fs.trusted[0]:
                out[2] = max(out[2], self.fs_cfg.untrusted_sigma_m)
            self.pub.publish(Float32MultiArray(data=[*out, float(state[0]), float(self.fs.trusted[0]),
                                                     *self.alt.floor_step()]))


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
