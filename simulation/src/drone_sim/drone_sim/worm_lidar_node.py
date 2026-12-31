#!/usr/bin/env python3
"""worm_lidar_node — качает серву лидара 0…360° туда и обратно и отдаёт отсчёты (TASK-206).

Модель с WORM_LIDAR=1 (gen_worm_model.py --lidar). Команда /drone/sg90/cmd — треугольник по времени
симуляции; угол отсчёта — ФАКТИЧЕСКИЙ угол джойнта на штамп скана (интерполяция joint_state).
/worm/lidar = [t_sim, angle (рад от носа против часовой, 0…2π), range м (nan — нет отклика), hit].
"""
from __future__ import annotations

import collections
import math

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float64, Float64MultiArray

from drone_sim.tof_model import _DEFAULT_YAML

JOINT = "sg90_joint"
NOSE = math.pi / 2.0          # угол джойнта, при котором луч смотрит вперёд (model.sdf: рука повёрнута на −π/2)


def target_at(t: float, speed: float) -> float:
    """Угол джойнта в момент t: 0 → 2π → 0 с постоянной скоростью."""
    p = (t * speed) % (4.0 * math.pi)
    return p if p <= 2.0 * math.pi else 4.0 * math.pi - p


def angle_at(history, t: float) -> float:
    """Угол джойнта на момент t по истории [(t, угол)…]; нет данных — nan."""
    if not history:
        return math.nan
    prev = None
    for ti, a in reversed(history):
        if ti <= t:
            if prev is None:
                return a
            return a + (prev[1] - a) * (t - ti) / max(prev[0] - ti, 1e-9)
        prev = (ti, a)
    return history[0][1]


def sample(t: float, joint: float, r: float, r_min: float, r_max: float) -> list[float]:
    hit = math.isfinite(r) and r_min <= r <= r_max
    return [t, (joint - NOSE) % (2.0 * math.pi), r if hit else math.nan, float(hit)]


class WormLidarNode(Node):
    def __init__(self) -> None:
        super().__init__("worm_lidar_node")
        cfg = yaml.safe_load(_DEFAULT_YAML.read_text())["lidar_stand"]
        self.speed = math.radians(float(cfg["speed_deg_s"]))
        self._hist = collections.deque(maxlen=500)
        self._joint_sub = None
        self.cmd = self.create_publisher(Float64, "/drone/sg90/cmd", 10)
        self.pub = self.create_publisher(Float64MultiArray, "/worm/lidar", 100)
        self.create_subscription(LaserScan, "/scan/sweep", self._scan, qos_profile_sensor_data)
        self.create_timer(0.02, self._tick)
        self.create_timer(1.0, self._find_joint)

    def _find_joint(self) -> None:
        if self._joint_sub is not None:
            return
        for name, _ in self.get_topic_names_and_types():
            if name.endswith("/model/iris_claudedrone/joint_state"):
                self._joint_sub = self.create_subscription(JointState, name, self._joint, qos_profile_sensor_data)
                self.get_logger().info(f"worm_lidar_node: угол сервы из {name}, отсчёты в /worm/lidar")

    def _joint(self, m: JointState) -> None:
        if JOINT in m.name:
            self._hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                               float(m.position[m.name.index(JOINT)])))

    def _scan(self, m: LaserScan) -> None:
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        joint = angle_at(self._hist, t)
        if m.ranges and math.isfinite(joint):
            self.pub.publish(Float64MultiArray(data=sample(t, joint, float(m.ranges[0]), m.range_min, m.range_max)))

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        self.cmd.publish(Float64(data=target_at(now, self.speed)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WormLidarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
