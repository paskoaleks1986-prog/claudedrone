#!/usr/bin/env python3
"""worm_land_target_node — цель посадки для пилота worm: заменитель слоя картографа (серия P, P-S1, TASK-213).

Слово Aleks 30.12.2026: точность посадки координирует слой картографа; пока его нет — на время КОМАНДЫ
ПОСАДКИ пилоту отдаётся истина симулятора, «чтобы он просто равнялся и садился».

ВХОД:
  /worm/land_cmd       std_msgs/Bool — команда посадки (подаёт пилот или скрипт серии). false — цель не выдаётся
  /worm/land_point     geometry_msgs/Pose2D — точка и курс посадки в мире (необязательно). По умолчанию
                       точка посадки эпизода — истинная поза дрона в момент /worm/episode_ready true
                       (взлёт → полёт → посадка «домой»)
  /worm/episode_ready, /worm/episode_reset[_ground] — границы эпизода: сброс снимает команду посадки
  истинная поза — gz-transport /world/<мир>/dynamic_pose/info (как у рекордера)
ВЫХОД:
  /worm/land_target    std_msgs/Float32MultiArray [ex, ey, epsi, valid] — ЕДИНСТВЕННОЕ, что читает пилот:
        ex, ey — вектор от дрона к точке посадки в осях корпуса, м (x вперёд, y влево);
        epsi   — wrap(курс посадки − курс дрона), рад; valid — 1, если отсчёт есть.
        Без команды посадки и до первого отсчёта — четыре нуля. Шум, частота отсчётов и задержка —
        config/land_target.yaml (тот же код, что в быстрой среде: drone_sim/land_target.py).
  /worm/land_sigma     std_msgs/Float32MultiArray [sx, sy, spsi] — σ по трём осям (м, м, рад); цели нет — большая
  /worm/land_state     std_msgs/Float32MultiArray [cmd, px, py, pyaw] — ТОЛЬКО для рекордера (колонки
        land_cmd, land_px, land_py, land_pyaw): точка посадки в мире. Пилоту этот топик не давать (цель R3).

Истина вне посадки пилоту по-прежнему недоступна: /worm/land_target — нули, пока нет команды.
source: carto в конфигурации (или параметр узла source) — цель берётся у картографа:
  /worm/carto_target   std_msgs/Float32MultiArray [ex, ey, epsi, valid, sx, sy, spsi]
и проходит те же правила (команда посадки, устаревание carto_timeout_s). Точка посадки по истине при этом
по-прежнему пишется в /worm/land_state — только для записи и оценки картографа, пилоту она не идёт.
"""
from __future__ import annotations

import math
import os
import threading

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from geometry_msgs.msg import Pose2D
from std_msgs.msg import Bool, Float32MultiArray

from drone_sim.land_target import LandTarget, LandTargetConfig

STEP = 0.01          # с sim: шаг очереди отсчётов (как шаг симуляции быстрой среды)


def yaw_from_quat(w: float, x: float, y: float, z: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class WormLandTarget(Node):
    def __init__(self) -> None:
        super().__init__("worm_land_target_node")
        p = self.declare_parameter
        self.world = str(p("world", os.environ.get("DEFAULT_WORLD", "")).value)
        self.model = str(p("gz_model_name", "iris_claudedrone").value)
        self.pub_dt = float(p("publish_dt", 0.05).value)
        seed = int(p("seed", 0).value)
        source = str(p("source", "").value)
        self.cfg = LandTargetConfig.load({"source": source} if source else None)
        self.lt = LandTarget(1, self.cfg, STEP, seed or None)
        self._lock = threading.Lock()
        self._truth: tuple[float, float, float] | None = None
        self._last: float | None = None
        self._since_pub = 0.0
        self._have_point = False

        gz_topic = f"/world/{self.world}/dynamic_pose/info"
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        self._gz = GzNode()
        if not self._gz.subscribe(Pose_V, gz_topic, self._gz_cb):
            raise SystemExit(f"worm_land_target_node: gz subscribe {gz_topic} не удался")

        self.pub = self.create_publisher(Float32MultiArray, "/worm/land_target", 10)
        self.state_pub = self.create_publisher(Float32MultiArray, "/worm/land_state", 10)
        self.sigma_pub = self.create_publisher(Float32MultiArray, "/worm/land_sigma", 10)
        if self.cfg.source == "carto":
            self.create_subscription(Float32MultiArray, "/worm/carto_target", self._carto_cb, 10)
        self.create_subscription(Bool, "/worm/land_cmd", self._cmd_cb, 10)
        self.create_subscription(Pose2D, "/worm/land_point", self._point_cb, 10)
        self.create_subscription(Bool, "/worm/episode_ready", self._ready_cb, 10)
        self.create_subscription(Pose2D, "/worm/episode_reset", self._reset_cb, 10)
        self.create_subscription(Pose2D, "/worm/episode_reset_ground", self._reset_cb, 10)
        self.create_timer(STEP, self._tick)
        c = self.cfg
        if c.source == "carto":
            self.get_logger().info(f"worm_land_target_node: source=carto, цель из /worm/carto_target, устаревание "
                                   f"{c.carto_timeout_s} с; выдаётся только при /worm/land_cmd")
        else:
            self.get_logger().info(
                f"worm_land_target_node: source=truth, σ {c.sigma_m} м / {c.sigma_deg}°, {c.rate_hz} Гц, "
                f"задержка {c.delay_s} с; истина Gazebo {gz_topic}; выдаётся только при /worm/land_cmd")
        if c.point != "start":
            self.get_logger().warn(f"land_target.point={c.point}: на стенде точка — поза старта либо "
                                   "/worm/land_point (случайную точку выбирает скрипт серии)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _gz_cb(self, msg) -> None:
        for pose in msg.pose:
            if pose.name != self.model:
                continue
            q = pose.orientation
            with self._lock:
                self._truth = (pose.position.x, pose.position.y, yaw_from_quat(q.w, q.x, q.y, q.z))
            return

    def _cmd_cb(self, m: Bool) -> None:
        self.lt.cmd[0] = bool(m.data)

    def _point_cb(self, m: Pose2D) -> None:
        self.lt.point[0] = (m.x, m.y, m.theta)
        self._have_point = True
        self.get_logger().info(f"точка посадки задана: x {m.x:.2f}, y {m.y:.2f}, курс {m.theta:.2f} рад")

    def _reset_cb(self, _m: Pose2D) -> None:
        self.lt.cmd[0] = False
        self._have_point = False

    def _ready_cb(self, m: Bool) -> None:
        with self._lock:
            truth = self._truth
        if m.data and truth is not None:
            self.lt.reset(np.ones(1, bool), np.array([truth]))
            self._have_point = True
            self.get_logger().info(f"точка посадки эпизода — поза старта: x {truth[0]:.2f}, y {truth[1]:.2f}, "
                                   f"курс {truth[2]:.2f} рад")

    def _carto_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 7:
            self.lt.set_external(np.array([m.data[:4]]), np.array([m.data[4:7]]))

    def _tick(self) -> None:
        now = self._now()
        with self._lock:
            truth = self._truth
        if truth is None or self._last is None or now <= self._last:
            self._last = now
            return
        n = min(20, int(round((now - self._last) / STEP)))        # часы sim идут рывками — догоняем шагами
        if n < 1:
            return
        self._last += n * STEP
        if now - self._last > 0.2:                                 # пауза симуляции: не догонять
            self._last = now
        if not self._have_point and self.cfg.source == "truth":
            self.lt.cmd[0] = False
        pos, yaw = np.array([truth[:2]]), np.array([truth[2]])
        for _ in range(n):
            self.lt.update(pos, yaw, STEP)
        self._since_pub += n * STEP
        if self._since_pub >= self.pub_dt - 1e-9:
            self._since_pub = 0.0
            self.pub.publish(Float32MultiArray(data=[float(v) for v in self.lt.value[0]]))
            self.sigma_pub.publish(Float32MultiArray(data=[float(v) for v in self.lt.sigma[0]]))
            pt = self.lt.point[0]
            self.state_pub.publish(Float32MultiArray(
                data=[float(self.lt.cmd[0]), float(pt[0]), float(pt[1]), float(pt[2])]))


def main() -> None:
    rclpy.init()
    node = WormLandTarget()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
