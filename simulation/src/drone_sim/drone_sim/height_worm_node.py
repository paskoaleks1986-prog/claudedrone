#!/usr/bin/env python3
"""height_worm_node — высота над полом по нижнему дальномеру для профиля worm (WORM1 B1-9/B1-10).

В наблюдении пилота worm высота берётся с нижнего дальномера (TF-Luna), а не с барометра и не
из оценки автопилота (запрос rl-lab 2026-12-02). Узел приводит сырой скан gz к той же модели
датчика, что в быстрой среде (config/tof_model.yaml, раздел down):

ВХОД:  /drone/tf_luna_down   sensor_msgs/LaserScan (gz; шум СКО уже наложен в SDF копии модели)
       /krot/noise_reset     std_msgs/Empty — новое смещение датчика на эпизод
ВЫХОД: /worm/height          sensor_msgs/Range: header.stamp = время ИЗМЕРЕНИЯ (stamp скана);
                             range = наклонная дальность до пола + смещение эпизода;
                             вне рабочей дальности → +inf (выше max) или −inf (ближе min) по
                             соглашению sensor_msgs/Range, min_range/max_range — из модели.
Дальность НАКЛОННАЯ (вдоль луча): при наклоне дрона она больше высоты в 1/cos раз.
"""
from __future__ import annotations

import math
import random

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Empty

from drone_sim.tof_model import _DEFAULT_YAML   # путь через модуль пакета: исполняемый файл
                                                # в install/lib — копия, от него путь не строится


def height_reading(raw: float, bias: float, range_min: float, range_max: float) -> float:
    """Сырой отсчёт gz → отсчёт датчика по модели: смещение и рабочая дальность."""
    if math.isnan(raw):
        return float("nan")
    if not math.isfinite(raw) or raw > range_max:
        return float("inf")
    # слепая зона — свойство ИСТИННОЙ дальности, а не показания: иначе стоящий на полу дрон
    # (0.245 м) терял бы замер только в эпизодах с отрицательным смещением — случайный признак
    # (вопрос rl-lab 2026-12-28). Смещение прибавляется после.
    if raw < range_min:
        return float("-inf")                       # ближе слепой зоны (REP-117)
    d = raw + bias
    return float("inf") if d > range_max else d


class HeightWormNode(Node):
    def __init__(self) -> None:
        super().__init__("height_worm_node")
        self.declare_parameter("seed", -1)
        self.declare_parameter("in_topic", "/drone/tf_luna_down")
        self.declare_parameter("out_topic", "/worm/height")
        d = yaml.safe_load(_DEFAULT_YAML.read_text())["down"]
        self.range_min, self.range_max = float(d["range_min_m"]), float(d["range_max_m"])
        self.bias_max = float(d["noise"]["bias_max_m"])
        seed = int(self.get_parameter("seed").value)
        self._rng = random.Random(seed) if seed >= 0 else random.Random()
        self._bias = self._rng.uniform(-self.bias_max, self.bias_max)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(LaserScan, self.get_parameter("in_topic").value, self._cb, qos)
        self.create_subscription(Empty, "/krot/noise_reset", self._resample, 10)
        self._pub = self.create_publisher(Range, self.get_parameter("out_topic").value, 10)
        self.get_logger().info(
            f"height_worm_node: {self.get_parameter('in_topic').value} → "
            f"{self.get_parameter('out_topic').value}; дальность {self.range_min}–{self.range_max} м, "
            f"смещение эпизода ±{self.bias_max} м (сейчас {self._bias:+.3f}), seed={seed}; "
            f"модель {_DEFAULT_YAML.name}")

    def _resample(self, _m: Empty) -> None:
        self._bias = self._rng.uniform(-self.bias_max, self.bias_max)

    def _cb(self, m: LaserScan) -> None:
        if not m.ranges:
            return
        out = Range()
        out.header = m.header
        out.header.frame_id = "tf_luna_down"
        out.radiation_type = Range.INFRARED
        out.field_of_view = 0.035                  # ~2°, узкий луч (в модели — один луч)
        out.min_range, out.max_range = self.range_min, self.range_max
        out.range = height_reading(float(m.ranges[0]), self._bias, self.range_min, self.range_max)
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = HeightWormNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
