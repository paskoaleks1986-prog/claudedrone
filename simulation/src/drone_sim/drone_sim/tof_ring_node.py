#!/usr/bin/env python3
"""tof_ring_node — gz VL53×6 (per-канал LaserScan) → канонический ToF-массив для obs.

v5-krot Этап-1. Sim-сторона obs-фида: собирает 6 лучей gz в ЕДИНЫЙ массив в
КАНОН-ПОРЯДКЕ контракта (index0=+x нос, CCW по 60°: [0,60,120,180,240,300]°),
клипит на tof_clip_m. RL читает этот массив → строит obs[0:6] tof + obs[6:12] hit.

ВХОД (gz, sensor QoS BEST_EFFORT):
    /drone/vl53l0x/ch{0..N-1} sensor_msgs/LaserScan (ranges[0]); N = 6 (V5) или по раскладке worm (8)
ВЫХОД (proposal-имя, согласовать с interface):
    /krot/tof_ring            std_msgs/Float32MultiArray, 6 float, МЕТРЫ, клип [tof_min, tof_clip]
                              no-hit (inf / > clip) → tof_clip (sentinel «чисто до предела»)
    /krot/tof_ring_raw        то же, но клип [tof_min, tof_range_max] (ФИЗИЧЕСКАЯ дальность
                              2.0м = SDF/паспорт VL53) — для картографа/GUI (Aleks 2026-10-17:
                              «все значения сенсоров»; 1.2 остаётся порогом препятствия).
                              no-hit → tof_range_max. АДДИТИВНО: канон-канал бит-в-бит прежний.

PARITY: порядок лучей = sensor_angles_deg из drone_geometry.yaml. RL обязан читать в ЭТОМ
порядке. Клип/sentinel — единая конвенция sim↔rl (контракт §2: no-return→1.0 после норм).
RL-канал считается из raw при публикации: min(raw, tof_clip) — поведение не изменилось.

WORM1 B1-6 (ревью DESKTOP-1, находки 3/4/5) — АДДИТИВНО, канон-топики те же:
  • ШУМ накладывается в _scan_cb — ОДИН раз на ИЗМЕРЕНИЕ сенсора (10 Гц), а не на каждую
    публикацию (20 Гц): раньше одно удержанное измерение выходило дважды с разным шумом.
  • seed (param): ≥0 → детерминированный генератор шума; −1 (default) → энтропия ОС.
  • УСТАРЕВШИЙ КАНАЛ: нет скана дольше stale_periods периодов сенсора (sensor_rate_hz)
    → канал отдаёт sentinel (no-hit) и поднят флаг. Раньше последнее значение
    публиковалось бесконечно. Возраст — по времени ПРИЁМА (часы узла).
  • МЕТКИ ВРЕМЕНИ — параллельные топики (старые без заголовка остаются):
    /krot/tof_ring_stamped   sensor_msgs/LaserScan:
        header.stamp   = время ИЗМЕРЕНИЯ самого СТАРОГО свежего канала (header.stamp
                         исходного gz-скана = sim-time), не время публикации;
        ranges[6]      = RAW-дальности (физ. клип, как /krot/tof_ring_raw);
                         канон RL = min(ranges[i], tof_clip);
        intensities[6] = сдвиг времени измерения канала от header.stamp, с (≥0);
                         −1.0 = канал УСТАРЕЛ (в ranges sentinel);
        angle_min=0, angle_increment=60° (канон-порядок), range_min/max = физ. пределы.
    /krot/tof_ring_stale     std_msgs/UInt8MultiArray, 6 флагов (1 = канал устарел).

WORM1 B1-9 часть B — КОНУС ЛУЧЕЙ и единая модель датчика:
  • скан датчика может содержать несколько лучей (профиль --worm: 5 лучей в конусе 25°).
    ray_reduce="center" (default) — берётся ЦЕНТРАЛЬНЫЙ луч (ось датчика): для V5 это тот же
    единственный луч, что и раньше, топики /krot/* не меняются. ray_reduce="min" — дальность
    датчика = минимум по лучам конуса.
  • use_tof_model=true — шум, смещение, пропуски, частота и дальность берутся из
    config/tof_model.yaml (один файл для стенда и учебной среды); клип 1.2 м НЕ применяется
    (out_topic = raw). Так запускается второй экземпляр узла в профиле worm:
        /worm/tof          sensor_msgs/LaserScan — конус, шум, время измерения (формат как
                           у /krot/tof_ring_stamped)
        /worm/tof_stale    флаги устаревших каналов
        /worm/tof_array, /worm/tof_array_raw — те же 6 чисел без заголовка
"""
from __future__ import annotations

import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, Empty, UInt8MultiArray

from drone_sim.geometry import DroneGeometry
from drone_sim.tof_model import CONE_MODELS, TofModel, cone_reduce

import random

N_BEAMS = 6          # кольцо V5; у worm число лучей — из tof_model.yaml (self.n)


def reduce_rays(ranges: list[float], how: str, tof_min: float, range_max: float,
                offsets_rad: list[float] | None = None) -> float:
    """Лучи одного датчика → одна дальность (с физическим клипом).

    center        — центральный луч (ось датчика; для скана из одного луча — он сам);
    min           — минимум по конусу (ближайшее препятствие в поле зрения датчика);
    weighted_mean — среднее по конусу с весом cos/r² (tof_model.cone_reduce, TASK-205).
    Клип — после свёртки конуса: лучи без отражения в свёртку не входят."""
    if how == "center":
        return clip_measurement(float(ranges[len(ranges) // 2]), tof_min, range_max)
    raw = [r if math.isfinite(r) and r <= range_max else math.inf for r in (float(x) for x in ranges)]
    if offsets_rad is None or len(offsets_rad) != len(raw):
        n = len(raw)
        offsets_rad = [0.0] * n
    return clip_measurement(cone_reduce(raw, offsets_rad, how), tof_min, range_max)


def clip_measurement(d: float, tof_min: float, range_max: float) -> float:
    """Сырой отсчёт gz → физический клип. no-hit (inf/nan/> max) → sentinel range_max."""
    if math.isnan(d) or not math.isfinite(d) or d > range_max:
        return range_max
    return tof_min if d < tof_min else d


class TofNoiseModel:
    """ToF sim2real шум (канон research dev-log/83) с ЯВНЫМ генератором (seed).

    Применяется ОДИН раз на измерение: dropout → sentinel(range_max); иначе
    +bias(per-episode) + Гаусс σ=max(floor, frac·d); результат в [tof_min, range_max].
    seed < 0 → генератор от энтропии ОС (недетерминированно); seed ≥ 0 → воспроизводимо.
    """

    def __init__(self, *, sigma_frac: float, sigma_floor_m: float, p_dropout: float,
                 bias_max_m: float, tof_min: float, range_max: float, seed: int = -1) -> None:
        self.sigma_frac = sigma_frac
        self.sigma_floor = sigma_floor_m
        self.p_dropout = p_dropout
        self.bias_max = bias_max_m
        self.tof_min = tof_min
        self.range_max = range_max
        self.seed = seed
        self._rng = random.Random(seed) if seed >= 0 else random.Random()
        self.bias = 0.0
        self.resample_bias()

    @property
    def enabled(self) -> bool:
        return self.sigma_frac > 0.0 or self.p_dropout > 0.0 or self.bias_max > 0.0

    def resample_bias(self) -> None:
        self.bias = (self._rng.uniform(-self.bias_max, self.bias_max)
                     if self.bias_max > 0 else 0.0)

    def apply(self, d: float) -> float:
        if not self.enabled:
            return d
        if self._rng.random() < self.p_dropout:
            return self.range_max                  # invalid-return → sentinel (no-hit)
        sigma = max(self.sigma_floor, self.sigma_frac * d)
        d = d + self.bias + self._rng.gauss(0.0, sigma)
        if d >= self.range_max:
            return self.range_max
        return self.tof_min if d < self.tof_min else d


def ring_snapshot(values: list[float], rx_ns: list[int | None], now_ns: int,
                  stale_timeout_ns: int, sentinel: float) -> tuple[list[float], list[bool]]:
    """Значения к публикации + флаги устаревания.

    Канал без скана дольше stale_timeout (или без единого скана) → sentinel + флаг.
    stale_timeout_ns ≤ 0 → проверка выключена (прежнее поведение: держим последнее).
    """
    out, stale = [], []
    for v, rx in zip(values, rx_ns):
        is_stale = stale_timeout_ns > 0 and (rx is None or (now_ns - rx) > stale_timeout_ns)
        out.append(sentinel if is_stale else v)
        stale.append(is_stale)
    return out, stale


class TofRingNode(Node):
    def __init__(self) -> None:
        super().__init__("tof_ring_node")
        g = DroneGeometry.load()
        self.clip = g.tof_clip_m
        self.range_max = g.tof_range_max_m   # физическая дальность (raw-канал)
        self.tof_min = g.tof_min_m
        self.declare_parameter("out_topic", "/krot/tof_ring")
        self.declare_parameter("raw_topic", "/krot/tof_ring_raw")
        self.declare_parameter("rate_hz", g.control_hz)
        # ── ToF sim2real шум/дропаут (DR, off по умолчанию; модель research dev-log/83) ──
        # σ = max(noise_sigma_floor_m, noise_sigma_frac·d); p_dropout → SENTINEL (clip), НЕ skip
        # (включает §6 LOST-рефлекс + §2 validity). gz gpu_lidar чист → инжектим здесь.
        # КАНОН модели = research dev-log/83 (единый источник, как drone_geometry — оба инжектят 1-в-1)
        self.declare_parameter("noise_sigma_frac", 0.0)      # research: 0.03 (3%)
        self.declare_parameter("noise_sigma_floor_m", 0.015)  # research: 15мм
        self.declare_parameter("p_dropout", 0.0)             # research: 0.03, DR[0.03,0.15]→0.3
        self.declare_parameter("bias_max_m", 0.0)            # research: U[−15,+15]мм per-episode
        # ── WORM1 B1-6: seed шума, устаревший канал, топики с метками времени ──
        self.declare_parameter("seed", -1)                   # ≥0 детерминированно; −1 энтропия ОС
        self.declare_parameter("sensor_rate_hz", 10.0)       # update_rate VL53 в model.sdf
        self.declare_parameter("stale_periods", 5.0)         # нет скана > N периодов → sentinel+флаг; ≤0 выкл
        self.declare_parameter("stamped_topic", "/krot/tof_ring_stamped")
        self.declare_parameter("stale_topic", "/krot/tof_ring_stale")
        # ── WORM1 B1-9: конус лучей и единая модель датчика ──
        # center (V5) | min | weighted_mean | cone — модель конуса из tof_model.yaml (cone_model)
        self.declare_parameter("ray_reduce", "center")
        self.declare_parameter("use_tof_model", False)       # true → числа из config/tof_model.yaml
        self.ray_reduce = str(self.get_parameter("ray_reduce").value)
        self.tof_model = TofModel.load() if bool(self.get_parameter("use_tof_model").value) else None
        if self.ray_reduce == "cone":
            self.ray_reduce = self.tof_model.cone_model if self.tof_model else (TofModel.load().cone_model)
        if self.ray_reduce not in ("center",) + CONE_MODELS:
            raise SystemExit(f"tof_ring_node: ray_reduce={self.ray_reduce!r} — допустимо center | cone | "
                             + " | ".join(CONE_MODELS))
        self._offsets = (self.tof_model or TofModel.load()).ray_angles_rad()
        out_topic = self.get_parameter("out_topic").value
        raw_topic = self.get_parameter("raw_topic").value
        rate = float(self.get_parameter("rate_hz").value)
        gp = lambda n: float(self.get_parameter(n).value)     # noqa: E731
        noise = dict(sigma_frac=gp("noise_sigma_frac"), sigma_floor_m=gp("noise_sigma_floor_m"),
                     p_dropout=gp("p_dropout"), bias_max_m=gp("bias_max_m"))
        self.sensor_rate = gp("sensor_rate_hz")
        if self.tof_model is not None:
            m = self.tof_model
            noise = dict(sigma_frac=m.sigma_frac, sigma_floor_m=m.sigma_floor_m,
                         p_dropout=m.p_dropout, bias_max_m=m.bias_max_m)
            self.sensor_rate = rate = m.rate_hz               # публикуем с частотой датчика
            self.range_max, self.tof_min = m.range_max_m, m.range_min_m
            self.clip = m.range_max_m                         # клип 1.2 м — только для V5
        self.noise = TofNoiseModel(tof_min=self.tof_min, range_max=self.range_max,
                                   seed=int(self.get_parameter("seed").value), **noise)
        stale_periods = float(self.get_parameter("stale_periods").value)
        self._stale_timeout_ns = (int(stale_periods / self.sensor_rate * 1e9)
                                  if stale_periods > 0 and self.sensor_rate > 0 else 0)
        # per-episode bias: resample по сигналу (rl шлёт Empty на reset эпизода). Иначе = per-run.
        self.create_subscription(Empty, "/krot/noise_reset", self._resample_bias, 10)

        # храним RAW (физический клип, УЖЕ с шумом измерения); no-hit инициализация =
        # range_max (до первого скана канал помечен устаревшим)
        # число лучей: кольцо worm — по раскладке из tof_model.yaml (8), иначе шесть датчиков V5
        self.n = len(self.tof_model.angles_deg) if (self.tof_model and self.tof_model.angles_deg) else N_BEAMS
        self._beams_raw = [self.range_max] * self.n
        self._meas_ns: list[int | None] = [None] * self.n   # время ИЗМЕРЕНИЯ (stamp скана)
        self._rx_ns: list[int | None] = [None] * self.n     # время ПРИЁМА (часы узла)
        self._stale_prev = [False] * self.n                 # edge-детект для лога

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=10,
        )
        for ch in range(self.n):
            self.create_subscription(
                LaserScan, f"/drone/vl53l0x/ch{ch}",
                lambda m, c=ch: self._scan_cb(m, c), sensor_qos,
            )
        self._pub = self.create_publisher(Float32MultiArray, out_topic, 10)
        self._pub_raw = self.create_publisher(Float32MultiArray, raw_topic, 10)
        self._pub_stamped = self.create_publisher(
            LaserScan, self.get_parameter("stamped_topic").value, 10)
        self._pub_stale = self.create_publisher(
            UInt8MultiArray, self.get_parameter("stale_topic").value, 10)
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f"tof_ring_node: /drone/vl53l0x/ch0..{self.n - 1} → {out_topic} (clip {self.clip}m) "
            f"+ {raw_topic} (физ. {self.range_max}m) @ {rate:.0f}Hz "
            f"(canon {g.sensor_angles_deg}"
            + (f"; NOISE per-measurement σfrac={self.noise.sigma_frac} "
               f"σfloor={self.noise.sigma_floor} p_drop={self.noise.p_dropout} "
               f"bias_max={self.noise.bias_max} seed={self.noise.seed} (canon dev-log/83))"
               if self.noise.enabled else ")")
            + f"; stale > {self._stale_timeout_ns / 1e9:.2f}с → sentinel+флаг"
            + f"; лучи: {self.ray_reduce}"
            + (f"; модель датчика {Path(self.tof_model.src).name}" if self.tof_model else "")
            + f"; use_sim_time={self.get_parameter('use_sim_time').value}"
        )

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _resample_bias(self, _msg: Empty) -> None:
        """per-episode bias resample (rl шлёт на reset эпизода) — канон dev-log/83."""
        self.noise.resample_bias()

    def _scan_cb(self, msg: LaserScan, ch: int) -> None:
        if not msg.ranges:
            return
        d = reduce_rays(list(msg.ranges), self.ray_reduce, self.tof_min, self.range_max, self._offsets)
        # шум — ОДИН раз на измерение (B1-6 п.4), не на каждую публикацию
        self._beams_raw[ch] = self.noise.apply(d)
        now_ns = self._now_ns()
        self._rx_ns[ch] = now_ns
        st = msg.header.stamp
        meas_ns = int(st.sec) * 1_000_000_000 + int(st.nanosec)
        self._meas_ns[ch] = meas_ns if meas_ns > 0 else now_ns

    @staticmethod
    def _make_msg(beams: list[float]) -> Float32MultiArray:
        msg = Float32MultiArray()
        dim = MultiArrayDimension()
        n = len(beams)
        dim.label = ("beam_canon_0_60_120_180_240_300_deg" if n == N_BEAMS
                     else f"beam_ring_{n}_from_tof_model")
        dim.size = n
        dim.stride = n
        msg.layout.dim = [dim]
        msg.data = [float(b) for b in beams]
        return msg

    def _make_stamped(self, raw: list[float], stale: list[bool], now_ns: int) -> LaserScan:
        """LaserScan с временем ИЗМЕРЕНИЯ (формат — docstring модуля)."""
        fresh = [m for m, st in zip(self._meas_ns, stale) if not st and m is not None]
        t0 = min(fresh) if fresh else now_ns
        msg = LaserScan()
        msg.header.stamp.sec = int(t0 // 1_000_000_000)
        msg.header.stamp.nanosec = int(t0 % 1_000_000_000)
        msg.header.frame_id = "base_link"
        msg.angle_min = 0.0
        msg.angle_increment = 2.0 * math.pi / self.n
        msg.angle_max = msg.angle_increment * (self.n - 1)
        msg.scan_time = 1.0 / self.sensor_rate if self.sensor_rate > 0 else 0.0
        msg.range_min = float(self.tof_min)
        msg.range_max = float(self.range_max)
        msg.ranges = [float(b) for b in raw]
        msg.intensities = [
            -1.0 if st or m is None else float((m - t0) * 1e-9)
            for m, st in zip(self._meas_ns, stale)]
        return msg

    def _publish(self) -> None:
        now_ns = self._now_ns()
        raw, stale = ring_snapshot(self._beams_raw, self._rx_ns, now_ns,
                                   self._stale_timeout_ns, self.range_max)
        for ch, (st, prev) in enumerate(zip(stale, self._stale_prev)):
            # до первого скана молчим (старт стенда), логируем только потерю живого канала
            if st and not prev and self._rx_ns[ch] is not None:
                self.get_logger().warn(
                    f"ToF ch{ch}: нет скана > {self._stale_timeout_ns / 1e9:.2f}с → "
                    "sentinel + флаг stale")
            elif prev and not st:
                self.get_logger().info(f"ToF ch{ch}: скан восстановлен")
        self._stale_prev = stale
        # канон (RL): min(raw, clip) — бит-в-бит прежнее поведение (>clip → sentinel clip)
        canon = [min(b, self.clip) for b in raw]
        self._pub.publish(self._make_msg(canon))
        self._pub_raw.publish(self._make_msg(raw))
        self._pub_stamped.publish(self._make_stamped(raw, stale, now_ns))
        fl = UInt8MultiArray()
        fl.data = [1 if st else 0 for st in stale]
        self._pub_stale.publish(fl)


def main() -> None:
    rclpy.init()
    node = TofRingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
