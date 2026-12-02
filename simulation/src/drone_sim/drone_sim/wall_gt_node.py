#!/usr/bin/env python3
"""wall_gt_node — privileged GT-геометрия стены для критика + reward (v5-krot Этап-1).

Контракт v2 §4 + ответ research 12:4x (п.3). Sim — ЕДИНСТВЕННЫЙ источник истинной
геометрии: считает аналитически из дескриптора арены + истинной позы, БЕЗ сенсор-шума
(шум живёт в obs/DR). Критик асимметричный (privileged) и reward тейк-4 строятся ОТСЮДА.

ВХОД:
    pose-источник — param pose_source (WORM1 B1-6 п.5, ЯВНО пишется в лог и в stamped-топик):
        "gz"   — ИСТИННАЯ поза Gazebo: gz-transport /world/<world>/dynamic_pose/info
                 (gz.msgs.Pose_V с ИМЕНАМИ; берём модель gz_model_name). Скорость —
                 разностная производная истинной позы по sim-time. Это ground truth.
                 krot_bridges.launch.py ставит его ОСНОВНЫМ (gt_source:=gz) — запись и reward.
        "odom" — EKF-одометрия MAVROS (param pose_topic, default /mavros/local_position/odom).
                 НЕ ground truth: это оценка автопилота (на SITL fake-GPS odom≈GT ~1см,
                 без GPS разойдётся). Default самого узла (прежнее поведение при ручном
                 запуске); twist в odom — в кадре тела (child_frame base_link) →
                 переводим в мир body_to_world (закрыто тестом на записи, test_wall_gt.py).
        Молчаливого отката gz→odom НЕТ: если gz-поза не идёт — громкая ошибка в лог,
        топик молчит (подмена источника GT скрытно недопустима).
    arena-дескриптор (param arena, *.arena.yaml): followable-стены + все препятствия
ВЫХОД (proposal-имя, согласовать с interface):
    /krot/wall_gt   std_msgs/Float32MultiArray, 12 float:
      [0]=x [1]=y [2]=yaw [3]=vx [4]=vy           ← истинная поза+скорость (мир)
      [5]=d_perp(ЦЕНТР→стена GT; standoff-петля конвертит beam=d_perp−sensor_ring_r; LOCK a8ac4d0)
      [6]=t_x [7]=t_y    ← касательная (unit, мир)
      [8]=n_x [9]=n_y    ← нормаль (unit, мир, стена→дрон)
      [10]=validity (1.0 если followable-стена в range R_usable иначе 0.0)
      [11]=min_obstacle_dist (до ЛЮБОГО препятствия, центр дрона; collision/no-graze)
    /krot/wall_gt_stamped   mavros_msgs/DebugValue (B1-6 п.3; старый топик остаётся):
      header.stamp = время ИЗМЕРЕНИЯ позы (gz: sim-time из Pose_V; odom: время приёма
                     по часам узла — MAVROS штампует не sim-time), НЕ время публикации;
      header.frame_id = "world" (gz) | "map" (odom);  name = "wall_gt:<pose_source>";
      type = TYPE_DEBUG_FLOAT_ARRAY;  data = те же 12 float.

ДЕСКРИПТОР АРЕНЫ (*.arena.yaml):
    followable:                       # стены, которые ведём (для d_perp/t̂/n̂)
      - {type: segment, p1: [x,y], p2: [x,y]}
      - {type: circle, center: [x,y], radius: R, inside: true}
    obstacles:                        # ВСЁ для min_obstacle_dist (стены+столбы)
      - {type: segment, p1: [x,y], p2: [x,y]}
      - {type: circle, center: [x,y], radius: R, inside: true}
    r_usable: 1.2                     # дальше → validity=0 (стена «не видна»)
"""
from __future__ import annotations

import math
import glob
import threading
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from mavros_msgs.msg import DebugValue
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray

from drone_sim.geometry import DroneGeometry


def _resolve_arena(arena: str) -> str:
    """Принять ПУТЬ или ИМЯ арены → полный путь к <name>.arena.yaml. Громкая ошибка иначе.

    Робастность (gotcha rl-lab 20:3x): `arena:=v5_p0_straight` (имя) раньше тихо валил ноду
    → publisher=0. Теперь имя резолвится через installed share, и при провале — внятный SystemExit.
    """
    if arena and Path(arena).is_file():
        return arena
    tried = [arena]
    if arena:
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory("drone_sim")
            cands = [
                f"{share}/worlds/v5_krot/{arena}/{arena}.arena.yaml",
                *glob.glob(f"{share}/worlds/**/{arena}.arena.yaml", recursive=True),
                *glob.glob(f"{share}/worlds/**/{arena}/{arena}.arena.yaml", recursive=True),
            ]
            tried += cands
            for c in cands:
                if Path(c).is_file():
                    return c
        except Exception:  # noqa: BLE001 — share-lookup опционален
            pass
    raise SystemExit(
        "wall_gt_node: arena-дескриптор не найден. Передай ПОЛНЫЙ путь к <name>.arena.yaml "
        f"или ИМЯ арены (резолвится в share). Пробовал: {[t for t in tried if t]}"
    )


def _yaw_from_quat(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def _nearest_on_segment(px, py, ax, ay, bx, by):
    """Ближайшая точка на отрезке a→b к (px,py); + касательная (unit, направление a→b)."""
    abx, aby = bx - ax, by - ay
    seg2 = abx * abx + aby * aby
    if seg2 < 1e-12:
        return ax, ay, 1.0, 0.0
    t = ((px - ax) * abx + (py - ay) * aby) / seg2
    t = max(0.0, min(1.0, t))
    qx, qy = ax + t * abx, ay + t * aby
    L = math.hypot(abx, aby)
    return qx, qy, abx / L, aby / L


def _wall_geom(px, py, wall):
    """→ (dist, qx, qy, tx, ty): дист до стены, ближайшая точка, касательная (unit)."""
    if wall["type"] == "segment":
        ax, ay = wall["p1"]
        bx, by = wall["p2"]
        qx, qy, tx, ty = _nearest_on_segment(px, py, ax, ay, bx, by)
        return math.hypot(px - qx, py - qy), qx, qy, tx, ty
    if wall["type"] == "circle":
        cx, cy = wall["center"]
        R = float(wall["radius"])
        r = math.hypot(px - cx, py - cy)
        if r < 1e-9:
            return R, cx + R, cy, 0.0, 1.0
        ux, uy = (px - cx) / r, (py - cy) / r        # центр→дрон
        qx, qy = cx + R * ux, cy + R * uy            # ближайшая точка на окружности
        dist = abs(R - r)
        tx, ty = -uy, ux                             # касательная = rot90 радиали (CCW)
        return dist, qx, qy, tx, ty
    raise ValueError(f"unknown wall type: {wall['type']}")


def body_to_world(vbx: float, vby: float, yaw: float) -> tuple[float, float]:
    """Скорость из кадра тела (FLU, odom.twist при child_frame base_link) → мир (ENU).

    Проверено на записи MAVROS (test_wall_gt.py::test_body_to_world_on_recording):
    повёрнутый twist совпадает с производной позы, сырой — нет.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    return vbx * c - vby * s, vbx * s + vby * c


def compute_wall_gt(px: float, py: float, yaw: float, vx: float, vy: float,
                    followable: list, obstacles: list, r_usable: float) -> list[float]:
    """Чистая геометрия → 12 float /krot/wall_gt (формат — docstring модуля)."""
    # followable: выбираем БЛИЖАЙШУЮ стену
    best = None
    for w in followable:
        dist, qx, qy, tx, ty = _wall_geom(px, py, w)
        if best is None or dist < best[0]:
            best = (dist, qx, qy, tx, ty)
    dist, qx, qy, tx, ty = best
    # нормаль стена→дрон (unit)
    nx, ny = px - qx, py - qy
    nlen = math.hypot(nx, ny)
    if nlen > 1e-9:
        nx, ny = nx / nlen, ny / nlen
    else:
        nx, ny = 0.0, 0.0
    # d_perp = ЦЕНТР→стена (GT, БЕЗ конверсии) — контракт-LOCK a8ac4d0 (research 15:4x):
    # wall_gt отдаёт CENTER, потребитель standoff-петли конвертит в BEAM сам:
    #   d_perp_beam = d_perp_center − sensor_ring_r (= 0.10)  ПЕРЕД сравнением с d* (beam).
    # Так нет двойного вычитания; collision (min_obs ниже) — тоже center < prop_tip.
    d_perp = dist
    validity = 1.0 if dist <= r_usable else 0.0
    # min_obstacle_dist по ВСЕМ препятствиям
    min_obs = float("inf")
    for w in obstacles:
        d = _wall_geom(px, py, w)[0]
        if d < min_obs:
            min_obs = d
    return [float(v) for v in (px, py, yaw, vx, vy,
                               d_perp, tx, ty, nx, ny, validity, min_obs)]


class PoseDifferentiator:
    """Мировая скорость из последовательности истинных поз (gz) разностью по времени.

    min_dt_s: база дифференцирования — берём опорный отсчёт не ближе min_dt (поза gz
    идёт чаще шага оценки; слишком малая база = шум квантования времени).
    Скачок времени назад (рестарт sim) или разрыв > max_dt → сброс, скорость 0.
    """

    def __init__(self, min_dt_s: float = 0.04, max_dt_s: float = 0.5) -> None:
        self.min_dt = min_dt_s
        self.max_dt = max_dt_s
        self._ref: tuple[float, float, float] | None = None   # (t, x, y)
        self.vx = 0.0
        self.vy = 0.0

    def update(self, t: float, x: float, y: float) -> tuple[float, float]:
        if self._ref is None:
            self._ref = (t, x, y)
            return self.vx, self.vy
        dt = t - self._ref[0]
        if dt < 0.0 or dt > self.max_dt:
            self._ref = (t, x, y)
            self.vx = self.vy = 0.0
        elif dt >= self.min_dt:
            self.vx = (x - self._ref[1]) / dt
            self.vy = (y - self._ref[2]) / dt
            self._ref = (t, x, y)
        return self.vx, self.vy


POSE_SOURCES = ("odom", "gz")


class WallGtNode(Node):
    def __init__(self) -> None:
        super().__init__("wall_gt_node")
        g = DroneGeometry.load()
        self.declare_parameter("arena", "")
        # источник позы — ЯВНО (B1-6 п.5): "gz" = истинная поза Gazebo (ground truth),
        # "odom" = EKF-одометрия (НЕ ground truth). См. docstring модуля.
        self.declare_parameter("pose_source", "odom")
        self.declare_parameter("pose_topic", "/mavros/local_position/odom")   # для odom
        self.declare_parameter("world", "")                  # gz-мир (для gz); "" → env DEFAULT_WORLD
        self.declare_parameter("gz_model_name", "iris_claudedrone")
        self.declare_parameter("gz_pose_topic", "")          # "" → /world/<world>/dynamic_pose/info
        self.declare_parameter("gz_vel_min_dt_s", 0.04)      # база дифференцирования скорости
        self.declare_parameter("pose_timeout_s", 1.0)        # поза молчит > N → громкая ошибка, топик молчит
        self.declare_parameter("stamped_topic", "/krot/wall_gt_stamped")
        self.declare_parameter("out_topic", "/krot/wall_gt")
        self.declare_parameter("rate_hz", g.control_hz)
        arena_path = _resolve_arena(self.get_parameter("arena").value)
        spec = yaml.safe_load(Path(arena_path).read_text())
        self.followable = spec.get("followable", [])
        self.obstacles = spec.get("obstacles", self.followable)
        self.r_usable = float(spec.get("r_usable", 1.2))
        if not self.followable:
            raise SystemExit(f"{arena_path}: пустой followable — нечего вести")

        self.pose_source = str(self.get_parameter("pose_source").value)
        if self.pose_source not in POSE_SOURCES:
            raise SystemExit(f"wall_gt_node: pose_source={self.pose_source!r} — допустимо {POSE_SOURCES}")

        self._lock = threading.Lock()      # gz-transport зовёт callback из своего потока
        self._x = self._y = self._yaw = 0.0
        self._vx = self._vy = 0.0
        self._stamp_ns = 0                 # время ИЗМЕРЕНИЯ позы
        self._rx_ns: int | None = None     # время ПРИЁМА (часы узла) — для таймаута
        self._have_pose = False
        self._pose_lost = False            # edge-детект лога
        self._pose_timeout_ns = int(float(self.get_parameter("pose_timeout_s").value) * 1e9)

        if self.pose_source == "gz":
            import os
            world = str(self.get_parameter("world").value) or os.environ.get("DEFAULT_WORLD", "")
            self._gz_model = str(self.get_parameter("gz_model_name").value)
            self._gz_topic = (str(self.get_parameter("gz_pose_topic").value)
                              or f"/world/{world}/dynamic_pose/info")
            if not world and not str(self.get_parameter("gz_pose_topic").value):
                raise SystemExit("wall_gt_node: pose_source=gz требует world (param или env "
                                 "DEFAULT_WORLD) либо gz_pose_topic")
            self._diff = PoseDifferentiator(
                min_dt_s=float(self.get_parameter("gz_vel_min_dt_s").value))
            # gz-transport напрямую: Pose_V c ИМЕНАМИ (ros_gz_bridge → PoseArray имена теряет).
            # GZ_PARTITION наследуется из env стенда (как у reset_node).
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GzNode
            self._gz_node = GzNode()
            if not self._gz_node.subscribe(Pose_V, self._gz_topic, self._gz_cb):
                raise SystemExit(f"wall_gt_node: gz subscribe {self._gz_topic} не удался")
            src_desc = (f"pose_source=gz — ИСТИННАЯ поза Gazebo {self._gz_topic} "
                        f"(модель {self._gz_model}), GZ_PARTITION="
                        f"{os.environ.get('GZ_PARTITION', '<не задан>')}")
        else:
            sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                    history=HistoryPolicy.KEEP_LAST, depth=10)
            self.create_subscription(Odometry, self.get_parameter("pose_topic").value,
                                     self._odom_cb, sensor_qos)
            src_desc = (f"pose_source=odom — EKF-одометрия {self.get_parameter('pose_topic').value} "
                        "(⚠ НЕ ground truth: оценка автопилота)")
        self._pub = self.create_publisher(
            Float32MultiArray, self.get_parameter("out_topic").value, 10)
        self._pub_stamped = self.create_publisher(
            DebugValue, self.get_parameter("stamped_topic").value, 10)
        rate = float(self.get_parameter("rate_hz").value)
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f"wall_gt_node: arena={Path(arena_path).name} "
            f"({len(self.followable)} followable, {len(self.obstacles)} obstacles, "
            f"r_usable={self.r_usable}) → {self.get_parameter('out_topic').value} @ {rate:.0f}Hz; "
            f"{src_desc}; use_sim_time={self.get_parameter('use_sim_time').value}"
        )

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _odom_cb(self, m: Odometry) -> None:
        p = m.pose.pose.position
        yaw = _yaw_from_quat(m.pose.pose.orientation)
        # odom.twist — в child_frame (base_link на ArduPilot/MAVROS) → переводим в мир
        vx, vy = body_to_world(m.twist.twist.linear.x, m.twist.twist.linear.y, yaw)
        now_ns = self._now_ns()
        with self._lock:
            self._x, self._y, self._yaw = p.x, p.y, yaw
            self._vx, self._vy = vx, vy
            self._stamp_ns = now_ns        # MAVROS-stamp не sim-time → время приёма
            self._rx_ns = now_ns
            self._have_pose = True

    def _gz_cb(self, msg) -> None:
        """gz.msgs.Pose_V (поток gz-transport): поза модели gz_model_name в мире."""
        for pose in msg.pose:
            if pose.name != self._gz_model:
                continue
            st = msg.header.stamp
            stamp_ns = int(st.sec) * 1_000_000_000 + int(st.nsec)
            yaw = _yaw_from_quat(pose.orientation)
            x, y = float(pose.position.x), float(pose.position.y)
            now_ns = self._now_ns()
            with self._lock:
                self._vx, self._vy = self._diff.update(stamp_ns * 1e-9, x, y)
                self._x, self._y, self._yaw = x, y, yaw
                self._stamp_ns = stamp_ns if stamp_ns > 0 else now_ns
                self._rx_ns = now_ns
                self._have_pose = True
            return

    def _publish(self) -> None:
        with self._lock:
            have, rx_ns, stamp_ns = self._have_pose, self._rx_ns, self._stamp_ns
            px, py, yaw, vx, vy = self._x, self._y, self._yaw, self._vx, self._vy
        if not have:
            return
        lost = (self._now_ns() - rx_ns) > self._pose_timeout_ns
        if lost:
            if not self._pose_lost:
                self._pose_lost = True
                self.get_logger().error(
                    f"wall_gt: поза ({self.pose_source}) молчит > "
                    f"{self._pose_timeout_ns / 1e9:.1f}с — топик МОЛЧИТ "
                    "(старую позу не республикую, источник не подменяю)")
            return
        if self._pose_lost:
            self._pose_lost = False
            self.get_logger().info(f"wall_gt: поза ({self.pose_source}) восстановлена")

        data = compute_wall_gt(px, py, yaw, vx, vy,
                               self.followable, self.obstacles, self.r_usable)
        msg = Float32MultiArray()
        msg.data = data
        self._pub.publish(msg)

        st = DebugValue()
        st.header.stamp.sec = int(stamp_ns // 1_000_000_000)
        st.header.stamp.nanosec = int(stamp_ns % 1_000_000_000)
        st.header.frame_id = "world" if self.pose_source == "gz" else "map"
        st.index = -1
        st.array_id = -1
        st.name = f"wall_gt:{self.pose_source}"
        st.type = DebugValue.TYPE_DEBUG_FLOAT_ARRAY
        st.data = data
        self._pub_stamped.publish(st)


def main() -> None:
    rclpy.init()
    node = WallGtNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
