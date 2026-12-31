#!/usr/bin/env python3
"""worm_recorder_node — запись эпизодов стенда в профиле worm, формат worm_record_v1 (WORM1 B2-1 п.3).

Запись нужна для паритета быстрой среды со стендом (цель R6) и для экзамена политики.
Формат читает worm-env: worm_env/parity.py::load_record — CSV с заголовком, шаг = control_dt.

Обязательные колонки worm_record_v1 (читать по ИМЕНАМ колонок, не по номерам):
    t                                         с sim от начала эпизода (сигнал «готов»)
    roll_cmd, pitch_cmd, yaw_rate_cmd, thrust_cmd   что ушло автопилоту (/worm/cmd_applied)
    x, y, z, yaw                              ИСТИННАЯ поза Gazebo (м, рад)
    tof0 … tofN-1                             /worm/tof (м); N и оси лучей — tof_angles_deg в meta.json
                                              (с 2026-12-28 восемь лучей через 45°, луч 0 по носу;
                                              записи v0 — шесть лучей через 60°, ключа в meta нет)
Дополнительные (читатель v0 их пропускает):
    cmd_src                                   1 пилот, 2 служебный (взлёт/удержание), 3 таймаут
    roll_gt, pitch_gt, vx_gt, vy_gt, vz_gt    истина Gazebo: наклон; скорость в мире (разность поз)
    height                                    /worm/height (нижний дальномер), м
    roll_imu, pitch_imu                       наклон по оценке автопилота (/mavros/imu/data)
    gyro_x, gyro_y, gyro_z                    угловые скорости IMU, рад/с, кадр тела FLU
    acc_x, acc_y, acc_z                       ускорения IMU, м/с², кадр тела FLU
    floor_guard                               1 — узел команд обнулил наклон пилота у пола
                                              (защита пола worm_cmd_node); в meta — floor_guard_rows
    tof_age                                   возраст замера /worm/tof на момент строки, с
    yaw_ap                                    курс по оценке автопилота (/mavros/imu/data), рад;
                                              колонка yaw — истина Gazebo, пилоту её не давать
    land_cmd                                  1 — команда посадки (/worm/land_cmd), серия P (TASK-213)
    lt_ex, lt_ey, lt_epsi, lt_valid           цель посадки, КАК ЕЁ ВИДЕЛ ПИЛОТ (/worm/land_target): вектор
                                              от дрона к точке в осях корпуса, м; ошибка курса, рад; признак
                                              отсчёта. Без команды — нули
    land_px, land_py, land_pyaw               точка и курс посадки в мире (истина, /worm/land_state);
                                              итог посадки — meta.json, раздел landing
    lt_sx, lt_sy, lt_spsi                     σ цели по трём осям (/worm/land_sigma), м, м, рад

ИСТИННАЯ ПОЗА ИДЁТ ТОЛЬКО В ФАЙЛ. Узел читает её напрямую из gz-transport и ни в один топик
ROS не публикует (цель R3: пилоту истина недоступна).

Границы эпизода: начало — /worm/episode_ready true; конец — следующий /worm/episode_reset,
/worm/record_stop или остановка узла. На эпизод два файла в out_dir/run_id/:
    ep_NNN.csv, ep_NNN.meta.json (мир, поза спавна, время старта стенда и время дампа
    параметров автопилота — для строгой проверки R1 на экзамене, версия кода).
"""
from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Pose2D
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import Bool, Empty, Float32MultiArray, Float64MultiArray, String

from drone_sim import worm_truth
from drone_sim.flight_state import FlightState, StateConfig, specific_force
from drone_sim.tof_model import _DEFAULT_YAML

FORMAT = "worm_record_v1"     # v1 (2026-12-28): число колонок tofN — по числу лучей; + yaw_ap
HEAD_FIELDS = ["t", "roll_cmd", "pitch_cmd", "yaw_rate_cmd", "thrust_cmd", "x", "y", "z", "yaw"]
EXTRA_FIELDS = ["cmd_src", "roll_gt", "pitch_gt", "vx_gt", "vy_gt", "vz_gt", "height",
                "roll_imu", "pitch_imu", "gyro_x", "gyro_y", "gyro_z",
                "acc_x", "acc_y", "acc_z", "tof_age", "floor_guard", "yaw_ap",
                "land_cmd", "lt_ex", "lt_ey", "lt_epsi", "lt_valid", "land_px", "land_py", "land_pyaw",
                "lt_sx", "lt_sy", "lt_spsi",
                # TASK-224: журнал состояний (номера drone_sim/flight_state.STATES) и оценка высоты
                "state_true", "state_est", "alt_z", "alt_vz", "alt_sigma", "alt_floor", "alt_lid",
                "alt_valid", "up_range",
                # событие «перепад пола»: Δ уровня пола со знаком (+ — выше) и σ, м; одна строка на событие,
                # в остальных nan (altitude.py, ключ floor_step_event)
                "alt_floor_step", "alt_floor_step_sigma"]


def fields(n_tof: int) -> list[str]:
    """Колонки записи для n_tof лучей. Читать запись — по ИМЕНАМ колонок, не по номерам."""
    return HEAD_FIELDS + [f"tof{i}" for i in range(n_tof)] + EXTRA_FIELDS


def layer_fields(n_tof: int) -> list[str]:
    """Колонки слоёв сигнала для «светофора» (layer_check.py), приставка — слой:
    s1 — датчик в Gazebo до мостов (темы gz), s2 — то же после транспорта (мост в ROS; для IMU —
    /mavros/imu/data_raw, то есть после автопилота без поправки фильтра). Дальность — ближайшее
    в конусе; «нет отражения» — inf; отсчёта ещё не было — nan. *_age — возраст отсчёта, с."""
    out = []
    for s in ("s1", "s2"):
        out += [f"{s}_gyro_x", f"{s}_gyro_y", f"{s}_gyro_z", f"{s}_acc_x", f"{s}_acc_y", f"{s}_acc_z",
                f"{s}_imu_age"]
        out += [f"{s}_tof{i}" for i in range(n_tof)] + [f"{s}_tof_age", f"{s}_down", f"{s}_down_age"]
    return out


def scan_min(ranges) -> float:
    """Показание датчика из лучей конуса: ближайшее конечное; ни одного — inf («нет отражения»)."""
    vals = [float(r) for r in ranges if math.isfinite(r)]
    return min(vals) if vals else float("inf")


def scan_cone(ranges, offsets, model: str) -> float:
    """Показание бокового датчика из лучей конуса по модели конуса (tof_model.cone_reduce, TASK-205);
    ни одного отражения — inf («нет отражения»). Лучей не столько, сколько углов, — минимум."""
    from drone_sim.tof_model import cone_reduce
    r = [float(x) for x in ranges]
    if offsets is None or len(offsets) != len(r):
        return scan_min(r)
    return cone_reduce(r, offsets, model)


class LayerTap:
    """Последние отсчёты одного слоя (s1 или s2): IMU, боковые каналы, нижний дальномер.
    Пишется из колбэков (в т.ч. из потока gz.transport) — под замком."""

    def __init__(self, n_tof: int, cone_model: str = "min", offsets=None) -> None:
        self.n = n_tof
        self.cone_model, self.offsets = cone_model, offsets
        self._lock = threading.Lock()
        self.imu: tuple | None = None            # (gx, gy, gz, ax, ay, az), время отсчёта
        self.imu_t: float | None = None
        self.tof = [float("nan")] * n_tof
        self.tof_t: list[float | None] = [None] * n_tof
        self.down, self.down_t = float("nan"), None
        self.count: dict[str, int] = {}          # сообщений на поток за эпизод (частоты, тест 2.2)
        self.back: dict[str, int] = {}           # метка времени пошла назад (тест 2.6)
        self._last: dict[str, float] = {}

    def _seen(self, key: str, t: float) -> None:
        self.count[key] = self.count.get(key, 0) + 1
        if t < self._last.get(key, -math.inf):
            self.back[key] = self.back.get(key, 0) + 1
        self._last[key] = t

    def set_imu(self, t: float, g, a) -> None:
        with self._lock:
            self.imu, self.imu_t = (g.x, g.y, g.z, a.x, a.y, a.z), t
            self._seen("imu", t)

    def set_tof(self, ch: int, t: float, ranges) -> None:
        with self._lock:
            self.tof[ch], self.tof_t[ch] = scan_cone(ranges, self.offsets, self.cone_model), t
            self._seen(f"tof{ch}", t)

    def set_down(self, t: float, ranges) -> None:
        with self._lock:
            self.down, self.down_t = scan_min(ranges), t
            self._seen("down", t)

    def take_stats(self) -> dict:
        """Счётчики за эпизод: {поток: сообщений}, {поток: меток назад}; после чтения обнуляются.
        Сброс с переносом часов назад не считается: счёт начинается с первого сообщения эпизода."""
        with self._lock:
            out = {"count": dict(self.count), "time_back": dict(self.back)}
            self.count, self.back, self._last = {}, {}, {}
            return out

    def row(self, now: float) -> list[float]:
        nan = float("nan")
        with self._lock:
            imu = list(self.imu) if self.imu else [nan] * 6
            imu_age = nan if self.imu_t is None else now - self.imu_t
            ages = [now - t for t in self.tof_t if t is not None]
            tof_age = max(ages) if len(ages) == self.n else nan     # самый старый канал
            down_age = nan if self.down_t is None else now - self.down_t
            return [*imu, imu_age, *self.tof, tof_age, self.down, down_age]


BASE_FIELDS = HEAD_FIELDS + [f"tof{i}" for i in range(6)]      # шесть лучей — записи v0
FIELDS = fields(6)


def euler_from_quat(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def parse_reset_info(text: str) -> dict[str, str]:
    """Строка /worm/reset_info «ключ=значение;…» → словарь (чужие и битые куски пропускаются)."""
    out = {}
    for part in text.split(";"):
        k, sep, v = part.partition("=")
        if sep and k.strip() in ("reset_hold", "start", "reset_retries", "estimate_at_ready",
                                     "yaw_requested", "yaw_used"):
            out[k.strip()] = v.strip()
    return out


def _alt_cols(alt) -> list[float]:
    """/worm/alt = [z, vz, σ, пол, крышка, состояние, верить] → state_est, alt_z, vz, σ, пол, крышка, верить."""
    nan = float("nan")
    if not alt or len(alt) < 7:
        return [nan] * 7
    return [alt[5], alt[0], alt[1], alt[2], alt[3], alt[4], alt[6]]


def make_row(t: float, cmd, truth, vel, tof, tof_age: float, height: float, imu,
             n_tof: int = 6, yaw_ap: float = float("nan"), land=None,
             land_sigma=None, state_true: float = float("nan"), alt=None,
             up_range: float = float("nan"), floor_step=None) -> list[str]:
    """Одна строка записи. cmd = (roll, pitch, yaw_rate, thrust, src[, floor_guard]); truth = (x, y, z, yaw,
    roll, pitch); vel = (vx, vy, vz); tof — n_tof дальностей; imu = (roll, pitch, gx, gy, gz,
    ax, ay, az); yaw_ap — курс по оценке автопилота; land = (cmd, ex, ey, epsi, valid, px, py, pyaw) —
    цель посадки (узла цели нет — nan). Нет данных → nan."""
    nan = float("nan")
    cmd = cmd or (nan, nan, nan, nan, nan)
    guard = cmd[5] if len(cmd) > 5 else 0.0
    truth = truth or (nan,) * 6
    tof = (list(tof) if tof else []) + [nan] * n_tof
    imu = imu or (nan,) * 8
    vals = [t, *cmd[:4], *truth[:4], *tof[:n_tof], cmd[4], truth[4], truth[5], *vel, height,
            *imu, tof_age, guard, yaw_ap, *(land or (nan,) * 8), *(land_sigma or (nan,) * 3),
            state_true, *_alt_cols(alt), up_range, *(floor_step or (nan, nan))]
    return [f"{v:.6f}" for v in vals]


def stand_meta(log_dir: Path, session: str = "sim") -> dict:
    """Время старта стенда и время дампа параметров автопилота (для строгой проверки R1)."""
    def read(name: str) -> dict | None:
        try:
            return json.loads((log_dir / name).read_text())
        except (OSError, ValueError):
            return None

    start = read(f"{session}-stand-start.json")
    # профиль worm снимает свой дамп в отдельный файл (.worm) — общий может быть от старого
    # запуска с GPS; берём дамп того профиля, в котором поднят стенд
    worm = bool(start) and start.get("profile") == "worm"
    dump = read(f"{session}-ap-params.worm.meta.json") if worm else None
    return {"stand_start": start,
            "ap_params_dump": dump or read(f"{session}-ap-params.meta.json")}


class WormRecorder(Node):
    def __init__(self) -> None:
        super().__init__("worm_recorder_node")
        p = self.declare_parameter
        self.dt = float(p("control_dt", 0.05).value)
        self.world = str(p("world", os.environ.get("DEFAULT_WORLD", "")).value)
        self.model = str(p("gz_model_name", "iris_claudedrone").value)
        root = str(p("out_dir", "").value) or os.path.join(
            os.environ.get("DRONE_MEDIA_ROOT", "/data/drone_media"), "sim", "worm_records")
        run_id = str(p("run_id", "").value) or time.strftime("%Y%m%d-%H%M%S")
        self.dir = Path(root) / run_id
        self.log_dir = Path(str(p("log_dir", os.environ.get("LOG_DIR", "/tmp/sim-logs")).value))
        self.session = str(p("session", "sim").value)

        self._lock = threading.Lock()
        self._truth: tuple | None = None          # x, y, z, yaw, roll, pitch
        self._truth_t: float | None = None
        self._vel = (float("nan"),) * 3
        self._cmd: tuple | None = None
        self._tof: list[float] | None = None
        self._yaw_ap = float("nan")
        from drone_sim.geometry import DroneGeometry
        from drone_sim.tof_model import TofModel
        tm = TofModel.load()
        ring = tm.angles_deg or tuple(DroneGeometry.load().sensor_angles_deg)
        self.tof_angles = [float(a) for a in ring]
        self.n_tof = len(self.tof_angles)
        self.beam_mount = self._beam_mount(tm)
        self.record_layers = bool(p("record_layers", True).value)
        self.fields = fields(self.n_tof) + (layer_fields(self.n_tof) if self.record_layers else [])
        offs = tm.ray_angles_rad()
        self.s1 = LayerTap(self.n_tof, tm.cone_model, offs)
        self.s2 = LayerTap(self.n_tof, tm.cone_model, offs)
        self._tof_t: float | None = None
        self._height = float("nan")
        self._imu: tuple | None = None
        self._spawn: Pose2D | None = None
        self._f = None
        self._w = None
        self._t0 = 0.0
        self._n = 0
        self._ep = 0

        gz_topic = f"/world/{self.world}/dynamic_pose/info"
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        self._gz = GzNode()
        if not self._gz.subscribe(Pose_V, gz_topic, self._gz_cb):
            raise SystemExit(f"worm_recorder_node: gz subscribe {gz_topic} не удался")

        if self.record_layers:
            self._tap_layers()
        self.create_subscription(Float32MultiArray, "/worm/cmd_applied", self._cmd_cb, 10)
        self.create_subscription(LaserScan, "/worm/tof", self._tof_cb, 10)
        self.create_subscription(Range, "/worm/height", self._height_cb, 10)
        # цель посадки (серия P): что видел пилот и где точка посадки — в колонки записи
        self._lt: tuple | None = None
        self._lstate: tuple | None = None
        self.create_subscription(Float32MultiArray, "/worm/land_target", self._lt_cb, 10)
        self.create_subscription(Float32MultiArray, "/worm/land_state", self._lstate_cb, 10)
        self._lsigma: tuple | None = None
        self.create_subscription(Float32MultiArray, "/worm/land_sigma", self._lsigma_cb, 10)
        self.create_subscription(Imu, "/mavros/imu/data", self._imu_cb, qos_profile_sensor_data)
        self._alt, self._up, self._prev_vel = None, float("nan"), None
        cfg = StateConfig.load(_DEFAULT_YAML)
        self.fs_true, self.fs_cfg = FlightState(cfg, 1, truth=True), cfg
        self._step_event: list | None = None       # событие «перепад пола», ещё не записанное строкой
        self.create_subscription(Float32MultiArray, "/worm/alt", self._alt_cb, 10)
        self._lidar: list = []                     # отсчёты лидара эпизода (WORM_LIDAR=1): ep_NNN.lidar.csv
        self.create_subscription(Float64MultiArray, "/worm/lidar", self._lidar_cb, 100)
        self.create_subscription(LaserScan, "/drone/tf_luna_up",
                                 lambda m: setattr(self, "_up", float(m.ranges[0]) if m.ranges else float("nan")),
                                 qos_profile_sensor_data)
        # истина конца эпизода (положение, скорости, касания стен и пола) — в meta.json (в ROS не публикуется, цель R3);
        # считается при закрытии записи, пилоту в полёте не даётся
        from drone_sim import worm_truth
        self.z_rest = float(p("z_rest_m", 0.22).value)          # z стоящего на полу дрона
        self.drone_radius = float(DroneGeometry.load().prop_tip)
        gpath = worm_truth.find_geometry(self.world)
        self._surfaces = worm_truth.load_surfaces(gpath) if gpath else None
        self._floor_step = worm_truth.load_floor_step(gpath) if gpath else None      # ступень пола мира
        self.get_logger().info(f"геометрия мира для касаний стен: {gpath or 'нет (поля стен будут null)'}")
        self.create_subscription(Bool, "/worm/episode_ready", self._ready_cb, 10)
        self.create_subscription(Pose2D, "/worm/episode_reset", self._reset_cb, 10)
        self.create_subscription(Pose2D, "/worm/episode_reset_ground", self._reset_cb, 10)
        self.create_subscription(Empty, "/worm/record_stop", lambda _m: self._close("stop"), 10)
        self._reset_info: dict[str, str] = {}
        self._assist = False
        self.create_subscription(String, "/worm/reset_info", self._info_cb, 10)
        self.create_subscription(Bool, "/worm/measure_assist",
                                 lambda m: setattr(self, "_assist", bool(m.data)), 10)
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f"worm_recorder_node: {FORMAT}, шаг {self.dt} с sim → {self.dir}; истина Gazebo "
            f"{gz_topic} (только в файл)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _tap_layers(self) -> None:
        """Подписки слоёв s1 (темы Gazebo до мостов) и s2 (после моста в ROS, сырой IMU автопилота)."""
        from gz.msgs10.imu_pb2 import IMU as GzImu
        from gz.msgs10.laserscan_pb2 import LaserScan as GzScan
        from gz.transport13 import SubscribeOptions

        def stamp(h) -> float:
            return h.stamp.sec + h.stamp.nsec * 1e-9

        slow = SubscribeOptions()
        slow.msgs_per_sec = 100                     # IMU в Gazebo 1000 Гц — записи хватит 100
        imu_topic = next((t for t in self._gz.topic_list()
                          if t.startswith(f"/world/{self.world}/") and t.endswith("/imu_sensor/imu")), "")
        got = []
        if imu_topic and self._gz.subscribe(GzImu, imu_topic, lambda m: self.s1.set_imu(
                stamp(m.header), m.angular_velocity, m.linear_acceleration), slow):
            got.append(imu_topic)
        for ch in range(self.n_tof):
            if self._gz.subscribe(GzScan, f"/drone/vl53l0x/ch{ch}",
                                  lambda m, ch=ch: self.s1.set_tof(ch, stamp(m.header), m.ranges)):
                got.append(f"ch{ch}")
        if self._gz.subscribe(GzScan, "/drone/tf_luna_down",
                              lambda m: self.s1.set_down(stamp(m.header), m.ranges)):
            got.append("down")
        self.layer_sources = {
            "s1": got, "s2": ["/mavros/imu/data_raw", "/drone/vl53l0x/ch* (ROS)", "/drone/tf_luna_down (ROS)"],
            "frames": "s1 IMU — оси датчика модели (вперёд, вправо, вниз); s2 IMU — оси ROS (вперёд, "
                      "влево, вверх): y и z противоположны по знаку",
            "s2_imu_age": "от момента прихода в узел: метка MAVROS не во времени симуляции"}

        def rstamp(h) -> float:
            return h.stamp.sec + h.stamp.nanosec * 1e-9

        # метка времени у MAVROS — НЕ время симуляции (часы автопилота, приведённые к настенным),
        # поэтому возраст сырого IMU считаем от момента прихода в узел (замер 2026-12-29)
        self.create_subscription(Imu, "/mavros/imu/data_raw", lambda m: self.s2.set_imu(
            self._now(), m.angular_velocity, m.linear_acceleration), qos_profile_sensor_data)
        for ch in range(self.n_tof):
            self.create_subscription(LaserScan, f"/drone/vl53l0x/ch{ch}",
                                     lambda m, ch=ch: self.s2.set_tof(ch, rstamp(m.header), m.ranges),
                                     qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/drone/tf_luna_down",
                                 lambda m: self.s2.set_down(rstamp(m.header), m.ranges),
                                 qos_profile_sensor_data)
        self.get_logger().info(f"слои сигнала в записи: s1 (Gazebo) {got}; s2 (ROS и сырой IMU автопилота)")

    # ── входы ──
    def _gz_cb(self, msg) -> None:
        for pose in msg.pose:
            if pose.name != self.model:
                continue
            q = pose.orientation
            roll, pitch, yaw = euler_from_quat(q.w, q.x, q.y, q.z)
            st = msg.header.stamp
            t = st.sec + st.nsec * 1e-9
            new = (pose.position.x, pose.position.y, pose.position.z, yaw, roll, pitch)
            with self._lock:
                if self._truth is not None and self._truth_t is not None and t > self._truth_t:
                    d = t - self._truth_t
                    a = 1.0 - math.exp(-d / 0.05)          # сглаживание разностной скорости
                    raw = tuple((new[i] - self._truth[i]) / d for i in range(3))
                    old = tuple(0.0 if math.isnan(v) else v for v in self._vel)
                    self._vel = tuple(old[i] + a * (raw[i] - old[i]) for i in range(3))
                self._truth, self._truth_t = new, t
            return

    def _cmd_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 5:
            self._cmd = tuple(float(v) for v in m.data[:6])

    def _tof_cb(self, m: LaserScan) -> None:
        self._tof = [float(v) for v in m.ranges[:self.n_tof]]
        self._tof_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _lt_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 4:
            self._lt = tuple(float(v) for v in m.data[:4])

    def _lstate_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 4:
            self._lstate = tuple(float(v) for v in m.data[:4])

    def _lsigma_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 3:
            self._lsigma = tuple(float(v) for v in m.data[:3])

    def _land(self) -> tuple | None:
        if self._lt is None or self._lstate is None:
            return None
        return (self._lstate[0], *self._lt, *self._lstate[1:])

    def _alt_cb(self, m: Float32MultiArray) -> None:
        self._alt = list(m.data)
        if self._w is not None and len(self._alt) >= 9 and math.isfinite(self._alt[7]):   # событие — одним сообщением
            self._step_event = self._alt[7:9]

    def _state_true(self, truth, vel) -> float:
        """Состояние по истине: поза и скорость Gazebo, зазор до стен мира по кончикам винтов."""
        if truth is None or vel is None:
            return float("nan")
        v = np.array([vel[:3]], float)
        prev = v if self._prev_vel is None else self._prev_vel
        self._prev_vel = v
        f, a = specific_force(v, prev, self.dt, self.fs_cfg, self.fs_cfg.truth_dv_mps)
        x, y, z, _, roll, pitch = truth[:6]
        tilt = np.arccos(np.clip(np.cos(roll) * np.cos(pitch), -1.0, 1.0))
        gap = None
        if self._surfaces:
            gap = np.array([float(worm_truth.wall_clearance([x, y], *self._surfaces)[0]) - self.drone_radius])
        z = z - float(worm_truth.floor_offset(x, y, self._floor_step)[0])           # над местным полом
        return float(self.fs_true.update(self.dt, np.array([z - self.z_rest]), np.array([tilt]),
                                         np.array([tilt]), f, a, gap)[0])

    def _lidar_cb(self, m: Float64MultiArray) -> None:
        if self._w is None or len(m.data) < 4:
            return
        roll = pitch = float("nan")
        if self._imu is not None:
            roll, pitch = self._imu[0], self._imu[1]
        self._lidar.append((*m.data[:4], roll, pitch))

    def _write_lidar(self, csv_path: Path) -> None:
        """ep_NNN.lidar.csv (flight-record п.17): t — те же часы, что в основной записи."""
        if not self._lidar:
            return
        path = csv_path.with_suffix(".lidar.csv")
        with path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "angle", "range", "hit", "roll", "pitch"])
            for t, angle, rng, hit, roll, pitch in self._lidar:
                if t >= self._t0:
                    w.writerow([f"{t - self._t0:.4f}", f"{angle:.5f}", f"{rng:.3f}", int(hit), f"{roll:.5f}", f"{pitch:.5f}"])
        import yaml
        c = yaml.safe_load(_DEFAULT_YAML.read_text())["lidar_stand"]
        self._meta["lidar"] = {"offset_m": 0.025, "height_m": 0.151, "range_max_m": 8.0,
                               "speed_deg_s": c["speed_deg_s"], "rate_hz": c["rate_hz"], "source": "stand"}

    def _height_cb(self, m: Range) -> None:
        self._height = float(m.range)

    def _imu_cb(self, m: Imu) -> None:
        q, g, a = m.orientation, m.angular_velocity, m.linear_acceleration
        roll, pitch, self._yaw_ap = euler_from_quat(q.w, q.x, q.y, q.z)
        self._imu = (roll, pitch, g.x, g.y, g.z, a.x, a.y, a.z)

    def _info_cb(self, m: String) -> None:
        self._reset_info = parse_reset_info(m.data)

    def _reset_cb(self, m: Pose2D) -> None:
        self._close("reset")
        self._spawn = m

    def _ready_cb(self, m: Bool) -> None:
        if m.data:
            self._open()

    def _beam_mount(self, tm) -> dict:
        """Установки лучей для meta; высота начала луча — из model.sdf пакета (поза vl53l0x_0)."""
        from drone_sim.geometry import DroneGeometry
        from drone_sim.tof_model import beam_mount, sensor_z_from_sdf
        z = None
        try:
            from ament_index_python.packages import get_package_share_directory
            sdf = Path(get_package_share_directory("drone_sim")) / "models" / "iris_claudedrone" / "model.sdf"
            z = sensor_z_from_sdf(sdf) if sdf.is_file() else None
        except Exception:  # noqa: BLE001 — нет установки пакета: высота «не знаю», а не выдумка
            pass
        return beam_mount(tm, DroneGeometry.load().sensor_ring_r, self.tof_angles, z)

    # ── файл ──
    def _open(self) -> None:
        self._close("reopen")
        self.dir.mkdir(parents=True, exist_ok=True)
        self._ep += 1
        base = self.dir / f"ep_{self._ep:03d}"
        self._f = base.with_suffix(".csv").open("w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(self.fields)
        self._t0, self._n, self._guard_rows = self._now(), 0, 0
        self.fs_true.reset(np.ones(1, bool))
        self._prev_vel, self._alt = None, None
        self._lidar = []
        self.s1.take_stats()                       # счётчики потоков — с начала эпизода
        self.s2.take_stats()
        self._meta_path = base.with_suffix(".meta.json")
        sp = self._spawn
        self._meta = {
            "format": FORMAT, "fields": self.fields, "control_dt": self.dt, "world": self.world,
            # оси боковых дальномеров в системе дрона (+ против часовой), порядок tof0…tofN-1
            "tof_angles_deg": self.tof_angles,
            # установки лучей (S-S1, TASK-205): радиус, высота, наклон, конус, пределы, «нет отражения»,
            # модель конуса и правило наклона на момент замера — точки лучей без кода стенда
            "beam_mount": self.beam_mount,
            # sources — откуда взяты колонки s1_*, s2_*; verdict — итог слоёв эпизода, вписывает
            # layer_check.py --write-meta (отчёт серии worm_episodes.py зовёт его сам), до того None
            "layers": {"sources": getattr(self, "layer_sources", None), "verdict": None},
            "episode": self._ep, "sim_t0": self._t0, "wall_start": time.strftime("%F %T"),
            # yaw — курс, с которым дрон реально поставлен (перенос курс не меняет, TASK-173);
            # yaw_requested — что просили в сбросе
            "spawn": None if sp is None else {
                "x": sp.x, "y": sp.y,
                "yaw": float(self._reset_info.get("yaw_used", sp.theta)),
                "yaw_requested": float(self._reset_info.get("yaw_requested", sp.theta))},
            # reset_hold: truth — точку до «готов» держал узел сброса по истинной позе Gazebo;
            # measure_assist — скрипт замеров добавлял наклон удержания по истине (не для обучения)
            "reset_hold": self._reset_info.get("reset_hold", "unknown"),
            "start": self._reset_info.get("start", "unknown"), "measure_assist": self._assist,
            # проверка оценки автопилота перед «готов» (worm_reset_node, фаза estimate):
            # сколько раз сброс повторялся и что показывал IMU стоящего дрона в момент «готов»
            "reset_retries": int(self._reset_info.get("reset_retries", "0") or 0),
            "estimate_at_ready": self._reset_info.get("estimate_at_ready", "unknown"),
            "code_sha": _git_sha(), **stand_meta(self.log_dir, self.session)}
        self._meta_path.write_text(json.dumps(self._meta, ensure_ascii=False, indent=2) + "\n")
        self.get_logger().info(f"запись эпизода {self._ep} → {base}.csv")

    def _close(self, why: str) -> None:
        if self._f is None:
            return
        csv_path = Path(self._f.name)
        self._f.close()
        self._f = self._w = None
        self._write_lidar(csv_path)
        from drone_sim import worm_truth
        try:
            segs, circ = self._surfaces if self._surfaces else (None, None)
            truth = worm_truth.truth_from_csv(csv_path, self.drone_radius, self.z_rest, segs, circ,
                                              self._floor_step)
        except Exception as e:  # noqa: BLE001 — запись важнее итога: файл уже закрыт
            truth = {"error": str(e)}
        self._meta.update({"rows": self._n, "duration_s": self._n * self.dt, "closed_by": why,
                           "floor_guard_rows": self._guard_rows, "truth": truth})
        try:                                       # итог посадки по цели (серия P): промах при касании
            self._meta["landing"] = worm_truth.landing_from_csv(csv_path, truth)
        except Exception as e:  # noqa: BLE001
            self._meta["landing"] = {"error": str(e)}
        if self.record_layers:                     # сообщений на поток и меток времени назад за эпизод
            self._meta["layer_stats"] = {"s1": self.s1.take_stats(), "s2": self.s2.take_stats()}
        self._meta_path.write_text(json.dumps(self._meta, ensure_ascii=False, indent=2) + "\n")
        self.get_logger().info(f"эпизод {self._ep} закрыт ({why}): {self._n} строк")

    def _tick(self) -> None:
        if self._w is None:
            return
        now = self._now()
        with self._lock:
            truth, vel = self._truth, self._vel
        age = float("nan") if self._tof_t is None else now - self._tof_t
        row = make_row(now - self._t0, self._cmd, truth, vel, self._tof, age,
                       self._height, self._imu, n_tof=self.n_tof, yaw_ap=self._yaw_ap, land=self._land(), land_sigma=self._lsigma,
                       state_true=self._state_true(truth, vel), alt=self._alt, up_range=self._up,
                       floor_step=self._step_event)
        self._step_event = None
        if self.record_layers:
            row += [f"{v:.6f}" for v in self.s1.row(now) + self.s2.row(now)]
        self._w.writerow(row)
        self._n += 1
        if self._cmd is not None and len(self._cmd) > 5 and self._cmd[5] > 0.5:
            self._guard_rows += 1


def _git_sha() -> str:
    try:
        here = Path(__file__).resolve().parent
        return subprocess.run(["git", "-C", str(here), "rev-parse", "--short", "HEAD"],
                              capture_output=True, text=True, timeout=5).stdout.strip()
    except Exception:  # noqa: BLE001
        return ""


def main() -> None:
    rclpy.init()
    node = WormRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._close("shutdown")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
