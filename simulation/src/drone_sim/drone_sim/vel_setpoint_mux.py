#!/usr/bin/env python3
"""vel_setpoint_mux — склейка RL-скорости (мир) + нос-слейв yaw → MAVROS setpoint.

v5-krot Этап-1. РАЗВЯЗКА: пилот (RL) публикует ЧИСТУЮ 2D мировую скорость; нос ведёт
отдельный yaw_slave_node. Этот mux сводит их в ОДИН PositionTarget и шлёт в ArduPilot.
Так RL структурно НЕ может управлять носом (контракт §3: yaw вне политики).

ВХОД (имена финализированы interface 2026-06-25):
    /krot/cmd_vel_world   geometry_msgs/Twist — (linear.x, linear.y) МИР-скорость м/с (RL-пилот)
    /krot/yaw_cmd         std_msgs/Float64    — абсолютный yaw носа в МИРЕ, рад (yaw_slave)

CMD-TIMEOUT FAILSAFE (env-контракт rl-lab 2026-06-25, вариант b): cmd_vel латчится
между шагами, НО при разрыве стрима (RL stall/crash/pause) > cmd_timeout_s mux зануляет
латераль (vx=vy=0); vz alt-hold держит дрон НА МЕСТЕ. Слепой wall-follower НЕ должен
flyaway в стену на гэпе. N=200мс = 4× периода RL (control_hz=20). Per-step семантика:
«нет свежей команды → нет движения» (а не «продолжай последнюю»). В норме RL стримит
20Гц непрерывно → timeout не играет (чистый failsafe).
ВЫХОД:
    /mavros/setpoint_raw/local  mavros_msgs/PositionTarget
      FRAME_LOCAL_NED: VX,VY = мир-скорость (клип v_max), VZ = alt-hold, YAW = нос.

Высота — hold через VELOCITY.Z (P-контроллер vz=kp·(hold_alt−z), клип vz_max).
🛑 LIVE-RCA 2026-06-25: position.z-hold + velocity-xy (старый mask=2531, PZ не-игнор)
НЕ работает на ArduCopter 4.8-dev GUIDED — AP считает pos_ignore по ВСЕМ 3 осям
позиции; PZ не-игнор → НЕ входит в velocity-режим → латераль ИГНОРИТСЯ (дрон стоит).
Доказано на стенде: mask 2531 (PZ+VXY) дрон стоит; mask 2503 (игнор всей позиции,
VX/VY/VZ) дрон ЛЕТИТ + z держится. Контракт §3 «высота через position.z» физически
неисполним → высоту держим velocity.z (функц. эквивалент: z пинится к hold_alt).
v_max берётся из drone_geometry.yaml (единый источник).

ODOM-TIMEOUT FAILSAFE (WORM1 B1-6 п.1): alt-hold (vz) и yaw-hold (yaw_rate) считаются
по z/yaw из /mavros/local_position/odom. Если одометрия замолчала дольше odom_timeout_s,
эти контуры считали бы по СТАРЫМ z/yaw бесконечно → при пропаже odom mux шлёт НУЛЕВЫЕ
скорости (vx=vy=vz=0, yaw_rate=0) и пишет предупреждение; AP держит ноль своим контуром.
Возраст odom меряется по времени ПРИЁМА (часы узла), не по header.stamp MAVROS
(MAVROS штампует своим временем, не sim-time).

ЧАСЫ (B1-6 п.2): узел запускается с use_sim_time:=true (krot_bridges.launch.py) —
таймер публикации и оба таймаута идут по времени симуляции (верно при RTF ≠ 1).
header.stamp в PositionTarget заполнен (B1-6 п.3) — возраст setpoint'а измерим.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool as BoolMsg, Float64

from drone_sim.geometry import DroneGeometry

PT = PositionTarget
# используем VX, VY, VZ, YAW_RATE; игнор ВСЮ позицию (incl PZ) + accel + АБСОЛЮТНЫЙ YAW.
# 🛑 PZ ОБЯЗАН быть игнорирован — иначе AP не входит в velocity-режим (см. docstring RCA).
# 🛑 RCA 2026-10-17 (TASK-100 e2e, live): маска VEL+YAW (=2503, yaw активен) после
# NAV_TAKEOFF НЕ исполняет латераль на 4.8-dev — дрон стоит (v≈0.04 м/с «ползёт»);
# та же команда с маской VEL+YAW_RATE (=1479) едет честные 0.3 м/с. Поэтому yaw
# доносим НЕ абсолютным полем, а P-контуром yaw_rate = clamp(Kp·wrap(yaw_cmd − yaw)):
# /krot/yaw_cmd (yaw_slave) сохраняет семантику «нос-слейв», контракт rl-lab не задет.
TYPE_MASK = (PT.IGNORE_PX | PT.IGNORE_PY | PT.IGNORE_PZ |
             PT.IGNORE_AFX | PT.IGNORE_AFY | PT.IGNORE_AFZ | PT.IGNORE_YAW)


def clip_speed(vx: float, vy: float, v_max: float) -> tuple[float, float]:
    """Клип |v| ≤ v_max с сохранением направления."""
    sp = math.hypot(vx, vy)
    if sp > v_max and sp > 1e-9:
        k = v_max / sp
        return vx * k, vy * k
    return vx, vy


def is_stale(now_ns: int, last_ns: int | None, timeout_ns: int) -> bool:
    """True, если события ещё не было (last_ns None) или оно старше timeout."""
    return last_ns is None or (now_ns - last_ns) > timeout_ns


def compute_setpoint(*, now_ns: int,
                     cmd_vx: float, cmd_vy: float,
                     last_cmd_ns: int | None, cmd_timeout_ns: int,
                     last_odom_ns: int | None, odom_timeout_ns: int,
                     z: float, hold_alt: float, alt_kp: float, vz_max: float,
                     yaw_cmd: float | None, yaw_odom: float,
                     yaw_kp: float, yaw_rate_max: float) -> dict:
    """Чистая логика mux: (vx, vy, vz, yaw_rate) + флаги таймаутов. Без ROS — под юнит-тест.

    odom stale → ВСЁ ноль (vz/yaw_rate иначе считались бы по старым z/yaw);
    cmd stale  → латераль ноль, alt/yaw-hold работают.
    """
    odom_stale = is_stale(now_ns, last_odom_ns, odom_timeout_ns)
    cmd_stale = is_stale(now_ns, last_cmd_ns, cmd_timeout_ns)
    if odom_stale:
        return {"vx": 0.0, "vy": 0.0, "vz": 0.0, "yaw_rate": 0.0,
                "cmd_stale": cmd_stale, "odom_stale": True}
    vx, vy = (0.0, 0.0) if cmd_stale else (cmd_vx, cmd_vy)
    vz = max(-vz_max, min(vz_max, alt_kp * (hold_alt - z)))
    if yaw_cmd is None:
        yaw_rate = 0.0
    else:
        err = (yaw_cmd - yaw_odom + math.pi) % (2 * math.pi) - math.pi
        yaw_rate = max(-yaw_rate_max, min(yaw_rate_max, yaw_kp * err))
    return {"vx": vx, "vy": vy, "vz": vz, "yaw_rate": yaw_rate,
            "cmd_stale": cmd_stale, "odom_stale": False}


class VelSetpointMux(Node):
    def __init__(self) -> None:
        super().__init__("vel_setpoint_mux")
        g = DroneGeometry.load()
        self.v_max = g.v_max
        self.declare_parameter("cmd_vel_topic", "/krot/cmd_vel_world")
        self.declare_parameter("yaw_topic", "/krot/yaw_cmd")
        self.declare_parameter("out_topic", "/mavros/setpoint_raw/local")
        self.declare_parameter("hold_alt", 2.0)
        self.declare_parameter("latch_alt_from_odom", True)
        self.declare_parameter("rate_hz", g.control_hz)
        self.declare_parameter("alt_kp", 1.0)      # P-gain alt-hold (vz = kp·err)
        self.declare_parameter("vz_max", 0.5)      # клип |vz| alt-hold, м/с
        self.declare_parameter("yaw_kp", 2.0)      # P-gain yaw-hold (yaw_rate = kp·wrap(err))
        self.declare_parameter("yaw_rate_max", 1.0)  # клип |yaw_rate|, рад/с
        self.declare_parameter("cmd_timeout_s", 0.2)  # failsafe: гэп cmd_vel > N → vx=vy=0 (rl-lab b)
        # failsafe одометрии (B1-6 п.1): odom молчит > N → ВСЕ скорости 0 + warning.
        # 0.5с = 5 периодов odom при --streamrate=10 (10 Гц, замер dev-log 54).
        self.declare_parameter("odom_timeout_s", 0.5)
        # gate-топик (TASK-100): false = полная ТИШИНА setpoint'ов (reset_node глушит mux
        # на время переспавна/NAV_TAKEOFF — стрим давит climb, память takeoff_before_mux).
        # Никто не шлёт → true (прежнее поведение, аддитивно).
        self.declare_parameter("gate_topic", "/krot/mux_gate")

        self.hold_alt = float(self.get_parameter("hold_alt").value)
        self._latch = bool(self.get_parameter("latch_alt_from_odom").value)
        self._alt_latched = not self._latch
        self.alt_kp = float(self.get_parameter("alt_kp").value)
        self.vz_max = float(self.get_parameter("vz_max").value)
        self.yaw_kp = float(self.get_parameter("yaw_kp").value)
        self.yaw_rate_max = float(self.get_parameter("yaw_rate_max").value)
        self._cmd_timeout_ns = int(float(self.get_parameter("cmd_timeout_s").value) * 1e9)
        self._odom_timeout_ns = int(float(self.get_parameter("odom_timeout_s").value) * 1e9)
        self._last_cmd_ns = None    # None = команды ещё не было → латераль 0
        self._last_odom_ns = None   # время ПРИЁМА последней odom (часы узла)
        self._failsafe_active = False  # edge-детект для лога
        self._odom_failsafe_active = False

        self._vx = self._vy = 0.0
        self._yaw = 0.0
        self._have_yaw = False
        self._z = 0.0
        self._yaw_odom = 0.0
        self._have_odom = False

        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(Twist, self.get_parameter("cmd_vel_topic").value,
                                 self._vel_cb, 10)
        self._gate_open = True
        self.create_subscription(BoolMsg, self.get_parameter("gate_topic").value,
                                 self._gate_cb, 10)
        self.create_subscription(Float64, self.get_parameter("yaw_topic").value,
                                 self._yaw_cb, 10)
        # odom нужен ВСЕГДА (alt-hold через velocity.z требует текущий z).
        self.create_subscription(Odometry, "/mavros/local_position/odom",
                                 self._odom_cb, sensor_qos)
        self._pub = self.create_publisher(
            PT, self.get_parameter("out_topic").value, 10)
        rate = float(self.get_parameter("rate_hz").value)
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f"vel_setpoint_mux: cmd_vel(world)+yaw → setpoint_raw/local @ {rate:.0f}Hz, "
            f"v_max={self.v_max}, hold_alt={'odom-latch' if self._latch else self.hold_alt}, "
            f"cmd_timeout={self._cmd_timeout_ns / 1e9:.2f}с odom_timeout={self._odom_timeout_ns / 1e9:.2f}с, "
            f"use_sim_time={self.get_parameter('use_sim_time').value}"
        )

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _vel_cb(self, m: Twist) -> None:
        self._vx, self._vy = clip_speed(float(m.linear.x), float(m.linear.y), self.v_max)
        self._last_cmd_ns = self._now_ns()

    def _yaw_cb(self, m: Float64) -> None:
        self._yaw = float(m.data)
        self._have_yaw = True

    def _gate_cb(self, m: BoolMsg) -> None:
        if m.data != self._gate_open:
            self.get_logger().info(
                f"vel_setpoint_mux: gate {'ОТКРЫТ — стримлю' if m.data else 'ЗАКРЫТ — тишина (reset/takeoff)'}")
        self._gate_open = bool(m.data)
        if m.data:
            # свежий эпизод: сбрасываем залатченный hold_alt (odom-latch возьмёт новую высоту)
            if self._latch:
                self._alt_latched = False
            self._last_cmd_ns = None

    def _odom_cb(self, m: Odometry) -> None:
        self._z = float(m.pose.pose.position.z)
        q = m.pose.pose.orientation
        self._yaw_odom = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                    1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._have_odom = True
        self._last_odom_ns = self._now_ns()
        if not self._alt_latched:
            self.hold_alt = self._z
            self._alt_latched = True
            self.get_logger().info(f"vel_setpoint_mux: hold_alt latched = {self.hold_alt:.2f}m")

    def _publish(self) -> None:
        if not self._gate_open:
            return     # reset_node глушит стрим (ТИШИНА при переспавне/NAV_TAKEOFF)
        if not self._alt_latched or not self._have_odom:
            return
        # cmd-timeout failsafe (rl-lab b): нет свежей cmd_vel > N → зануляем латераль,
        # vz alt-hold держит дрон на месте (НЕ flyaway в стену на разрыве стрима).
        # odom-timeout failsafe (B1-6 п.1): нет свежей odom > N → ВСЁ ноль.
        # alt-hold через velocity.z (position.z НЕ работает с velocity-xy на AP, см. RCA).
        # yaw-hold P-контуром через yaw_rate (RCA 2026-10-17: абсолютный yaw в маске
        # глушит латераль). Нет yaw_cmd → держим текущий (rate 0).
        now = self.get_clock().now()
        sp = compute_setpoint(
            now_ns=now.nanoseconds,
            cmd_vx=self._vx, cmd_vy=self._vy,
            last_cmd_ns=self._last_cmd_ns, cmd_timeout_ns=self._cmd_timeout_ns,
            last_odom_ns=self._last_odom_ns, odom_timeout_ns=self._odom_timeout_ns,
            z=self._z, hold_alt=self.hold_alt, alt_kp=self.alt_kp, vz_max=self.vz_max,
            yaw_cmd=self._yaw if self._have_yaw else None, yaw_odom=self._yaw_odom,
            yaw_kp=self.yaw_kp, yaw_rate_max=self.yaw_rate_max)
        stale = sp["cmd_stale"]
        if stale and not self._failsafe_active and self._last_cmd_ns is not None:
            self._failsafe_active = True
            self.get_logger().warn("cmd_vel timeout → латераль FAILSAFE 0 (стрим прерван)")
        elif not stale and self._failsafe_active:
            self._failsafe_active = False
            self.get_logger().info("cmd_vel восстановлен → failsafe снят")
        if sp["odom_stale"] and not self._odom_failsafe_active:
            self._odom_failsafe_active = True
            self.get_logger().warn(
                f"odom timeout (> {self._odom_timeout_ns / 1e9:.2f}с без "
                "/mavros/local_position/odom) → ВСЕ скорости FAILSAFE 0 "
                "(vz/yaw_rate по старым z/yaw не считаю)")
        elif not sp["odom_stale"] and self._odom_failsafe_active:
            self._odom_failsafe_active = False
            self.get_logger().info("odom восстановлена → odom-failsafe снят")
        m = PT()
        m.header.stamp = now.to_msg()      # B1-6 п.3: возраст setpoint'а измерим
        m.coordinate_frame = PT.FRAME_LOCAL_NED
        m.type_mask = TYPE_MASK
        m.velocity.x, m.velocity.y, m.velocity.z = sp["vx"], sp["vy"], sp["vz"]
        m.yaw_rate = sp["yaw_rate"]
        self._pub.publish(m)


def main() -> None:
    rclpy.init()
    node = VelSetpointMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
