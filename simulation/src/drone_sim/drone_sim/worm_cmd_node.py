#!/usr/bin/env python3
"""worm_cmd_node — единственный путь команд к автопилоту в профиле worm (WORM1 B2-1 п.1, цель R2).

Действие пилота worm — наклон, скорость рыскания и тяга (не скорость точки). Узел принимает
его в тех же единицах и знаках, что действие быстрой среды (worm-env, dynamics.py), и шлёт
автопилоту SET_ATTITUDE_TARGET через MAVROS с ПОСТОЯННОЙ частотой.

ВХОД:
  /worm/cmd_attitude      std_msgs/Float32MultiArray [roll, pitch, yaw_rate, thrust] — пилот
        roll      рад   + = правый борт вниз → ускорение ВПРАВО   (кадр тела FLU)
        pitch     рад   + = нос вниз         → ускорение ВПЕРЁД
        yaw_rate  рад/с + = против часовой (вид сверху)
        thrust    0…1   тяга (GUID_OPTIONS бит 3); висение ≈ hover_thrust
  /worm/cmd_attitude_sys  тот же формат — служебный источник (взлёт и удержание высоты узлом
        сброса). Действует, пока пилот в этом эпизоде ещё не подал ни одной команды.
  /worm/cmd_gate          std_msgs/Bool — false: узел молчит (сброс эпизода, моторы выключены)
  /mavros/imu/data        sensor_msgs/Imu — курс по оценке автопилота (бортовой), нужен только
        как начальное значение интегратора рыскания
  /worm/height            sensor_msgs/Range — нижний дальномер (не истина), для защиты пола
ВЫХОД:
  /mavros/setpoint_raw/attitude  mavros_msgs/AttitudeTarget, rate_hz (по умолчанию 50 Гц sim)
  /worm/cmd_applied              Float32MultiArray [roll, pitch, yaw_rate, thrust, source,
        floor_guard] — что реально ушло автопилоту после ограничений; source: 1 пилот,
        2 служебный, 3 таймаут (нулевой наклон и тяга висения); floor_guard: 1 — защита пола
        обнулила наклон пилота в этом такте

Защита пола (floor_guard, по умолчанию включена): дрон у пола (нижний дальномер ≤
down.floor_guard.height_m или в слепой зоне) и тяга пилота ниже down.floor_guard.thrust_below → наклон пилота
обнуляется. Причина — замер стенда 2026-12-28 (docs/worm/stand_dynamics.md §6а): при тяге ниже
отрыва команда наклона 5–10° через 2–3 с срывает стоящий дрон — он едет по полу и
переворачивается. Быстрая среда применяет ТО ЖЕ правило с теми же порогами: оба читают раздел
down.floor_guard общего файла config/tof_model.yaml (пороги — ОЦЕНКА). Замеры наклона у пола —
ros2 param set /worm_cmd_node floor_guard false.

Почему курс интегрируется здесь: автопилот принимает кватернион цели; при каждом новом
сообщении цель заменяется. Узел ведёт цель по курсу сам (yaw += yaw_rate·dt) и добавляет
скорость рыскания как упреждение (body_rate.z).

Таймаут входа (cmd_timeout_s): нет свежей команды пилота → нулевой наклон, нулевое рыскание,
тяга висения. Ограничения: |roll|, |pitch| ≤ tilt_max_deg; |yaw_rate| ≤ yaw_rate_max; тяга
thrust_min…thrust_max.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from mavros_msgs.msg import AttitudeTarget
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, Float32MultiArray

import yaml

from drone_sim.tof_model import _DEFAULT_YAML


def floor_guard_thresholds(path=None) -> tuple[float, float]:
    """(высота, тяга) защиты пола из общего файла модели датчиков — те же, что в быстрой среде."""
    g = yaml.safe_load((path or _DEFAULT_YAML).read_text())["down"]["floor_guard"]
    return float(g["height_m"]), float(g["thrust_below"])

SRC_PILOT, SRC_SYS, SRC_TIMEOUT = 1, 2, 3

# ArduCopter (GCS_MAVLink_Copter.cpp, SET_ATTITUDE_TARGET) принимает угловые скорости только
# ВСЕ ТРИ или НИ ОДНОЙ: при частичном игнорировании (было ROLL|PITCH = 3) сообщение МОЛЧА
# отбрасывается — дрон армится, но моторы стоят (стенд 2026-12-28). Поэтому 0: наклон
# кватернионом, скорости все три (крен и тангаж — нули, рыскание — упреждение).
TYPE_MASK = 0
_RATE_BITS = (AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE
              | AttitudeTarget.IGNORE_YAW_RATE)


def autopilot_accepts(type_mask: int) -> bool:
    """Примет ли ArduCopter SET_ATTITUDE_TARGET с такой маской (правило из его исходника)."""
    if type_mask & AttitudeTarget.IGNORE_THRUST:
        return False
    return (type_mask & _RATE_BITS) in (0, _RATE_BITS)


def clip_cmd(cmd, tilt_max: float, yaw_rate_max: float, thrust_min: float,
             thrust_max: float) -> tuple[float, float, float, float]:
    """Ограничить команду [roll, pitch, yaw_rate, thrust]. NaN/inf → ноль наклона, thrust_min."""
    r, p, w, th = (float(v) for v in cmd[:4])
    if not all(math.isfinite(v) for v in (r, p, w, th)):
        return 0.0, 0.0, 0.0, thrust_min
    c = lambda v, lo, hi: min(hi, max(lo, v))            # noqa: E731
    return (c(r, -tilt_max, tilt_max), c(p, -tilt_max, tilt_max),
            c(w, -yaw_rate_max, yaw_rate_max), c(th, thrust_min, thrust_max))


def floor_guard(roll: float, pitch: float, thrust: float, height: float | None,
                thrust_below: float, floor_height: float) -> tuple[float, float, bool]:
    """Обнулить наклон у стоящего на полу дрона. height — показание нижнего дальномера:
    None или nan — показаний нет (защита не действует), −inf — слепая зона (дрон у пола),
    +inf — дальше рабочей дальности. Возвращает (roll, pitch, сработала ли)."""
    if height is None or math.isnan(height) or height > floor_height or thrust >= thrust_below:
        return roll, pitch, False
    return 0.0, 0.0, bool(roll or pitch)


def quat_from_euler(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """(w, x, y, z), порядок ZYX — как в MAVROS (кадр тела FLU, мир ENU)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def yaw_from_quat(w: float, x: float, y: float, z: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def select_source(now: float, gate: bool, pilot_t: float | None, sys_t: float | None,
                  pilot_seen: bool, timeout: float) -> int:
    """Какой источник действует. 0 — молчать (ворота закрыты)."""
    if not gate:
        return 0
    if pilot_t is not None and (now - pilot_t) <= timeout:
        return SRC_PILOT
    if not pilot_seen and sys_t is not None and (now - sys_t) <= timeout:
        return SRC_SYS
    return SRC_TIMEOUT


class WormCmdNode(Node):
    def __init__(self) -> None:
        super().__init__("worm_cmd_node")
        p = self.declare_parameter
        self.rate = float(p("rate_hz", 50.0).value)
        self.timeout = float(p("cmd_timeout_s", 0.3).value)
        self.tilt_max = math.radians(float(p("tilt_max_deg", 15.0).value))
        self.yaw_rate_max = float(p("yaw_rate_max", 1.5).value)
        self.thrust_min = float(p("thrust_min", 0.0).value)
        self.thrust_max = float(p("thrust_max", 0.8).value)
        # тяга висения: паспорт стенда docs/stand_passport/2026-12-02_worm-nogps_live-headless
        self.hover = float(p("hover_thrust", 0.318).value)
        p("floor_guard", True)                    # читается каждый такт: ros2 param set … false
        self.floor_height, self.floor_thrust = floor_guard_thresholds()
        self.height_timeout = float(p("height_timeout_s", 0.5).value)
        self._height: float | None = None
        self._height_t: float | None = None
        self._guard_active = False

        self._pilot: tuple[float, ...] | None = None
        self._sys: tuple[float, ...] | None = None
        self._pilot_t: float | None = None
        self._sys_t: float | None = None
        self._pilot_seen = False
        self._gate = False
        self._yaw_est: float | None = None        # курс по оценке автопилота
        self._yaw_ref: float | None = None        # цель по курсу (интегратор)
        self._last_tick: float | None = None
        self._last_src = -1

        self.create_subscription(Float32MultiArray, "/worm/cmd_attitude", self._pilot_cb, 10)
        self.create_subscription(Float32MultiArray, "/worm/cmd_attitude_sys", self._sys_cb, 10)
        self.create_subscription(Bool, "/worm/cmd_gate", self._gate_cb, 10)
        self.create_subscription(Imu, "/mavros/imu/data", self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(Range, "/worm/height", self._height_cb, 10)
        self.att_pub = self.create_publisher(AttitudeTarget, "/mavros/setpoint_raw/attitude", 10)
        self.applied_pub = self.create_publisher(Float32MultiArray, "/worm/cmd_applied", 10)
        self.create_timer(1.0 / self.rate, self._tick)
        self.get_logger().info(
            f"worm_cmd_node: /worm/cmd_attitude → /mavros/setpoint_raw/attitude {self.rate:.0f} Гц; "
            f"наклон ≤ {math.degrees(self.tilt_max):.0f}°, рыскание ≤ {self.yaw_rate_max} рад/с, "
            f"тяга {self.thrust_min}…{self.thrust_max}; таймаут {self.timeout} с → наклон 0, "
            f"тяга висения {self.hover}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pilot_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 4:
            self._pilot, self._pilot_t = tuple(m.data[:4]), self._now()
            if self._gate:
                self._pilot_seen = True

    def _sys_cb(self, m: Float32MultiArray) -> None:
        if len(m.data) >= 4:
            self._sys, self._sys_t = tuple(m.data[:4]), self._now()

    def _gate_cb(self, m: Bool) -> None:
        if m.data and not self._gate:
            self._pilot_seen = False              # новый эпизод: до первой команды пилота
            self._pilot_t = None                  # действует служебный источник
            self._yaw_ref = None
        self._gate = bool(m.data)

    def _height_cb(self, m: Range) -> None:
        self._height, self._height_t = float(m.range), self._now()

    def _imu_cb(self, m: Imu) -> None:
        q = m.orientation
        self._yaw_est = yaw_from_quat(q.w, q.x, q.y, q.z)

    def _tick(self) -> None:
        now = self._now()
        dt = 0.0 if self._last_tick is None else max(0.0, min(0.2, now - self._last_tick))
        self._last_tick = now
        src = select_source(now, self._gate, self._pilot_t, self._sys_t, self._pilot_seen,
                            self.timeout)
        if src != self._last_src:
            names = {0: "молчу (ворота закрыты)", SRC_PILOT: "пилот", SRC_SYS: "служебный",
                     SRC_TIMEOUT: "ТАЙМАУТ → наклон 0, тяга висения"}
            self.get_logger().info(f"источник команд: {names[src]}")
            self._last_src = src
        if src == 0:
            self._yaw_ref = None
            return
        if self._yaw_ref is None:
            if self._yaw_est is None:
                return                             # курса ещё нет — без цели по курсу не шлём
            self._yaw_ref = self._yaw_est
        raw = {SRC_PILOT: self._pilot, SRC_SYS: self._sys,
               SRC_TIMEOUT: (0.0, 0.0, 0.0, self.hover)}[src]
        roll, pitch, yaw_rate, thrust = clip_cmd(raw, self.tilt_max, self.yaw_rate_max,
                                                 self.thrust_min, self.thrust_max)
        guard = False
        if src == SRC_PILOT and self.get_parameter("floor_guard").value:
            fresh = self._height_t is not None and (now - self._height_t) <= self.height_timeout
            roll, pitch, guard = floor_guard(roll, pitch, thrust, self._height if fresh else None,
                                             self.floor_thrust, self.floor_height)
        if guard != self._guard_active:
            self.get_logger().info("защита пола: наклон пилота обнулён (дрон у пола, тяга ниже "
                                   "висения)" if guard else "защита пола: снята")
            self._guard_active = guard
        self._yaw_ref = (self._yaw_ref + yaw_rate * dt + math.pi) % (2 * math.pi) - math.pi

        m = AttitudeTarget()
        m.header.stamp = self.get_clock().now().to_msg()
        m.type_mask = TYPE_MASK
        w, x, y, z = quat_from_euler(roll, pitch, self._yaw_ref)
        m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = w, x, y, z
        m.body_rate.x, m.body_rate.y, m.body_rate.z = 0.0, 0.0, yaw_rate
        m.thrust = thrust
        self.att_pub.publish(m)
        self.applied_pub.publish(Float32MultiArray(
            data=[roll, pitch, yaw_rate, thrust, float(src), float(guard)]))


def main() -> None:
    rclpy.init()
    node = WormCmdNode()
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
