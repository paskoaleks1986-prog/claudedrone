#!/usr/bin/env python3
"""worm_reset_node — сброс эпизода в профиле worm, БЕЗ GPS (WORM1 B2-1 п.2).

В профиле worm у автопилота нет оценки положения: NAV_TAKEOFF и удержание точки недоступны,
reset_node V5 непригоден. Этот узел переносит дрон средствами Gazebo, армит в GUIDED_NOGPS и
взлетает КОМАНДОЙ ТЯГИ до заданной высоты по НИЖНЕМУ ДАЛЬНОМЕРУ (/worm/height) — тем же
бортовым датчиком, что видит пилот. Истинная поза Gazebo узлу не нужна и не читается.

ВХОД:  /worm/episode_reset   geometry_msgs/Pose2D (x, y, theta[рад]) — поза спавна в мире
       /worm/episode_stop    std_msgs/Empty — конец серии: закрыть ворота, выключить моторы
       /worm/height          sensor_msgs/Range — нижний дальномер
       /mavros/state, /mavros/statustext/recv
ВЫХОД: /worm/episode_ready   std_msgs/Bool — true: дрон висит на hold_alt, можно летать
                             (один раз на сброс); false: сброс не удался (фаза и причина в логе)
       /worm/reset_phase     std_msgs/String — имя фазы при каждом переходе:
                             disarm → teleport → ground_settle → set_mode → arm → climb → hold
       /worm/arm_reject      std_msgs/String — текст отказа автопилота в арме (для разбора)
       /worm/cmd_gate        std_msgs/Bool — false на время переноса (worm_cmd_node молчит)
       /worm/cmd_attitude_sys  Float32MultiArray [0, 0, 0, thrust] — взлёт и удержание высоты;
                             идёт через worm_cmd_node (единственный путь к автопилоту) и
                             перестаёт действовать с первой командой пилота
       /krot/noise_reset     std_msgs/Empty — новые смещения датчиков на эпизод

Контур высоты (только взлёт и ожидание пилота): цель поднимается с climb_rate до hold_alt;
тяга = интегратор + kp·ошибка − kd·скорость; скорость — сглаженная производная дальномера.
Горизонтального удержания НЕТ: без оценки положения держать место нечем — дрон взлетает
с нулевым наклоном, снос за взлёт измеряется паспортом.
"""
from __future__ import annotations

import math
import os
import signal
import subprocess

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Pose2D
from mavros_msgs.msg import State, StatusText
from mavros_msgs.srv import CommandBool, CommandLong, SetMode
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Empty, Float32MultiArray, String


class HeightHold:
    """Контур высоты по дальномеру: чистая логика, без ROS (тестируется отдельно)."""

    def __init__(self, hold_alt: float, thrust0: float, *, kp: float = 0.25, ki: float = 0.20,
                 kd: float = 0.12, climb_rate: float = 0.5, vel_tau: float = 0.15,
                 thrust_lo: float = 0.05, thrust_hi: float = 0.75) -> None:
        self.hold_alt, self.kp, self.ki, self.kd = hold_alt, kp, ki, kd
        self.climb_rate, self.vel_tau = climb_rate, vel_tau
        self.lo, self.hi = thrust_lo, thrust_hi
        self.th_i = thrust0
        self.z_ref: float | None = None
        self.h: float | None = None
        self.vz = 0.0
        self._t: float | None = None

    def update(self, t: float, h: float) -> float:
        """Новый отсчёт дальномера (t — время измерения, с) → команда тяги."""
        if self._t is None or self.h is None or t <= self._t:
            self._t, self.h = t, h
            self.z_ref = h if self.z_ref is None else self.z_ref
            return self.th_i
        dt = min(0.2, t - self._t)
        a = 1.0 - math.exp(-dt / self.vel_tau)
        self.vz += a * ((h - self.h) / dt - self.vz)
        self._t, self.h = t, h
        self.z_ref = min(self.hold_alt, self.z_ref + self.climb_rate * dt)
        err = self.z_ref - h
        self.th_i = min(0.6, max(0.15, self.th_i + self.ki * err * dt))
        return min(self.hi, max(self.lo, self.th_i + self.kp * err - self.kd * self.vz))

    def settled(self, tol: float, vz_tol: float) -> bool:
        return (self.h is not None and abs(self.h - self.hold_alt) <= tol
                and abs(self.vz) <= vz_tol)


def height_from_range(r: float, range_min: float) -> float | None:
    """sensor_msgs/Range → высота для контура: −inf (ближе слепой зоны) = range_min;
    +inf и NaN — отсчёта нет."""
    if math.isnan(r) or r == float("inf"):
        return None
    return range_min if r == float("-inf") else r


def is_arm_reject(text: str) -> bool:
    """Отказ автопилота в арме: «PreArm: …» или «Arm: …». «Arming motors» — это успех."""
    t = text.strip()
    return t.startswith("PreArm:") or t.startswith("Arm:")


class WormResetNode(Node):
    def __init__(self) -> None:
        super().__init__("worm_reset_node")
        p = self.declare_parameter
        self._world = str(p("world", "").value)
        self.model = str(p("gz_model_name", "iris_claudedrone").value)
        self.z_ground = float(p("z_ground_m", 0.2).value)       # z телепорта (как спавн в мирах)
        self.hold_alt = float(p("hold_alt_m", 1.0).value)
        self.ground_settle = float(p("ground_settle_s", 5.0).value)
        self.arm_timeout = float(p("arm_timeout_s", 150.0).value)
        self.climb_timeout = float(p("climb_timeout_s", 20.0).value)
        self.ready_tol = float(p("ready_tol_m", 0.08).value)
        self.ready_vz = float(p("ready_vz_mps", 0.10).value)
        self.ready_hold = float(p("ready_hold_s", 1.0).value)
        # тяга висения: паспорт стенда docs/stand_passport/2026-12-02_worm-nogps_live-headless
        self.thrust0 = float(p("hover_thrust", 0.343).value)
        self.kp = float(p("kp", 0.25).value)
        self.ki = float(p("ki", 0.20).value)
        self.kd = float(p("kd", 0.12).value)
        self.climb_rate = float(p("climb_rate_mps", 0.5).value)

        self.state = State()
        self.phase = "idle"
        self.t_phase = 0.0
        self.target: Pose2D | None = None
        self.hh: HeightHold | None = None
        self._ok_since: float | None = None
        self._last_try = 0.0

        self.create_subscription(State, "/mavros/state", self._state_cb, 10)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self._text_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(Pose2D, "/worm/episode_reset", self._reset_cb, 10)
        self.create_subscription(Range, "/worm/height", self._height_cb, 10)
        self.create_subscription(Empty, "/worm/episode_stop", self._stop_cb, 10)
        self.ready_pub = self.create_publisher(Bool, "/worm/episode_ready", 10)
        self.gate_pub = self.create_publisher(Bool, "/worm/cmd_gate", 10)
        self.phase_pub = self.create_publisher(String, "/worm/reset_phase", 20)
        self.reject_pub = self.create_publisher(String, "/worm/arm_reject", 20)
        self.sys_pub = self.create_publisher(Float32MultiArray, "/worm/cmd_attitude_sys", 10)
        self.noise_pub = self.create_publisher(Empty, "/krot/noise_reset", 10)
        self.mode_srv = self.create_client(SetMode, "/mavros/set_mode")
        self.arm_srv = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.cmd_srv = self.create_client(CommandLong, "/mavros/cmd/command")
        self.create_timer(0.1, self._fsm)
        self.get_logger().info(
            f"worm_reset_node: /worm/episode_reset → перенос Gazebo → GUIDED_NOGPS → арм → взлёт "
            f"тягой до {self.hold_alt} м по /worm/height → /worm/episode_ready")

    # ── входы ──
    def _state_cb(self, m: State) -> None:
        self.state = m

    def _text_cb(self, m: StatusText) -> None:
        if self.phase == "arm" and is_arm_reject(m.text):
            self.reject_pub.publish(String(data=m.text))
            self.get_logger().warn(f"автопилот: {m.text}")

    def _reset_cb(self, m: Pose2D) -> None:
        self.target = m
        self.gate_pub.publish(Bool(data=False))
        self.hh = None
        self._to("disarm", f"цель ({m.x:.2f}, {m.y:.2f}, {math.degrees(m.theta):.0f}°)")

    def _stop_cb(self, _m: Empty) -> None:
        self.gate_pub.publish(Bool(data=False))
        self.hh = None
        self._to("stop")

    def _height_cb(self, m: Range) -> None:
        if self.phase not in ("climb", "hold") or self.hh is None:
            return
        h = height_from_range(float(m.range), float(m.min_range))
        if h is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        thrust = self.hh.update(t, h)
        self.sys_pub.publish(Float32MultiArray(data=[0.0, 0.0, 0.0, thrust]))

    # ── служебное ──
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _to(self, phase: str, note: str = "") -> None:
        self.phase, self.t_phase = phase, self._now()
        self._last_try = 0.0
        self.phase_pub.publish(String(data=phase))
        self.get_logger().info(f"фаза → {phase} {note}")

    def _fail(self, why: str) -> None:
        self.get_logger().error(f"сброс НЕ удался в фазе {self.phase}: {why}")
        self.gate_pub.publish(Bool(data=False))
        self.ready_pub.publish(Bool(data=False))
        self._to("idle")

    def _every(self, period: float) -> bool:
        now = self._now()
        if now - self._last_try >= period:
            self._last_try = now
            return True
        return False

    def _force_disarm(self) -> None:
        if self.cmd_srv.service_is_ready():
            self.cmd_srv.call_async(CommandLong.Request(command=400, param1=0.0, param2=21196.0))

    @staticmethod
    def _gz_cli(args: list[str], timeout_s: float) -> str:
        """gz CLI с жёстким потолком времени (своя группа процессов + killpg) — как в reset_node."""
        p = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             text=True, start_new_session=True)
        try:
            out, _ = p.communicate(timeout=timeout_s)
            return out or ""
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            p.communicate()
            raise

    def _gz_world(self) -> str:
        if not self._world:
            try:
                for line in self._gz_cli(["gz", "topic", "-l"], 10.0).splitlines():
                    if line.startswith("/world/") and "/clock" in line:
                        self._world = line.split("/")[2]
                        break
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"gz topic -l: {e}")
        return self._world

    def _gz_set_pose(self, x: float, y: float, yaw: float) -> bool:
        w = self._gz_world()
        if not w:
            return False
        req = (f'name: "{self.model}" position {{ x: {x} y: {y} z: {self.z_ground} }} '
               f'orientation {{ z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)} }}')
        try:
            out = self._gz_cli(["gz", "service", "-s", f"/world/{w}/set_pose",
                                "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                                "--timeout", "3000", "--req", req], 10.0)
            return "true" in out
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"gz set_pose: {e}")
            return False

    # ── автомат (10 Гц sim) ──
    def _fsm(self) -> None:
        ph, el = self.phase, self._now() - self.t_phase
        if ph == "idle":
            return
        if ph == "stop":
            if not self.state.armed or el > 10.0:
                self._to("idle")
            elif self._every(0.5):
                self._force_disarm()
            return
        if ph == "disarm":
            if not self.state.armed:
                self._to("teleport")
            elif self._every(0.5):
                self._force_disarm()
            if el > 10.0:
                self._fail("моторы не выключились за 10 с")
        elif ph == "teleport":
            t = self.target
            if self._gz_set_pose(t.x, t.y, t.theta):
                self.noise_pub.publish(Empty())
                self._to("ground_settle")
            else:
                self._fail("gz set_pose не прошёл")
        elif ph == "ground_settle":
            if el >= self.ground_settle:
                self._to("set_mode")
        elif ph == "set_mode":
            if self.state.mode == "GUIDED_NOGPS":
                self._to("arm")
            elif self._every(1.0) and self.mode_srv.service_is_ready():
                self.mode_srv.call_async(SetMode.Request(custom_mode="GUIDED_NOGPS"))
            if el > 15.0:
                self._fail("режим GUIDED_NOGPS не принят за 15 с")
        elif ph == "arm":
            if self.state.armed:
                self.hh = HeightHold(self.hold_alt, self.thrust0, kp=self.kp, ki=self.ki,
                                     kd=self.kd, climb_rate=self.climb_rate)
                self._ok_since = None
                self.gate_pub.publish(Bool(data=True))
                self._to("climb")
            elif self._every(0.5) and self.arm_srv.service_is_ready():
                self.arm_srv.call_async(CommandBool.Request(value=True))
            if el > self.arm_timeout:
                self._fail(f"арм не прошёл за {self.arm_timeout:.0f} с")
        elif ph == "climb":
            if not self.state.armed:
                self._fail("моторы выключились во время взлёта")
                return
            ok = self.hh is not None and self.hh.settled(self.ready_tol, self.ready_vz)
            now = self._now()
            self._ok_since = (self._ok_since or now) if ok else None
            if self._ok_since is not None and now - self._ok_since >= self.ready_hold:
                self.ready_pub.publish(Bool(data=True))
                self._to("hold", f"высота по дальномеру {self.hh.h:.2f} м")
            elif el > self.climb_timeout:
                h = "нет отсчётов" if self.hh is None or self.hh.h is None else f"{self.hh.h:.2f} м"
                self._fail(f"высота {self.hold_alt} м не достигнута за "
                           f"{self.climb_timeout:.0f} с (дальномер: {h})")
        # hold: контур высоты продолжает слать служебную команду до первой команды пилота


def main() -> None:
    rclpy.init()
    node = WormResetNode()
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
