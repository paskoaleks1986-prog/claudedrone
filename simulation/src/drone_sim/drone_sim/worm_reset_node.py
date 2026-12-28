#!/usr/bin/env python3
"""worm_reset_node — сброс эпизода в профиле worm, БЕЗ GPS (WORM1 B2-1 п.2).

В профиле worm у автопилота нет оценки положения: NAV_TAKEOFF и удержание точки недоступны,
reset_node V5 непригоден. Этот узел переносит дрон средствами Gazebo, армит в GUIDED_NOGPS и
взлетает КОМАНДОЙ ТЯГИ до заданной высоты по НИЖНЕМУ ДАЛЬНОМЕРУ (/worm/height) — тем же
бортовым датчиком, что видит пилот.

УДЕРЖАНИЕ МЕСТА И КУРСА ПО ИСТИННОЙ ПОЗЕ (place_hold, по умолчанию включено; TASK-154).
Замер 2026-12-28: без него к сигналу «готов» дрон уходил от точки сброса на 1–3.5 м со
скоростью до 0.84 м/с, а оценка курса автопилота после переноса расходилась с истиной до 100°.
Поэтому во время взлёта и ожидания пилота узел читает истинную позу Gazebo (gz-transport,
как рекордер) и добавляет к служебной команде наклон к точке сброса и скорость рыскания к
курсу сброса. Это инструмент стенда (как сам перенос), а не пилот: с первой командой пилота
служебная команда перестаёт действовать. Истинная поза в топики не публикуется; наружу идёт
только служебная команда наклона.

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
«Готов» = высота устоялась И (при place_hold) дрон в place_tol_m от точки, скорость
≤ place_speed_mps, курс в place_yaw_deg от заданного.
"""
from __future__ import annotations

import math
import os
import signal
import subprocess
import threading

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


class PlaceHold:
    """Удержание точки и курса по истинной позе: чистая логика, без ROS.
    Выход — добавка к служебной команде [roll, pitch, yaw_rate] в знаках worm_cmd_node:
    roll + → ускорение вправо, pitch + → вперёд, yaw_rate + → против часовой."""

    G = 9.81

    def __init__(self, x: float, y: float, yaw: float, *, kp: float = 1.0, kd: float = 1.8,
                 ki: float = 0.3, tilt_max: float = math.radians(8.0), k_yaw: float = 1.0,
                 yaw_rate_max: float = 0.8, i_max: float = 0.6) -> None:
        self.x, self.y, self.yaw = x, y, yaw
        self.kp, self.kd, self.ki, self.tilt_max = kp, kd, ki, tilt_max
        self.k_yaw, self.yaw_rate_max, self.i_max = k_yaw, yaw_rate_max, i_max
        self.ix = self.iy = 0.0                    # интеграл ошибки — съедает ошибку оценки наклона
        self.dist = self.speed = self.yaw_err = float("inf")

    def update(self, dt: float, x: float, y: float, yaw: float, vx: float,
               vy: float) -> tuple[float, float, float]:
        ex, ey = self.x - x, self.y - y
        c = lambda v, m: min(m, max(-m, v))                                       # noqa: E731
        self.ix = c(self.ix + ex * dt, self.i_max / max(self.ki, 1e-6))
        self.iy = c(self.iy + ey * dt, self.i_max / max(self.ki, 1e-6))
        ax = self.kp * ex - self.kd * vx + self.ki * self.ix      # желаемое ускорение, мир
        ay = self.kp * ey - self.kd * vy + self.ki * self.iy
        fwd = ax * math.cos(yaw) + ay * math.sin(yaw)             # → кадр тела
        left = -ax * math.sin(yaw) + ay * math.cos(yaw)
        ye = (self.yaw - yaw + math.pi) % (2 * math.pi) - math.pi
        self.dist, self.speed, self.yaw_err = math.hypot(ex, ey), math.hypot(vx, vy), abs(ye)
        return (c(-left / self.G, self.tilt_max), c(fwd / self.G, self.tilt_max),
                c(self.k_yaw * ye, self.yaw_rate_max))

    def settled(self, tol: float, speed: float, yaw_tol: float) -> bool:
        return self.dist <= tol and self.speed <= speed and self.yaw_err <= yaw_tol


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
        self.climb_timeout = float(p("climb_timeout_s", 30.0).value)
        self.place_hold = bool(p("place_hold", True).value)
        self.place_tol = float(p("place_tol_m", 0.20).value)
        self.place_speed = float(p("place_speed_mps", 0.10).value)
        self.place_yaw = math.radians(float(p("place_yaw_deg", 5.0).value))
        self.place_min_h = float(p("place_min_height_m", 0.35).value)   # ниже — без наклона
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
        self.takeoff = True
        self.t_phase = 0.0
        self.target: Pose2D | None = None
        self.hh: HeightHold | None = None
        self._ok_since: float | None = None
        self._last_try = 0.0
        self.ph: PlaceHold | None = None
        self._truth: tuple[float, float, float] | None = None    # x, y, yaw — истина Gazebo
        self._truth_t: float | None = None
        self._vel = (0.0, 0.0)
        self._ph_t: float | None = None
        self._lock = threading.Lock()
        self._gz = None

        self.create_subscription(State, "/mavros/state", self._state_cb, 10)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self._text_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(Pose2D, "/worm/episode_reset", self._reset_cb, 10)
        self.create_subscription(Pose2D, "/worm/episode_reset_ground", self._reset_ground_cb, 10)
        self.create_subscription(Range, "/worm/height", self._height_cb, 10)
        self.create_subscription(Empty, "/worm/episode_stop", self._stop_cb, 10)
        self.ready_pub = self.create_publisher(Bool, "/worm/episode_ready", 10)
        self.gate_pub = self.create_publisher(Bool, "/worm/cmd_gate", 10)
        self.phase_pub = self.create_publisher(String, "/worm/reset_phase", 20)
        # как начат эпизод — рекордеру в meta.json: "reset_hold=truth|none;start=air|ground"
        self.info_pub = self.create_publisher(String, "/worm/reset_info", 10)
        self.reject_pub = self.create_publisher(String, "/worm/arm_reject", 20)
        self.sys_pub = self.create_publisher(Float32MultiArray, "/worm/cmd_attitude_sys", 10)
        # помощь ЗАМЕРАМ (B2-2): добавка наклона удержания точки по истине — скрипту замеров, пока
        # он сам не наклоняет дрон. Выключена, пока скрипт не попросит (/worm/measure_assist);
        # пилот-политика этот топик не читает, в наблюдение он не входит.
        self.assist = False
        self.assist_pub = self.create_publisher(Float32MultiArray, "/worm/measure_assist_cmd", 10)
        self.create_subscription(Bool, "/worm/measure_assist",
                                 lambda m: setattr(self, "assist", bool(m.data)), 10)
        self.noise_pub = self.create_publisher(Empty, "/krot/noise_reset", 10)
        self.mode_srv = self.create_client(SetMode, "/mavros/set_mode")
        self.arm_srv = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.cmd_srv = self.create_client(CommandLong, "/mavros/cmd/command")
        self.create_timer(0.1, self._fsm)
        self.get_logger().info(
            f"worm_reset_node: /worm/episode_reset → перенос Gazebo → GUIDED_NOGPS → арм → взлёт "
            f"тягой до {self.hold_alt} м по /worm/height → /worm/episode_ready")

    # ── истинная поза (только для удержания места при сбросе; в топики не идёт) ──
    def _gz_start(self) -> bool:
        if self._gz is not None:
            return True
        w = self._gz_world()
        if not w:
            return False
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        self._gz = GzNode()
        topic = f"/world/{w}/dynamic_pose/info"
        if not self._gz.subscribe(Pose_V, topic, self._gz_cb):
            self.get_logger().error(f"gz subscribe {topic} не удался — удержание места выключено")
            self._gz = None
            return False
        self.get_logger().info(f"удержание места по истинной позе: {topic}")
        return True

    def _gz_cb(self, msg) -> None:
        for pose in msg.pose:
            if pose.name != self.model:
                continue
            q = pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            st = msg.header.stamp
            t = st.sec + st.nsec * 1e-9
            with self._lock:
                if self._truth is not None and self._truth_t is not None and t > self._truth_t:
                    d = t - self._truth_t
                    a = 1.0 - math.exp(-d / 0.05)
                    raw = ((pose.position.x - self._truth[0]) / d,
                           (pose.position.y - self._truth[1]) / d)
                    self._vel = tuple(self._vel[i] + a * (raw[i] - self._vel[i]) for i in range(2))
                elif self._truth_t is not None and t < self._truth_t:
                    self._vel = (0.0, 0.0)
                self._truth, self._truth_t = (pose.position.x, pose.position.y, yaw), t
            return

    def _place_cmd(self, h: float) -> tuple[float, float, float]:
        """Добавка наклона и рыскания к служебной команде (нули, если удержания нет)."""
        if self.ph is None or h < self.place_min_h:
            return 0.0, 0.0, 0.0
        with self._lock:
            truth, t, vel = self._truth, self._truth_t, self._vel
        if truth is None or t is None:
            return 0.0, 0.0, 0.0
        dt = 0.0 if self._ph_t is None else max(0.0, min(0.2, t - self._ph_t))
        self._ph_t = t
        return self.ph.update(dt, truth[0], truth[1], truth[2], vel[0], vel[1])

    # ── входы ──
    def _state_cb(self, m: State) -> None:
        self.state = m

    def _text_cb(self, m: StatusText) -> None:
        if self.phase == "arm" and is_arm_reject(m.text):
            self.reject_pub.publish(String(data=m.text))
            self.get_logger().warn(f"автопилот: {m.text}")

    def _reset_ground_cb(self, m: Pose2D) -> None:
        """Сброс «с пола»: перенос → арм → «готов» НА ПОЛУ. Взлетает пилот своей тягой."""
        self._reset_cb(m, takeoff=False)

    def _reset_cb(self, m: Pose2D, takeoff: bool = True) -> None:
        self.takeoff = takeoff
        self.target = m
        hold = "truth" if (self.place_hold and takeoff) else "none"
        self.info_pub.publish(String(data=f"reset_hold={hold};start={'air' if takeoff else 'ground'}"))
        self.gate_pub.publish(Bool(data=False))
        self.hh = None
        self.ph = None
        self._to("disarm", f"цель ({m.x:.2f}, {m.y:.2f}, {math.degrees(m.theta):.0f}°)")

    def _stop_cb(self, _m: Empty) -> None:
        self.gate_pub.publish(Bool(data=False))
        self.hh = None
        self.ph = None
        self._to("stop")

    def _height_cb(self, m: Range) -> None:
        if self.phase == "ground" and self.assist and self.ph is not None:
            h = height_from_range(float(m.range), float(m.min_range))   # эпизод «с пола»: только помощь
            if h is not None:
                self.assist_pub.publish(Float32MultiArray(data=list(self._place_cmd(h))))
            return
        if self.phase not in ("climb", "hold") or self.hh is None:
            return
        h = height_from_range(float(m.range), float(m.min_range))
        if h is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        thrust = self.hh.update(t, h)
        roll, pitch, yaw_rate = self._place_cmd(h)
        self.sys_pub.publish(Float32MultiArray(data=[roll, pitch, yaw_rate, thrust]))
        if self.assist and self.phase == "hold":
            self.assist_pub.publish(Float32MultiArray(data=[roll, pitch, yaw_rate]))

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
            if self.state.armed and not self.takeoff:
                self.gate_pub.publish(Bool(data=True))
                self.ready_pub.publish(Bool(data=True))
                t = self.target
                self.ph = (PlaceHold(t.x, t.y, t.theta)
                           if self.assist and self._gz_start() else None)
                self._ph_t = None
                self._to("ground", "моторы включены, дрон на полу; тяга — от пилота")
            elif self.state.armed:
                self.hh = HeightHold(self.hold_alt, self.thrust0, kp=self.kp, ki=self.ki,
                                     kd=self.kd, climb_rate=self.climb_rate)
                self._ok_since = None
                t = self.target
                self.ph = (PlaceHold(t.x, t.y, t.theta)
                           if self.place_hold and self._gz_start() else None)
                self._ph_t = None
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
            if ok and self.ph is not None:
                ok = self.ph.settled(self.place_tol, self.place_speed, self.place_yaw)
            now = self._now()
            self._ok_since = (self._ok_since or now) if ok else None
            if self._ok_since is not None and now - self._ok_since >= self.ready_hold:
                self.ready_pub.publish(Bool(data=True))
                place = "" if self.ph is None else (
                    f"; от точки {self.ph.dist:.2f} м, скорость {self.ph.speed:.2f} м/с, "
                    f"курс ±{math.degrees(self.ph.yaw_err):.1f}°")
                self._to("hold", f"высота по дальномеру {self.hh.h:.2f} м{place}")
            elif el > self.climb_timeout:
                h = "нет отсчётов" if self.hh is None or self.hh.h is None else f"{self.hh.h:.2f} м"
                place = "" if self.ph is None else (
                    f"; от точки {self.ph.dist:.2f} м, скорость {self.ph.speed:.2f} м/с, "
                    f"курс ±{math.degrees(self.ph.yaw_err):.1f}°")
                self._fail(f"«готов» не достигнут за {self.climb_timeout:.0f} с "
                           f"(цель {self.hold_alt} м, дальномер: {h}{place})")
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
