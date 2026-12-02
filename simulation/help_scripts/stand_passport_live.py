#!/usr/bin/env python3
"""stand_passport_live.py — режим 2 «паспорта стенда»: измерения на ЖИВОМ стенде.

WORM1 B1-7 (TASK-120). Запуск (стенд уже поднят `launch.sh --krot-train [--headless]`,
политика НЕ летает, окружение то же, что у стенда):

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=<как у стенда> GZ_PARTITION=<…>
    python3 help_scripts/stand_passport.py live --profile krot-train-gps --tag headless

Что делает (по порядку):
  1. ПАССИВНО (--passive-s): RTF и шаг физики (gz /world/<w>/stats + /clock против настенных
     часов), частоты и ВОЗРАСТ данных топиков с метками времени (B1-6).
  2. СБРОСЫ (--resets N): /krot/episode_reset → длительность каждой фазы по /krot/reset_phase.
  3. СТУПЕНЬКИ: закрывает mux (/krot/mux_gate false) и сам шлёт PositionTarget 20 Гц —
     скорость x, скорость y, yaw_rate, вертикальная скорость. Отклик — истинная поза Gazebo.
     После — открывает mux и делает сброс.
Узел работает на настенных часах; sim-время берёт из /clock (оба времени пишутся рядом).
"""
from __future__ import annotations

import argparse
import datetime as dt
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parent))
import stand_passport as sp          # noqa: E402

S = 1_000_000_000
STEP_DT = 0.02


def _stamp_ns(st) -> int:
    return int(st.sec) * S + int(getattr(st, "nanosec", getattr(st, "nsec", 0)))


class Probe:
    """Измерительный узел: копит метки времени и истинную позу, шлёт команды ступенек."""

    def __init__(self, world: str, model: str) -> None:
        import rclpy
        from geometry_msgs.msg import Pose2D
        from mavros_msgs.msg import AttitudeTarget, DebugValue, PositionTarget, State
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Bool, Float32MultiArray, String

        self.rclpy = rclpy
        self.PT, self.Pose2D, self.Bool, self.AT = PositionTarget, Pose2D, Bool, AttitudeTarget
        rclpy.init()
        self.node = Node("stand_passport_probe")
        self.lock = threading.Lock()
        self.sim_ns = 0                      # последнее /clock
        self.clock_log: list[tuple[float, int]] = []          # (wall, sim_ns)
        self.rx: dict[str, list[tuple[float, int, int]]] = {}  # топик → (wall, sim_ns приёма, stamp_ns)
        self.truth: list[tuple[float, float, float, float, float]] = []   # sim_t, x, y, z, yaw
        self.phases: list[tuple[float, float, str]] = []      # (wall, sim_t, фаза)
        self.ready: list[tuple[float, float, bool]] = []
        self.state = State()
        self.gz_stats: list[tuple[float, float, float, float]] = []  # wall, sim, real, step
        self.cmd_log: list[tuple[float, str, float]] = []     # sim_t, ось, значение
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        n = self.node
        n.create_subscription(Clock, "/clock", self._clock, be)

        def stamped(topic, typ, qos=10):
            self.rx[topic] = []
            n.create_subscription(typ, topic, lambda m, t=topic: self._rx(t, _stamp_ns(m.header.stamp)), qos)

        def plain(topic, typ, qos=10):
            self.rx[topic] = []
            n.create_subscription(typ, topic, lambda m, t=topic: self._rx(t, 0), qos)

        stamped("/krot/tof_ring_stamped", LaserScan)
        stamped("/krot/wall_gt_stamped", DebugValue)
        stamped("/drone/vl53l0x/ch0", LaserScan, qos_profile_sensor_data)
        stamped("/mavros/setpoint_raw/local", PositionTarget)
        plain("/krot/tof_ring", Float32MultiArray)
        plain("/krot/wall_gt", Float32MultiArray)
        plain("/mavros/local_position/odom", Odometry, qos_profile_sensor_data)
        self.rx["gz dynamic_pose"] = []
        n.create_subscription(String, "/krot/reset_phase", self._phase, 20)
        n.create_subscription(Bool, "/krot/episode_ready", self._ready, 10)
        n.create_subscription(State, "/mavros/state", lambda m: setattr(self, "state", m), 10)
        self.reset_pub = n.create_publisher(Pose2D, "/krot/episode_reset", 10)
        self.gate_pub = n.create_publisher(Bool, "/krot/mux_gate", 10)
        self.sp_pub = n.create_publisher(PositionTarget, "/mavros/setpoint_raw/local", 10)
        self.att_pub = n.create_publisher(AttitudeTarget, "/mavros/setpoint_raw/attitude", 10)
        from mavros_msgs.srv import CommandBool, CommandLong, SetMode
        self.SetMode, self.CommandBool, self.CommandLong = SetMode, CommandBool, CommandLong
        self.cmd_srv = n.create_client(CommandLong, "/mavros/cmd/command")
        self.mode_srv = n.create_client(SetMode, "/mavros/set_mode")
        self.arm_srv = n.create_client(CommandBool, "/mavros/cmd/arming")

        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        from gz.transport13 import Node as GzNode
        self.model = model
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f"/world/{world}/dynamic_pose/info", self._gz_pose)
        self.gz.subscribe(WorldStatistics, f"/world/{world}/stats", self._gz_stats)
        self._spin = threading.Thread(target=lambda: rclpy.spin(n), daemon=True)
        self._spin.start()

    # ── приём ──
    def _clock(self, m) -> None:
        ns = _stamp_ns(m.clock)
        with self.lock:
            self.sim_ns = ns
            self.clock_log.append((time.monotonic(), ns))

    def _rx(self, topic: str, stamp_ns: int) -> None:
        with self.lock:
            self.rx[topic].append((time.monotonic(), self.sim_ns, stamp_ns))

    def _phase(self, m) -> None:
        with self.lock:
            self.phases.append((time.monotonic(), self.sim_ns * 1e-9, m.data))

    def _ready(self, m) -> None:
        with self.lock:
            self.ready.append((time.monotonic(), self.sim_ns * 1e-9, bool(m.data)))

    def _gz_pose(self, msg) -> None:
        for p in msg.pose:
            if p.name == self.model:
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
                pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
                st = _stamp_ns(msg.header.stamp)
                with self.lock:
                    self.truth.append((st * 1e-9, p.position.x, p.position.y, p.position.z, yaw,
                                       roll, pitch))
                    self.rx["gz dynamic_pose"].append((time.monotonic(), self.sim_ns, st))
                return

    def _gz_stats(self, msg) -> None:
        with self.lock:
            self.gz_stats.append((time.monotonic(), _stamp_ns(msg.sim_time) * 1e-9,
                                  _stamp_ns(msg.real_time) * 1e-9, _stamp_ns(msg.step_size) * 1e-9))

    # ── помощники ──
    def sim_t(self) -> float:
        with self.lock:
            return self.sim_ns * 1e-9

    def pose(self):
        with self.lock:
            return self.truth[-1] if self.truth else None

    def wait_sim(self, seconds: float, tick=None, period: float = 0.05) -> None:
        """Ждать seconds SIM-времени; tick() зовётся каждые period sim-секунд."""
        t0 = self.sim_t()
        nxt = t0
        wall_deadline = time.monotonic() + seconds * 20 + 30
        while self.sim_t() - t0 < seconds and time.monotonic() < wall_deadline:
            if tick is not None and self.sim_t() >= nxt:
                tick()
                nxt += period
            time.sleep(0.002)

    def send(self, vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0) -> None:
        PT = self.PT
        m = PT()
        ns = self.sim_ns
        m.header.stamp.sec, m.header.stamp.nanosec = ns // S, ns % S
        m.coordinate_frame = PT.FRAME_LOCAL_NED
        m.type_mask = (PT.IGNORE_PX | PT.IGNORE_PY | PT.IGNORE_PZ | PT.IGNORE_AFX |
                       PT.IGNORE_AFY | PT.IGNORE_AFZ | PT.IGNORE_YAW)
        m.velocity.x, m.velocity.y, m.velocity.z, m.yaw_rate = vx, vy, vz, yaw_rate
        self.sp_pub.publish(m)

    def send_att(self, roll: float, pitch: float, yaw: float, thrust: float = 0.5) -> None:
        """Команда наклона (рад, кадр тела ROS FLU / мир ENU) и поле thrust. При GUID_OPTIONS 0
        thrust — скорость набора (0.5 = ноль); при GUID_OPTIONS 8 (профиль worm) — тяга 0…1."""
        AT = self.AT
        m = AT()
        ns = self.sim_ns
        m.header.stamp.sec, m.header.stamp.nanosec = ns // S, ns % S
        m.type_mask = AT.IGNORE_ROLL_RATE | AT.IGNORE_PITCH_RATE | AT.IGNORE_YAW_RATE
        cr, sr, cp, spi = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        m.orientation.w = cr * cp * cy + sr * spi * sy
        m.orientation.x = sr * cp * cy - cr * spi * sy
        m.orientation.y = cr * spi * cy + sr * cp * sy
        m.orientation.z = cr * cp * sy - sr * spi * cy
        m.thrust = thrust
        self.att_pub.publish(m)

    def set_mode(self, mode: str, timeout: float = 20.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.state.mode == mode:
                return True
            if self.mode_srv.service_is_ready():
                self.mode_srv.call_async(self.SetMode.Request(custom_mode=mode))
            time.sleep(1.0)
        return self.state.mode == mode

    def arm(self, value: bool, timeout: float = 20.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if bool(self.state.armed) == value:
                return True
            if self.arm_srv.service_is_ready():
                self.arm_srv.call_async(self.CommandBool.Request(value=value))
            time.sleep(1.0)
        return bool(self.state.armed) == value

    def truth_vel(self, window: float = 0.1):
        """Истинная скорость (vx, vy, vz) по последним позам Gazebo за окно, с."""
        with self.lock:
            tr = self.truth[-12:]
        if len(tr) < 3:
            return 0.0, 0.0, 0.0
        b = tr[-1]
        a = next((q for q in tr if b[0] - q[0] <= window), tr[0])
        dt_ = b[0] - a[0]
        if dt_ <= 1e-6:
            return 0.0, 0.0, 0.0
        return (b[1] - a[1]) / dt_, (b[2] - a[2]) / dt_, (b[3] - a[3]) / dt_

    def reset(self, x: float, y: float, yaw: float, timeout_wall: float = 240.0) -> bool:
        end = time.monotonic() + 15.0                 # discovery: reset_node должен нас увидеть
        while self.reset_pub.get_subscription_count() == 0 and time.monotonic() < end:
            time.sleep(0.1)
        if self.reset_pub.get_subscription_count() == 0:
            print("[live] ❌ у /krot/episode_reset нет подписчика (reset_node жив?)", file=sys.stderr)
            return False
        n0, ph0 = len(self.ready), len(self.phases)
        # подписчик «виден» ≠ он уже видит нас: шлём, ждём 3 с первую фазу, иначе повторяем
        # (reset_node игнорирует episode_reset, пока сброс идёт — повтор безвреден)
        for _try in range(6):
            self.reset_pub.publish(self.Pose2D(x=x, y=y, theta=yaw))
            t_try = time.monotonic() + 3.0
            while time.monotonic() < t_try and len(self.phases) == ph0:
                time.sleep(0.05)
            if len(self.phases) > ph0:
                break
        else:
            print("[live] ❌ reset_node не отреагировал на /krot/episode_reset за 18 с",
                  file=sys.stderr)
            return False
        end = time.monotonic() + timeout_wall
        while time.monotonic() < end:
            with self.lock:
                if len(self.ready) > n0:
                    return self.ready[-1][2]
            time.sleep(0.05)
        return False

    def close(self) -> None:
        self.node.destroy_node()
        self.rclpy.shutdown()


# ══════════════════════════ анализ ═════════════════════════════════════
def rate_age(rows: list[tuple[float, int, int]], name: str, src: str, wall0: float,
             wall1: float) -> dict:
    rows = [r for r in rows if wall0 <= r[0] <= wall1]
    if len(rows) < 5:
        return {"rate_sim": sp.not_measured(f"за окно пришло {len(rows)} сообщений {name} ({src})")}
    w = np.array([r[0] for r in rows])
    sim = np.array([r[1] for r in rows]) * 1e-9
    st = np.array([r[2] for r in rows]) * 1e-9
    how = f"{len(rows)} сообщений {name} за пассивное окно"
    dsim = np.diff(sim)
    dsim = dsim[dsim > 0]
    out = {
        "rate_sim": num_or_nm(lambda: 1.0 / np.median(dsim), "Гц (sim)",
                              how + "; 1/медиана интервала по /clock в момент приёма", src),
        "rate_wall": sp.num(1.0 / np.median(np.diff(w)), "Гц (wall)",
                            how + "; 1/медиана интервала по настенным часам", src),
        "period_sim_p95": num_or_nm(lambda: np.percentile(dsim, 95), "с (sim)", how, src),
        "period_sim_max": num_or_nm(lambda: dsim.max(), "с (sim)", how, src),
    }
    if st.max() > 0:
        age = sim - st
        ha = (how + "; возраст = /clock при приёме − header.stamp (время измерения); "
              "разрешение = период /clock")
        out["age_median"] = sp.num(np.median(age), "с (sim)", ha, src)
        out["age_p95"] = sp.num(np.percentile(age, 95), "с (sim)", ha, src)
        out["age_max"] = sp.num(age.max(), "с (sim)", ha, src)
    return out


def num_or_nm(fn, unit, how, src):
    try:
        return sp.num(float(fn()), unit, how, src)
    except Exception as e:  # noqa: BLE001
        return sp.not_measured(f"{how}: {e} ({src})")


def step_response(truth: np.ndarray, t_on: float, t_off: float, amp: float, col: str,
                  pre: float = 1.0) -> dict | None:
    """Отклик на ступеньку [t_on, t_off] величиной amp. col: vx|vy|vz|yaw_rate (из позы)."""
    m = (truth[:, 0] >= t_on - pre - 0.2) & (truth[:, 0] <= t_off + 0.2)
    tr = truth[m]
    if len(tr) < 30:
        return None
    t = np.arange(t_on - pre, t_off, STEP_DT)
    idx = {"vx": 1, "vy": 2, "vz": 3, "yaw_rate": 4}[col]
    val = np.unwrap(tr[:, 4]) if col == "yaw_rate" else tr[:, idx]
    v = np.gradient(np.interp(t, tr[:, 0], val), STEP_DT)
    k = int(0.06 / STEP_DT)
    v = np.convolve(v, np.ones(k) / k, mode="same")       # сглаживание 60 мс (шум разности)
    u = np.where(t >= t_on, amp, 0.0)
    y = v * np.sign(amp)

    def cross(level):
        i = np.flatnonzero((t >= t_on) & (y >= level * abs(amp)))
        return float(t[i[0]] - t_on) if len(i) else float("nan")
    tail = y[t >= t_off - 0.5]
    return {"u": u, "v": v, "t": t - t_on, "amp": amp, "t10": cross(0.1), "t50": cross(0.5),
            "t90": cross(0.9), "steady": float(np.mean(tail)) / abs(amp),
            "peak": float(y[t >= t_on].max()) / abs(amp)}


def steps_entries(resps: list[dict], unit: str, what: str, src: str, plots: Path,
                  name: str) -> dict:
    if not resps:
        return {"count": sp.not_measured(f"ступеньки {what} не сняты ({src})")}
    how = (f"ступеньки {what}: команда PositionTarget 20 Гц напрямую в MAVROS (mux закрыт), "
           f"отклик — производная истинной позы Gazebo (сетка {STEP_DT * 1e3:.0f} мс, сглаживание "
           "60 мс); t от первой команды ступеньки по /clock (включает доставку ROS→MAVROS→AP)")
    out = {"count": sp.num(len(resps), "шт", "число ступенек", src),
           "amplitude": sp.num(abs(resps[0]["amp"]), unit, "величина команды", src)}
    for key in ("t10", "t50", "t90"):
        vals = [r[key] for r in resps if math.isfinite(r[key])]
        out[key] = (sp.num(np.median(vals), "с (sim)", how + f"; до {key[1:]}% команды, медиана",
                           src, n=len(vals)) if vals else
                    sp.not_measured(f"не достигнуто {key[1:]}% команды за ступеньку ({src})"))
    out["steady_gain"] = sp.num(np.median([r["steady"] for r in resps]), "доля команды",
                                how + "; среднее за последние 0.5 с ступеньки / команда", src)
    out["peak_ratio"] = sp.num(np.median([r["peak"] for r in resps]), "доля команды",
                               how + "; максимум / команда (>1 = перерегулирование)", src)
    pairs = [(r["u"], r["v"]) for r in resps]
    fo = sp.fit_fopdt(pairs, STEP_DT, l_max=1.5)
    so = sp.fit_sopdt(pairs, STEP_DT, l_max=1.5) if fo else None
    out["model"] = sp.response_entries(fo, so, f"({unit})/({unit})", how, src)
    plt = sp._mpl()
    fig, ax = plt.subplots(figsize=(7.5, 4))
    for r in resps:
        ax.plot(r["t"], r["v"] / r["amp"], lw=0.9, alpha=0.7)
    ax.plot(resps[0]["t"], resps[0]["u"] / resps[0]["amp"], "k--", lw=0.8, label="команда")
    if fo and fo["r2"] >= sp.R2_MIN:
        tt = resps[0]["t"]
        ax.plot(tt, fo["K"] * (1 - np.exp(-np.clip(tt - fo["L"], 0, None) / fo["tau"])) * (tt >= 0),
                "r", lw=1.6, label=f"модель L={fo['L']:.2f}с τ={fo['tau']:.2f}с K={fo['K']:.2f}")
    ax.set(xlabel="время от команды, с (sim)", ylabel="отклик / команда",
           title=f"Ступеньки: {what} ({len(resps)} шт)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(plots / f"live_step_{name}.png", dpi=110)
    plt.close(fig)
    return out


# ══════════════════════════ сценарий ═══════════════════════════════════
def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(prog="stand_passport.py live")
    ap.add_argument("--profile", default="krot-train-gps")
    ap.add_argument("--tag", default="headless", help="headless|headed — попадает в имя каталога")
    ap.add_argument("--world", default=os.environ.get("DEFAULT_WORLD", "v5_p0_straight"))
    ap.add_argument("--model", default="iris_claudedrone")
    ap.add_argument("--passive-s", type=float, default=20.0, help="пассивное окно, с настенных")
    ap.add_argument("--resets", type=int, default=3)
    ap.add_argument("--repeats", type=int, default=3, help="ступенек каждого вида")
    ap.add_argument("--spawn", default="0.0,-3.0,1.5708", help="x,y,yaw позы сброса (подальше от стен)")
    ap.add_argument("--hold-alt", type=float, default=1.0)
    ap.add_argument("--no-steps", action="store_true", help="только пассивные замеры и сбросы")
    ap.add_argument("--tilt-only", action="store_true",
                    help="только ступеньки наклона (дописать в существующий passport.yaml в --out)")
    ap.add_argument("--worm", action="store_true",
                    help="профиль без GPS (launch.sh --worm): GUIDED_NOGPS, взлёт тягой, тяга "
                         "висения, отклик по тяге, наклон; без сбросов reset_node")
    ap.add_argument("--thrust-step", type=float, default=0.05)
    ap.add_argument("--worm-shift", default="-1.5,0.5",
                    help="dx,dy (м, мир): после взлёта отойти от места спавна на свободное место — "
                         "дублеты наклона сносят дрон на ~0.5 м, у стены это столкновение")
    ap.add_argument("--tilt-deg", type=float, default=5.0)
    ap.add_argument("--tilt-s", type=float, default=1.0, help="длительность полуволны дублета, с")
    ap.add_argument("--startup-s", type=float, default=None,
                    help="время от вызова launch.sh до появления узлов krot, с настенных "
                         "(меряет вызывающий скрипт секундомером вокруг launch.sh)")
    ap.add_argument("--out", default="")
    a = ap.parse_args(argv)
    out = Path(a.out) if a.out else (Path(__file__).resolve().parents[2] / "docs" /
                                     "stand_passport" /
                                     f"{dt.date.today().isoformat()}_{a.profile}_live-{a.tag}")
    out.mkdir(parents=True, exist_ok=True)
    src = f"живой стенд, мир {a.world}, {a.tag}"
    sx, sy, syaw = (float(v) for v in a.spawn.split(","))
    p = Probe(a.world, a.model)
    passport: dict = {"meta": {
        "profile": a.profile, "mode": f"live (режим 2, живой стенд, {a.tag})",
        "taken": dt.datetime.now().strftime("%F %T"), "git_sha": sp.git_sha(),
        "sources": [src, f"GZ_PARTITION={os.environ.get('GZ_PARTITION', '')} "
                         f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '')}"]}}
    passport["startup"] = {"launch_to_krot_nodes": (
        sp.num(a.startup_s, "с (wall)", "секундомер вызывающего скрипта: от вызова launch.sh до "
               "появления топика /krot/reset_phase в `ros2 topic list` (опрос раз в 1 с); до "
               "первого полёта добавить reset.total_wall", src)
        if a.startup_s is not None else
        sp.not_measured("время запуска стенда не передано (--startup-s)"))}
    passport["useful_flight_share"] = sp.not_measured(
        "зависит от цикла обучения, в сеансе паспорта не воспроизводится — берётся из режима 1 "
        "(flight_logs.*.useful_flight_share, sim-time) и переводится в настенное через "
        "time_base.rtf")
    try:
        print("[live] жду /clock и позу Gazebo …", flush=True)
        end = time.monotonic() + 30
        while (p.sim_t() == 0 or p.pose() is None) and time.monotonic() < end:
            time.sleep(0.1)
        if p.sim_t() == 0 or p.pose() is None:
            print("[live] ❌ нет /clock или позы Gazebo — стенд поднят? env совпадает?",
                  file=sys.stderr)
            return 1

        if a.worm:
            passport["worm"] = run_worm(p, a, src, out)
            (out / "passport.yaml").write_text(yaml.safe_dump(passport, allow_unicode=True,
                                                              sort_keys=False, width=110))
            sp.write_md(passport, out / "passport.md", [
                "python3 help_scripts/stand_passport.py live " + " ".join(argv),
                "python3 help_scripts/stand_passport.py --diff <старый> <новый> --threshold 0.10"])
            print(f"[live] ✅ {out}/passport.yaml, passport.md")
            return 0
        if a.tilt_only:
            if not p.reset(sx, sy, syaw):
                print("[live] ❌ сброс не удался", file=sys.stderr)
                return 1
            p.wait_sim(1.0)
            tilt = run_tilt(p, a, src, out)
            p.gate_pub.publish(p.Bool(data=True))
            p.reset(sx, sy, syaw)
            f = out / "passport.yaml"
            old = yaml.safe_load(f.read_text()) if f.is_file() else passport
            old.setdefault("steps", {})
            old["steps"].pop("skipped", None)
            old["steps"].update(tilt)
            old["meta"]["sources"].append(f"ступеньки наклона досняты {passport['meta']['taken']}, "
                                          f"git {passport['meta']['git_sha']}")
            f.write_text(yaml.safe_dump(old, allow_unicode=True, sort_keys=False, width=110))
            sp.write_md(old, out / "passport.md", [
                "python3 help_scripts/stand_passport.py live --profile … --tag … "
                "(полный прогон)",
                "python3 help_scripts/stand_passport.py live " + " ".join(argv),
                "python3 help_scripts/stand_passport.py --diff <старый> <новый> --threshold 0.10"])
            print(f"[live] ✅ наклон дописан в {f}")
            return 0

        # ── 1. сброс → висение (для замеров в полёте) ──
        resets_ok = 0
        print(f"[live] сбросы ×{a.resets} …", flush=True)
        for i in range(a.resets):
            ok = p.reset(sx, sy, syaw)
            resets_ok += ok
            print(f"[live]   сброс {i + 1}: {'ok' if ok else 'ПРОВАЛ'}", flush=True)
            if ok:
                p.wait_sim(1.0)
        passport["reset"] = reset_entries(p, resets_ok, a.resets, src)

        # ── 2. пассивное окно (в висении под mux: все топики тракта живы) ──
        print(f"[live] пассивное окно {a.passive_s:.0f} с …", flush=True)
        w0 = time.monotonic()
        time.sleep(a.passive_s)
        w1 = time.monotonic()
        passport["time_base"] = timebase_entries(p, w0, w1, src)
        with p.lock:
            rx = {k: list(v) for k, v in p.rx.items()}
        passport["topics"] = {k.strip("/").replace("/", "_").replace(" ", "_"):
                              rate_age(v, k, src, w0, w1) for k, v in rx.items()}

        # ── 3. ступеньки ──
        if a.no_steps or not resets_ok:
            passport["steps"] = {"skipped": sp.not_measured(
                "ступеньки не снимались (--no-steps или сброс не удался)")}
        else:
            passport["steps"] = run_steps(p, a, src, out)
            passport["steps"].update(run_tilt(p, a, src, out))
            p.gate_pub.publish(p.Bool(data=True))
            p.reset(sx, sy, syaw)
    finally:
        p.gate_pub.publish(p.Bool(data=True))
        time.sleep(0.2)
        p.close()
    (out / "passport.yaml").write_text(yaml.safe_dump(passport, allow_unicode=True,
                                                      sort_keys=False, width=110))
    sp.write_md(passport, out / "passport.md", [
        "python3 help_scripts/stand_passport.py live " + " ".join(argv),
        "python3 help_scripts/stand_passport.py --diff <старый> <новый> --threshold 0.10"])
    print(f"[live] ✅ {out}/passport.yaml, passport.md")
    return 0


def timebase_entries(p: Probe, w0: float, w1: float, src: str) -> dict:
    with p.lock:
        cl = [c for c in p.clock_log if w0 <= c[0] <= w1]
        gs = [g for g in p.gz_stats if w0 <= g[0] <= w1]
    out = {}
    if len(cl) > 10:
        rtf = (cl[-1][1] - cl[0][1]) * 1e-9 / (cl[-1][0] - cl[0][0])
        d = np.diff([c[1] for c in cl]) * 1e-9
        out["rtf"] = sp.num(rtf, "sim-с / wall-с", f"прирост /clock за пассивное окно "
                            f"{w1 - w0:.0f} с / настенное время", src)
        out["clock_period_sim"] = sp.num(np.median(d[d > 0]), "с (sim)",
                                         "медианный шаг /clock (разрешение sim-времени в ROS)", src)
        out["clock_rate_wall"] = sp.num(len(cl) / (cl[-1][0] - cl[0][0]), "Гц (wall)",
                                        "сообщений /clock в настенную секунду", src)
    else:
        out["rtf"] = sp.not_measured(f"/clock: {len(cl)} сообщений за окно ({src})")
    if len(gs) > 3:
        out["physics_step"] = sp.num(gs[-1][3], "с", "gz /world/<w>/stats: step_size", src)
        out["rtf_gz_stats"] = sp.num((gs[-1][1] - gs[0][1]) / (gs[-1][2] - gs[0][2]),
                                     "sim-с / wall-с", "gz /world/<w>/stats: Δsim_time/Δreal_time "
                                     "за пассивное окно", src)
    else:
        out["physics_step"] = sp.not_measured(f"gz stats: {len(gs)} сообщений ({src})")
    return out


def reset_entries(p: Probe, ok: int, total: int, src: str) -> dict:
    with p.lock:
        ph = list(p.phases)
    out = {"attempts": sp.num(total, "шт", "подано episode_reset", src),
           "succeeded": sp.num(ok, "шт", "пришёл episode_ready(true)", src)}
    per: dict[str, list[tuple[float, float]]] = {}
    cycles = []
    start = None
    for (w, s, name), nxt in zip(ph, ph[1:] + [None]):
        if name == "disarm":
            start = (w, s)
        if name == "idle":
            if start:
                cycles.append((w - start[0], s - start[1]))
            start = None
            continue
        if nxt is not None:
            per.setdefault(name, []).append((nxt[0] - w, nxt[1] - s))
    how = "интервал между соседними сообщениями /krot/reset_phase; медиана по сбросам"
    out["phases"] = {}
    for name, v in per.items():
        out["phases"][name] = {
            "sim": sp.num(np.median([x[1] for x in v]), "с (sim)", how, src, n=len(v)),
            "wall": sp.num(np.median([x[0] for x in v]), "с (wall)", how, src),
            "sim_max": sp.num(max(x[1] for x in v), "с (sim)", how + "; максимум", src)}
    if cycles:
        out["total_sim"] = sp.num(np.median([c[1] for c in cycles]), "с (sim)",
                                  "от фазы disarm до idle, медиана", src, n=len(cycles))
        out["total_wall"] = sp.num(np.median([c[0] for c in cycles]), "с (wall)",
                                   "от фазы disarm до idle, медиана", src)
        out["total_sim_min"] = sp.num(min(c[1] for c in cycles), "с (sim)",
                                      "от фазы disarm до idle, самый быстрый сброс", src)
        out["total_sim_max"] = sp.num(max(c[1] for c in cycles), "с (sim)",
                                      "от фазы disarm до idle, самый долгий сброс (медиана "
                                      "скрывает сбросы, где автопилот отказывал в арме)", src)
    return out


def run_steps(p: Probe, a, src: str, out: Path) -> dict:
    """mux закрыт; сами держим высоту (P по истинной z) и шлём ступеньки."""
    plan = [("velocity_x", "vx", "м/с", "скорость по x мира", dict(vx=-0.3), 2.5),
            ("velocity_y", "vy", "м/с", "скорость по y мира", dict(vy=0.3), 2.5),
            ("yaw_rate", "yaw_rate", "рад/с", "скорость рыскания", dict(yaw_rate=0.5), 2.0),
            ("vertical_velocity", "vz", "м/с", "вертикальная скорость", dict(vz=0.3), 1.5)]
    p.gate_pub.publish(p.Bool(data=False))
    hold = {"alt": p.pose()[3]}

    def hover(**cmd):
        z = p.pose()[3]
        base = dict(vx=0.0, vy=0.0, yaw_rate=0.0,
                    vz=max(-0.5, min(0.5, 1.0 * (hold["alt"] - z))))
        base.update(cmd)
        p.send(**base)

    p.wait_sim(2.0, tick=hover)
    marks: dict[str, list[tuple[float, float, float]]] = {}
    for name, col, unit, what, cmd, dur in plan:
        print(f"[live] ступеньки: {what} …", flush=True)
        for k in range(a.repeats):
            sign = 1.0 if k % 2 == 0 else -1.0          # туда-обратно: остаёмся на месте
            c = {kk: vv * sign for kk, vv in cmd.items()}
            t_on = p.sim_t()
            p.wait_sim(dur, tick=lambda c=c: hover(**c))
            t_off = p.sim_t()
            if col == "vz":
                hold["alt"] = p.pose()[3]               # новая высота удержания
            p.wait_sim(2.5, tick=hover)
            marks.setdefault(name, []).append((t_on, t_off, list(c.values())[0]))
        if col == "vz":
            hold["alt"] = a.hold_alt
            p.wait_sim(3.0, tick=hover)
    with p.lock:
        truth = np.array(p.truth)
    res = {}
    for name, col, unit, what, _cmd, _dur in plan:
        resps = [r for r in (step_response(truth, t0, t1, amp, col) for t0, t1, amp in marks[name])
                 if r]
        res[name] = steps_entries(resps, unit, what, src, out, name)
    return res


G = 9.80665


class WormHover:
    """Измерительный контур удержания в профиле БЕЗ GPS: высота и место держатся по ИСТИННОЙ
    позе Gazebo (это стенд-измеритель, не пилот: пилоту истина запрещена, R3). Команды —
    AttitudeTarget: наклон + тяга 0…1 (GUID_OPTIONS 8)."""

    def __init__(self, p: Probe, z_ref: float, thrust0: float = 0.30) -> None:
        self.p, self.z_ref = p, z_ref
        self.th_i = thrust0                       # интегратор = текущая оценка тяги висения
        pose = p.pose()
        self.x_ref, self.y_ref, self.yaw_ref = pose[1], pose[2], pose[4]
        self.thrust_override: float | None = None
        self.tilt_override: tuple[float, float] | None = None
        self.hold_xy = True
        self.last_thrust = thrust0
        self.log: list[tuple[float, float, float, float]] = []   # sim_t, thrust, roll, pitch
        self.crashed = False

    def tick(self) -> None:
        p = self.p
        t, x, y, z, yaw = p.pose()[:5]
        roll_t, pitch_t = p.pose()[5], p.pose()[6]
        if abs(roll_t) > 0.6 or abs(pitch_t) > 0.6 or z < -0.5:
            self.crashed = True                      # опрокинулся/упал: моторы в ноль
            p.send_att(0.0, 0.0, self.yaw_ref, 0.0)
            return
        vx, vy, vz = p.truth_vel()
        dt_ = 0.02
        if self.thrust_override is None:
            err = self.z_ref - z
            self.th_i = min(0.6, max(0.15, self.th_i + 0.04 * err * dt_ * 5))
            thrust = self.th_i + 0.25 * err - 0.12 * vz
        else:
            thrust = self.thrust_override
        thrust = min(0.75, max(0.05, thrust))
        if self.tilt_override is not None:
            roll, pitch = self.tilt_override
        elif self.hold_xy:
            ax = 0.8 * (self.x_ref - x) - 1.2 * vx          # желаемое ускорение в мире
            ay = 0.8 * (self.y_ref - y) - 1.2 * vy
            c, s_ = math.cos(yaw), math.sin(yaw)
            axb, ayb = ax * c + ay * s_, -ax * s_ + ay * c   # в кадр тела (x вперёд, y влево)
            lim = math.radians(6.0)
            pitch = max(-lim, min(lim, axb / G))             # FLU: +pitch = нос вниз = вперёд
            roll = max(-lim, min(lim, -ayb / G))             # FLU: +roll = правый борт вниз
        else:
            roll = pitch = 0.0
        self.last_thrust = thrust
        self.log.append((p.sim_t(), thrust, roll, pitch))
        p.send_att(roll, pitch, self.yaw_ref, thrust)


def run_worm(p: Probe, a, src: str, out: Path) -> dict:
    """Профиль без GPS: GUIDED_NOGPS → арм → взлёт тягой → тяга висения → ступеньки тяги →
    дублеты наклона → посадка. Всё по истинной позе Gazebo."""
    res: dict = {}
    print("[live] worm: режим GUIDED_NOGPS, арм …", flush=True)
    end = time.monotonic() + 60
    while not p.state.connected and time.monotonic() < end:
        time.sleep(0.5)
    ok_mode = p.set_mode("GUIDED_NOGPS")
    res["mode_guided_nogps"] = sp.num(int(ok_mode), "0/1", "MAVROS set_mode GUIDED_NOGPS принят "
                                      "(по /mavros/state)", src)
    if not ok_mode:
        return res
    z0 = p.pose()[3]
    h = WormHover(p, z_ref=z0 + a.hold_alt - 0.2)
    ok_arm = p.arm(True)
    res["arm_without_position"] = sp.num(int(ok_arm), "0/1", "арм в GUIDED_NOGPS без GPS и без "
                                         "оценки положения (ARMING_SKIPCHK 1)", src)
    if not ok_arm:
        return res
    try:
        t_to = p.sim_t()
        p.wait_sim(8.0, tick=h.tick, period=0.02)             # взлёт и установление
        z = p.pose()[3]
        climbed = z - z0
        res["takeoff_by_thrust"] = {
            "climbed": sp.num(climbed, "м", "набор высоты за 8 с sim после арма командами тяги "
                              "(контур высоты измерителя по истинной позе)", src),
            "ok": sp.num(int(climbed > 0.5), "0/1", "взлетел (набор > 0.5 м)", src)}
        if climbed <= 0.5:
            return res
        dx_, dy_ = (float(v) for v in a.worm_shift.split(","))
        h.x_ref, h.y_ref = h.x_ref + dx_, h.y_ref + dy_       # отойти от стены на свободное место
        p.wait_sim(8.0, tick=h.tick, period=0.02)
        pose = p.pose()
        off = math.hypot(pose[1] - h.x_ref, pose[2] - h.y_ref)
        res["hold_position_error"] = sp.num(off, "м", "расстояние до заданной точки через 8 с после "
                                            f"команды отойти на ({dx_}, {dy_}) м — удержание места "
                                            "измерителем по истинной позе", src)
        if off > 0.4:
            res["aborted"] = sp.not_measured(f"дрон не вышел в точку замеров (ошибка {off:.2f} м) — "
                                             f"ступеньки не снимались ({src})")
            return res
        tail = [r[1] for r in h.log if r[0] >= p.sim_t() - 2.0]
        zs = [q[3] for q in p.truth if q[0] >= p.sim_t() - 2.0]
        hover = float(np.mean(tail))
        res["hover_thrust"] = {
            "value": sp.num(hover, "доля 0–1", "средняя команда тяги (SET_ATTITUDE_TARGET.thrust, "
                            "GUID_OPTIONS 8) за последние 2 с висения на постоянной высоте", src,
                            n=len(tail)),
            "thrust_std": sp.num(float(np.std(tail)), "доля 0–1", "СКО команды тяги за те же 2 с",
                                 src),
            "altitude_std": sp.num(float(np.std(zs)), "м", "СКО истинной высоты за те же 2 с", src)}

        # ── ступеньки тяги ──
        print("[live] worm: ступеньки тяги …", flush=True)
        marks = []
        for k in range(a.repeats * 2):
            sign = 1.0 if k % 2 == 0 else -1.0
            base = float(np.mean([r[1] for r in h.log if r[0] >= p.sim_t() - 1.0]))
            h.thrust_override = base + sign * a.thrust_step
            t0 = p.sim_t()
            p.wait_sim(0.6, tick=h.tick, period=0.02)
            t1 = p.sim_t()
            h.thrust_override = None
            marks.append((t0, t1, sign * a.thrust_step, base))
            p.wait_sim(3.5, tick=h.tick, period=0.02)
        with p.lock:
            truth = np.array(p.truth)
        res["thrust_step"] = thrust_entries(truth, marks, a, src, out)

        # ── дублеты наклона ──
        marks_t: dict[str, list] = {"roll": [], "pitch": []}
        th = math.radians(a.tilt_deg)
        for axis in ("roll", "pitch"):
            print(f"[live] worm: наклон {axis} ±{a.tilt_deg:.0f}° …", flush=True)
            for k in range(a.repeats):
                sign = 1.0 if k % 2 == 0 else -1.0
                ang = (sign * th, 0.0) if axis == "roll" else (0.0, sign * th)
                t0 = p.sim_t()
                h.tilt_override = ang
                p.wait_sim(a.tilt_s, tick=h.tick, period=0.02)
                t1 = p.sim_t()
                h.tilt_override = (-ang[0], -ang[1])
                p.wait_sim(a.tilt_s, tick=h.tick, period=0.02)
                t2 = p.sim_t()
                h.tilt_override = None
                marks_t[axis].append((t0, t1, t2, sign * th))
                p.wait_sim(4.0, tick=h.tick, period=0.02)
        with p.lock:
            truth = np.array(p.truth)
        cmd = np.array(h.log)                                 # sim_t, thrust, roll, pitch
        for axis, col, ccol in (("roll", 5, 2), ("pitch", 6, 3)):
            resps = []
            for t0, t1, t2, amp in marks_t[axis]:
                m = (truth[:, 0] >= t0 - 0.7) & (truth[:, 0] <= t2 + 0.1)
                tr = truth[m]
                if len(tr) < 30:
                    continue
                t = np.arange(t0 - 0.5, t2, TILT_DT)
                y = np.interp(t, tr[:, 0], tr[:, col])
                # вход — ФАКТИЧЕСКИ отправленная команда наклона (до дублета удержание места
                # уже наклоняет дрон: идеальный «ноль до ступеньки» неверен)
                idx = np.clip(np.searchsorted(cmd[:, 0], t, side="right") - 1, 0, len(cmd) - 1)
                u = cmd[idx, ccol]
                resps.append({"t": t - t0, "u": u, "y": y, "amp": amp, "t1": t1 - t0})
            res[f"tilt_{axis}"] = tilt_entries(
                resps, axis, a, src, out,
                mode="GUIDED_NOGPS без GPS; тяга (GUID_OPTIONS 8) держит высоту контуром "
                     "измерителя; вход модели — фактически отправленная команда наклона")
        res["crashed"] = sp.num(int(h.crashed), "0/1", "за сеанс крен/тангаж превышал 0.6 рад или "
                                "дрон упал ниже пола (1 = замеры недействительны)", src)
        res["flight_time"] = sp.num(p.sim_t() - t_to, "с (sim)", "время в воздухе за сеанс "
                                    "(удержание места — измерителем по истинной позе)", src)
    finally:
        print("[live] worm: посадка …", flush=True)
        h.tilt_override = None
        z_now = p.pose()[3]
        for k in range(60):                                   # плавное снижение ~6 с
            h.z_ref = max(0.0, z_now - (z_now + 0.1) * (k + 1) / 60)
            p.wait_sim(0.1, tick=h.tick, period=0.02)
            if p.pose()[3] < 0.28:
                break
        h.thrust_override = 0.0
        p.wait_sim(1.0, tick=h.tick, period=0.02)
        if not p.arm(False, timeout=6.0):
            # обычный disarm автопилот отклоняет, пока не признал посадку (без оценки положения
            # детектор посадки срабатывает не всегда) — принудительный, как в reset_node
            for _ in range(5):
                p.cmd_srv.call_async(p.CommandLong.Request(command=400, param1=0.0, param2=21196.0))
                time.sleep(1.0)
                if not p.state.armed:
                    break
        res["disarmed_after_landing"] = sp.num(int(not p.state.armed), "0/1",
                                               "моторы выключены после посадки (обычный disarm, "
                                               "при отказе — принудительный 21196)", src)
    return res


def thrust_entries(truth: np.ndarray, marks: list, a, src: str, out: Path) -> dict:
    """Отклик «ступенька тяги → вертикальное ускорение» по истинной высоте Gazebo."""
    resps = []
    for t0, t1, amp, base in marks:
        m = (truth[:, 0] >= t0 - 0.8) & (truth[:, 0] <= t1 + 0.1)
        tr = truth[m]
        if len(tr) < 30:
            continue
        t = np.arange(t0 - 0.5, t1, STEP_DT)
        z = np.interp(t, tr[:, 0], tr[:, 3])
        vz = np.gradient(z, STEP_DT)
        k = int(0.08 / STEP_DT)
        az = np.convolve(np.gradient(vz, STEP_DT), np.ones(k) / k, mode="same")
        az = az - np.mean(az[(t < t0) & (t > t0 - 0.4)])      # ноль = ускорение до ступеньки
        resps.append({"t": t - t0, "u": np.where(t >= t0, amp, 0.0), "az": az, "amp": amp,
                      "base": base, "dv": float(np.interp(t1, t, vz) - np.interp(t0, t, vz)),
                      "hold": t1 - t0})
    if not resps:
        return {"count": sp.not_measured(f"ступеньки тяги не сняты ({src})")}
    how = (f"ступеньки тяги ±{a.thrust_step} вокруг тяги висения на 0.6 с (контур высоты "
           "измерителя на это время отключён), команда SET_ATTITUDE_TARGET.thrust 50 Гц; отклик — "
           f"вторая производная истинной высоты Gazebo (сетка {STEP_DT * 1e3:.0f} мс, сглаживание "
           "80 мс); t от первой команды ступеньки по /clock")
    gains = [r["dv"] / r["hold"] / r["amp"] for r in resps]
    e = {"count": sp.num(len(resps), "шт", "число ступенек (вверх и вниз поровну)", src),
         "amplitude": sp.num(a.thrust_step, "доля тяги", "величина ступеньки", src),
         "accel_per_thrust": sp.num(float(np.median(gains)), "(м/с²) на единицу тяги",
                                    how + "; усиление = Δvz за ступеньку / длительность / Δтяги, "
                                    "медиана", src, n=len(gains)),
         "accel_per_thrust_up": sp.num(float(np.median([g for g, r in zip(gains, resps) if r["amp"] > 0])),
                                       "(м/с²) на единицу тяги", how + "; только ступеньки вверх", src),
         "accel_per_thrust_down": sp.num(float(np.median([g for g, r in zip(gains, resps) if r["amp"] < 0])),
                                         "(м/с²) на единицу тяги", how + "; только ступеньки вниз", src)}
    fo = sp.fit_fopdt([(r["u"], r["az"]) for r in resps], STEP_DT, l_max=0.4, tau_range=(0.01, 0.5))
    e["model"] = sp.response_entries(fo, None, "(м/с²)/(ед. тяги)", how, src)
    plt = sp._mpl()
    fig, ax = plt.subplots(figsize=(7.5, 4))
    for r in resps:
        ax.plot(r["t"], r["az"] / r["amp"], lw=0.9, alpha=0.7)
    if fo and fo["r2"] >= sp.R2_MIN:
        tt = resps[0]["t"]
        ax.plot(tt, fo["K"] * (1 - np.exp(-np.clip(tt - fo["L"], 0, None) / fo["tau"])) * (tt >= 0),
                "r", lw=1.6, label=f"модель L={fo['L'] * 1e3:.0f}мс τ={fo['tau'] * 1e3:.0f}мс "
                                   f"K={fo['K']:.1f}")
        ax.legend(fontsize=8)
    ax.set(xlabel="время от ступеньки, с (sim)", ylabel="ускорение / Δтяги, (м/с²)/ед.",
           title=f"Ступеньки тяги ({len(resps)} шт)")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "live_step_thrust.png", dpi=110)
    plt.close(fig)
    return e


TILT_DT = 0.01


def run_tilt(p: Probe, a, src: str, out: Path) -> dict:
    """Ступеньки НАКЛОНА дублетом: +θ на T с, затем −θ на T с (скорость возвращается к нулю),
    потом удержание нулевой скоростью. Команда — AttitudeTarget 50 Гц, отклик — истинные
    roll/pitch из позы Gazebo (~59 Гц)."""
    th = math.radians(a.tilt_deg)
    p.gate_pub.publish(p.Bool(data=False))
    hold = {"alt": p.pose()[3]}

    def hover():
        z = p.pose()[3]
        p.send(vz=max(-0.5, min(0.5, 1.0 * (hold["alt"] - z))))

    p.wait_sim(2.0, tick=hover)
    marks: dict[str, list[tuple[float, float, float, float]]] = {"roll": [], "pitch": []}
    for axis in ("roll", "pitch"):
        print(f"[live] ступеньки наклона: {axis} ±{a.tilt_deg:.0f}° …", flush=True)
        for k in range(a.repeats):
            sign = 1.0 if k % 2 == 0 else -1.0
            yaw = p.pose()[4]
            ang = {"roll": 0.0, "pitch": 0.0}
            ang[axis] = sign * th
            t0 = p.sim_t()
            p.wait_sim(a.tilt_s, tick=lambda: p.send_att(ang["roll"], ang["pitch"], yaw),
                       period=0.02)
            t1 = p.sim_t()
            p.wait_sim(a.tilt_s, tick=lambda: p.send_att(-ang["roll"], -ang["pitch"], yaw),
                       period=0.02)
            t2 = p.sim_t()
            marks[axis].append((t0, t1, t2, sign * th))
            p.wait_sim(3.0, tick=hover)
    with p.lock:
        truth = np.array(p.truth)
    res = {}
    for axis, col in (("roll", 5), ("pitch", 6)):
        resps = []
        for t0, t1, t2, amp in marks[axis]:
            m = (truth[:, 0] >= t0 - 0.7) & (truth[:, 0] <= t2 + 0.1)
            tr = truth[m]
            if len(tr) < 30:
                continue
            t = np.arange(t0 - 0.5, t2, TILT_DT)
            y = np.interp(t, tr[:, 0], tr[:, col])
            y = y - np.mean(y[t < t0])                       # ноль = наклон в висении до команды
            u = np.where(t < t0, 0.0, np.where(t < t1, amp, -amp))
            resps.append({"t": t - t0, "u": u, "y": y, "amp": amp, "t1": t1 - t0})
        res[f"tilt_{axis}"] = tilt_entries(resps, axis, a, src, out)
    return res


def tilt_entries(resps: list[dict], axis: str, a, src: str, out: Path,
                 mode: str = "GUIDED (thrust 0.5 = нулевая вертикальная скорость), mux закрыт") -> dict:
    if not resps:
        return {"count": sp.not_measured(f"ступеньки наклона {axis} не сняты ({src})")}
    # знак: кадры команды (ROS FLU через MAVROS) и истины (gz) могут отличаться знаком оси
    corr = sum(float(np.dot(r["u"], r["y"])) for r in resps)
    sgn = 1.0 if corr >= 0 else -1.0
    pairs = [(r["u"], sgn * r["y"]) for r in resps]
    how = (f"дублет наклона {axis} ±{a.tilt_deg:.0f}° (по {a.tilt_s:.1f} с), команда "
           f"/mavros/setpoint_raw/attitude 50 Гц; режим: {mode}; "
           f"отклик — истинный {axis} из позы Gazebo ~59 Гц (шаг 17 мс), "
           f"сетка {TILT_DT * 1e3:.0f} мс; t от первой команды по /clock (включает доставку "
           "ROS→MAVROS→автопилот)")
    e = {"count": sp.num(len(resps), "шт", "число дублетов", src),
         "amplitude": sp.num(a.tilt_deg, "град", "величина команды наклона", src),
         "sign_command_vs_truth": sp.num(sgn, "—", "знак корреляции команды и истинного угла "
                                         "(−1 = оси команды и позы Gazebo противоположны)", src)}
    for lvl, key in ((0.1, "t10"), (0.5, "t50"), (0.9, "t90")):
        vals = []
        for r in resps:
            y = sgn * r["y"] * np.sign(r["amp"])
            i = np.flatnonzero((r["t"] >= 0) & (r["t"] < r["t1"]) & (y >= lvl * abs(r["amp"])))
            if len(i):
                vals.append(float(r["t"][i[0]]))
        e[key] = (sp.num(np.median(vals), "с (sim)", how + f"; первая полуволна, до "
                         f"{int(lvl * 100)}% команды, медиана", src, n=len(vals)) if vals else
                  sp.not_measured(f"не достигнуто {int(lvl * 100)}% команды ({src})"))
    fo = sp.fit_fopdt(pairs, TILT_DT, l_max=0.5, tau_range=(0.005, 1.0))
    so = sp.fit_sopdt(pairs, TILT_DT, l_max=0.5) if fo else None
    e["model"] = sp.response_entries(fo, so, "рад/рад", how, src)
    plt = sp._mpl()
    fig, ax = plt.subplots(figsize=(7.5, 4))
    for r in resps:
        ax.plot(r["t"], np.degrees(sgn * r["y"]) * np.sign(r["amp"]), lw=1.0, alpha=0.8)
    r0 = resps[0]
    ax.plot(r0["t"], np.degrees(r0["u"]) * np.sign(r0["amp"]), "k--", lw=0.8, label="команда")
    if fo and fo["r2"] >= sp.R2_MIN:
        a_ = math.exp(-TILT_DT / fo["tau"])
        ud = sp._delay(r0["u"] * np.sign(r0["amp"]), int(round(fo["L"] / TILT_DT)))
        ax.plot(r0["t"], np.degrees(fo["K"] * sp._first_order(ud, a_)), "r", lw=1.5,
                label=f"модель L={fo['L'] * 1e3:.0f}мс τ={fo['tau'] * 1e3:.0f}мс K={fo['K']:.2f}")
    ax.set(xlabel="время от команды, с (sim)", ylabel=f"{axis}, град (знак приведён)",
           title=f"Дублет наклона: {axis} ({len(resps)} шт)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / f"live_step_tilt_{axis}.png", dpi=110)
    plt.close(fig)
    return e


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
