#!/usr/bin/env python3
"""worm_episodes.py — серия эпизодов на стенде worm без ручных действий (WORM1 B2-1).

Каждый эпизод: сброс (/worm/episode_reset) → взлёт узлом сброса → «готов» → N секунд
СКРИПТОВЫХ команд наклона, рыскания и тяги через /worm/cmd_attitude → следующий сброс.
Запись ведёт worm_recorder_node (формат worm_record_v1). После серии — мягкая посадка.

Скрипт команд (20 с): висение; дублеты крена ±; дублеты тангажа ±; рыскание ±; ступеньки тяги ±.
Высоту во время скрипта держит контур по НИЖНЕМУ ДАЛЬНОМЕРУ (тот же, что у узла сброса):
скрипт играет роль пилота и истинную позу не читает.

Отчёт (--out, YAML): время сброса по эпизодам (мин / медиана / макс), длительности фаз,
отказы арма, ЗНАКИ КАНАЛОВ по истинной позе из записей, снос за взлёт.

    worm_episodes.py --episodes 10 --seconds 20 --spawn 0,0,0 --out docs/worm/stand_loop.yaml
Стенд должен быть поднят: help_scripts/launch.sh --worm (или worm_loop.sh — всё одной командой).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
import threading
import time
from pathlib import Path

import yaml

SIM = Path(__file__).resolve().parents[1]

# (длительность с, roll°, pitch°, yaw_rate рад/с, добавка тяги, метка)
SCRIPT = [
    (2.0, 0, 0, 0.0, 0.0, "hover"),
    (1.0, +1, 0, 0.0, 0.0, "roll+"), (1.0, -1, 0, 0.0, 0.0, "roll-"), (1.0, 0, 0, 0.0, 0.0, "hover"),
    (1.0, -1, 0, 0.0, 0.0, "roll-"), (1.0, +1, 0, 0.0, 0.0, "roll+"), (1.0, 0, 0, 0.0, 0.0, "hover"),
    (1.0, 0, +1, 0.0, 0.0, "pitch+"), (1.0, 0, -1, 0.0, 0.0, "pitch-"), (1.0, 0, 0, 0.0, 0.0, "hover"),
    (1.0, 0, -1, 0.0, 0.0, "pitch-"), (1.0, 0, +1, 0.0, 0.0, "pitch+"), (1.0, 0, 0, 0.0, 0.0, "hover"),
    (1.5, 0, 0, +0.5, 0.0, "yaw+"), (1.5, 0, 0, -0.5, 0.0, "yaw-"), (0.5, 0, 0, 0.0, 0.0, "hover"),
    (0.5, 0, 0, 0.0, +0.05, "thrust+"), (0.5, 0, 0, 0.0, -0.05, "thrust-"),
    (1.5, 0, 0, 0.0, 0.0, "hover"),
]


def script_at(t: float, tilt: float) -> tuple[float, float, float, float, str]:
    """Команда скрипта в момент t: (roll, pitch, yaw_rate, добавка тяги, метка)."""
    acc = 0.0
    for dur, r, p, w, dth, tag in SCRIPT:
        acc += dur
        if t < acc:
            return r * tilt, p * tilt, w, dth, tag
    return 0.0, 0.0, 0.0, 0.0, "hover"


def script_len() -> float:
    return sum(s[0] for s in SCRIPT)


SEG_DEFAULTS = {"t": 1.0, "roll": 0.0, "pitch": 0.0, "yaw_rate": 0.0, "dthrust": 0.0,
                "thrust": None, "hold": True, "alt": None, "tag": "", "external": False, "land": False,
                "at": None}


def load_plan(path: Path) -> list[dict]:
    """План замеров (--plan, YAML): список эпизодов, у каждого своя поза сброса и свои отрезки.

        episodes:
          - name: pitch3
            spawn: [-7, 0, 0]            # x, y, курс (рад)
            hold_alt: 1.0                # высота, которую держит контур по нижнему дальномеру
            tof_guard_m: 1.0             # кольцо ToF ближе — скрипт эпизода прекращается (0 — выкл)
            segments:
              - {t: 2, tag: hover}
              - {t: 6, pitch: 3, tag: pitch3}          # roll/pitch в ГРАДУСАХ, yaw_rate рад/с
              - {t: 1, dthrust: 0.05, hold: false}      # hold: false — контур высоты выключен,
              - {t: 0.3, thrust: 0.8, hold: false}      #   тяга = замороженная + dthrust, либо thrust
              - {t: 6, alt: 0.3}                        # новая высота контура (спуск 0.3 м/с, подъём 0.5)
    assist: true у эпизода — помощь замерам: на отрезках БЕЗ своей команды наклона скрипт добавляет
    наклон удержания точки по ИСТИНЕ от узла сброса (/worm/measure_assist_cmd). Без неё дрон без
    GPS уплывает ~0.1 м/с² и за 10 с уходит в стену. В отчёте эпизод помечается assist: true.
    at: [x, y] у отрезка (только с assist) — перенести точку удержания: дрон ведётся к ней по истине.
    from_ground: true у эпизода — сброс «с пола» (/worm/episode_reset_ground): узел сброса только
    армит, взлетает скрипт своей тягой (контур высоты начинает от пола).
    external: true у отрезка — управляет ВНЕШНИЙ пилот (свой процесс, пишет в /worm/cmd_attitude):
    скрипт своих команд не подаёт. Пока внешний пилот молчит (ни одной ненулевой команды), скрипт
    держит тягу 0 — иначе узел команд по таймауту подаст тягу висения стоящему на полу дрону.
    Если внешний пилот замолчал дольше 0.3 с, а дрон у пола — снова тяга 0 (в воздухе действует
    таймаут узла команд: наклон 0, тяга висения).
    land: true у отрезка — КОМАНДА ПОСАДКИ (серия P, TASK-213): скрипт шлёт /worm/land_cmd true, читает цель
    /worm/land_target (ex, ey, epsi, valid — то же, что получит пилот) и добавляет к командам отрезка наклон и
    рыскание проверочного выравнивания (drone_sim.land_target.LandAlign). Точка посадки — поза в момент
    «готов». Типовая посадка «домой»: отлететь наклоном → {t: 10, land: true} → {t: 6, land: true, alt: 0.0}
    → {t: 2, land: true, thrust: 0, hold: false}. Итог — meta.json эпизода, раздел landing.
    Пропущенные поля отрезка — нули, hold: true."""
    doc = yaml.safe_load(Path(path).read_text())
    out = []
    for i, e in enumerate(doc["episodes"]):
        segs = []
        for sg in e["segments"]:
            unknown = set(sg) - set(SEG_DEFAULTS)
            if unknown:
                raise ValueError(f"план, эпизод {i} ({e.get('name')}): неизвестные поля отрезка {sorted(unknown)}")
            segs.append({**SEG_DEFAULTS, **sg})
        spawn = [float(v) for v in e.get("spawn", [0, 0, 0])]
        if len(spawn) != 3:
            raise ValueError(f"план, эпизод {i}: spawn — три числа [x, y, курс]")
        out.append({"name": str(e.get("name", f"ep{i}")), "spawn": spawn,
                    "hold_alt": float(e.get("hold_alt", 1.0)),
                    "tof_guard_m": float(e.get("tof_guard_m", 0.0)),
                    "from_ground": bool(e.get("from_ground", False)),
                    "assist": bool(e.get("assist", False)), "segments": segs})
    return out


def plan_segment(t: float, segments: list[dict]) -> dict | None:
    """Отрезок плана в момент t (с начала скрипта эпизода); None — план кончился."""
    acc = 0.0
    for sg in segments:
        acc += float(sg["t"])
        if t < acc:
            return sg
    return None


def plan_thrust(sg: dict, hold_thrust: float, frozen: float) -> float:
    """Тяга отрезка: контур высоты + добавка (hold) | замороженная + добавка | заданная прямо."""
    if sg["thrust"] is not None:
        return float(sg["thrust"])
    return (hold_thrust if sg["hold"] else frozen) + float(sg["dthrust"])


def external_cmd(data) -> bool:
    """Команда в /worm/cmd_attitude подана внешним пилотом, а не заглушкой скрипта (четыре нуля)."""
    return len(data) >= 4 and any(abs(float(v)) > 1e-9 for v in data[:4])


def external_hold_zero(seen: bool, silent_s: float, height: float | None,
                       floor_height_m: float = 0.35, timeout_s: float = 0.3) -> bool:
    """Подавать ли на отрезке внешнего пилота свою нулевую тягу: да, пока он не начал; да, если
    замолчал дольше timeout_s и дрон у пола (нижний дальномер ≤ floor_height_m — та же высота, что
    у защиты пола; стоящий дрон показывает 0.19–0.33 м). В воздухе — нет: там действует таймаут
    узла команд (наклон 0, тяга висения), ноль уронил бы дрон."""
    if not seen:
        return True
    if silent_s <= timeout_s:
        return False
    return height is not None and height <= floor_height_m


def load_csv(path: Path) -> dict[str, list[float]]:
    with path.open() as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]} if rows else {}


def channel_signs(rec: dict[str, list[float]], dt: float) -> dict[str, float]:
    """Знаки каналов по ИСТИННОЙ позе записи: что происходит при положительной команде.
    Берётся первый отрезок каждой положительной команды пилота.
      roll+     → изменение скорости ВПРАВО (кадр тела), м/с
      pitch+    → изменение скорости ВПЕРЁД, м/с
      yaw_rate+ → изменение курса (против часовой = +), рад
      thrust+   → изменение вертикальной скорости, м/с"""
    n = len(rec.get("t", []))
    out: dict[str, float] = {}

    def first_run(pred) -> tuple[int, int] | None:
        i = 0
        while i < n:
            if pred(i):
                j = i
                while j + 1 < n and pred(j + 1):
                    j += 1
                if j - i >= int(0.4 / dt):
                    return i, j
                i = j + 1
            else:
                i += 1
        return None

    pilot = lambda i: rec["cmd_src"][i] == 1.0                                    # noqa: E731
    hover = statistics.median([v for v, s in zip(rec["thrust_cmd"], rec["cmd_src"]) if s == 1.0]
                              or [0.0])

    def dv_body(i: int, j: int) -> tuple[float, float]:
        yaw = rec["yaw"][i]
        dvx, dvy = rec["vx_gt"][j] - rec["vx_gt"][i], rec["vy_gt"][j] - rec["vy_gt"][i]
        fwd = dvx * math.cos(yaw) + dvy * math.sin(yaw)
        left = -dvx * math.sin(yaw) + dvy * math.cos(yaw)
        return fwd, -left                                                         # вперёд, вправо

    r = first_run(lambda i: pilot(i) and rec["roll_cmd"][i] > 0.01)
    if r:
        out["roll_plus_dv_right_mps"] = dv_body(*r)[1]
    r = first_run(lambda i: pilot(i) and rec["pitch_cmd"][i] > 0.01)
    if r:
        out["pitch_plus_dv_forward_mps"] = dv_body(*r)[0]
    r = first_run(lambda i: pilot(i) and rec["yaw_rate_cmd"][i] > 0.05)
    if r:
        d = rec["yaw"][r[1]] - rec["yaw"][r[0]]
        out["yaw_rate_plus_dyaw_rad"] = (d + math.pi) % (2 * math.pi) - math.pi
    r = first_run(lambda i: pilot(i) and rec["thrust_cmd"][i] > hover + 0.03
                  and abs(rec["roll_cmd"][i]) < 0.005 and abs(rec["pitch_cmd"][i]) < 0.005)
    if r:
        out["thrust_plus_dvz_mps"] = rec["vz_gt"][r[1]] - rec["vz_gt"][r[0]]
    return out


def episode_quality(rec: dict[str, list[float]], spawn_xy: tuple[float, float],
                    near_obstacle_m: float = 0.30, spawn_yaw: float = 0.0) -> dict[str, float]:
    """Качество эпизода по ИСТИННОЙ позе записи — то, чего не видно по флагу «готов».
      start_offset_m     где дрон в начале записи относительно точки сброса (снос за взлёт)
      entry_speed_mps    горизонтальная скорость в начале записи
      travel_m           смещение за эпизод (начало → конец)
      tilt_est_err_deg   средняя |истинный наклон − оценка автопилота| (крен и тангаж)
      tilt_max_deg       наибольший истинный наклон
      tof_min_m          наименьшая дальность по кольцу ToF
      near_obstacle      1.0, если tof_min_m < near_obstacle_m (стена или предмет рядом — знаки и паритет
                         по ней недостоверны)"""
    n = len(rec.get("t", []))
    if not n:
        return {}
    mean = lambda v: sum(v) / len(v)                                             # noqa: E731
    er = abs(mean([a - b for a, b in zip(rec["roll_gt"], rec["roll_imu"])]))
    ep = abs(mean([a - b for a, b in zip(rec["pitch_gt"], rec["pitch_imu"])]))
    tof = [v for k in rec if k.startswith("tof") and k[3:].isdigit() for v in rec[k] if math.isfinite(v)]
    tof_min = min(tof) if tof else float("nan")
    return {
        "start_offset_m": round(math.hypot(rec["x"][0] - spawn_xy[0], rec["y"][0] - spawn_xy[1]), 2),
        "entry_speed_mps": round(math.hypot(rec["vx_gt"][0], rec["vy_gt"][0]), 2),
        **({"start_yaw_err_deg": round(abs(math.degrees(
            (rec["yaw"][0] - spawn_yaw + math.pi) % (2 * math.pi) - math.pi)), 1)}
           if "yaw" in rec else {}),
        "travel_m": round(math.hypot(rec["x"][-1] - rec["x"][0], rec["y"][-1] - rec["y"][0]), 2),
        "tilt_est_err_deg": round(math.degrees(max(er, ep)), 2),
        "tilt_max_deg": round(math.degrees(max(max(abs(v) for v in rec["roll_gt"]),
                                               max(abs(v) for v in rec["pitch_gt"]))), 1),
        "tof_min_m": round(tof_min, 2),
        "near_obstacle": 1.0 if tof_min < near_obstacle_m else 0.0,
    }


def stat3(vals: list[float]) -> dict:
    if not vals:
        return {"n": 0}
    return {"n": len(vals), "min": round(min(vals), 2), "median": round(statistics.median(vals), 2),
            "max": round(max(vals), 2)}


def first_episode(first: int, total: int) -> int:
    """Номер первого эпизода серии: 1…total; вне диапазона — ошибка, а не тихий пустой прогон."""
    if not 1 <= first <= total:
        raise SystemExit(f"--first {first}: в серии эпизоды 1…{total}")
    return first


def series_exit_code(ready: int, run: int, total: int, first: int, stopped_at: int | None) -> int:
    """0 — все эпизоды от first до конца готовы; 4 — остановка на «не готов» (--stop-on-fail);
    1 — серия пройдена, но часть эпизодов не готова."""
    if stopped_at is not None:
        return 4
    return 0 if ready == run == total - first + 1 else 1


def series_layers(rec_dir: Path, files: list[Path]) -> str:
    """Светофор слоёв по эпизодам серии: строка в отчёт, итог — в layers.verdict их meta.json.
    Сбой проверки не валит отчёт серии — вместо строки текст ошибки."""
    import importlib.util
    try:
        spec = importlib.util.spec_from_file_location("layer_check", Path(__file__).with_name("layer_check.py"))
        lc = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(lc)
        cfg_path = lc.SIM / "config" / "layers.yaml"
        cfg = yaml.safe_load(cfg_path.read_text())
        root = lc.DEBUG_ROOT
        rows, series = lc.check_record(rec_dir, cfg, lc.read_history(root / "history.csv"), files=files)
        if not rows:
            return "нет данных: записи без строк"
        summ, cond = lc.summary(rows), lc.conditions(rec_dir)
        line = lc.layers_line(lc.layers_verdict(rows))
        text = lc.render(summ, cond, rec_dir, rows) + "\nСлои серии: " + line + "\n"
        out = lc.save_run(root, rec_dir, cfg_path, rows, series, summ, cond, text)
        lc.write_meta(rec_dir, rows, out.name)
        return f"{line} (прогон {out})"
    except Exception as e:  # noqa: BLE001 — отчёт серии важнее светофора
        return f"ошибка проверки слоёв: {type(e).__name__}: {e}"


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--episodes", type=int, default=10)
    ap.add_argument("--seconds", type=float, default=script_len(), help="длительность скрипта, с sim")
    ap.add_argument("--spawn", default="0,0,0", help="x,y,yaw[рад] — поза сброса")
    ap.add_argument("--tilt-deg", type=float, default=3.0, help="амплитуда наклона в скрипте")
    ap.add_argument("--hold-alt", type=float, default=1.0)
    ap.add_argument("--rate", type=float, default=20.0, help="частота команд пилота, Гц")
    ap.add_argument("--reset-timeout", type=float, default=220.0, help="ждать «готов», с настенных")
    ap.add_argument("--records", default="", help="каталог записей (по умолчанию — самый новый "
                    "в $DRONE_MEDIA_ROOT/sim/worm_records)")
    ap.add_argument("--out", default="", help="файл отчёта YAML")
    ap.add_argument("--no-land", action="store_true")
    ap.add_argument("--first", type=int, default=1, help="номер эпизода, с которого начать (продолжение серии)")
    ap.add_argument("--stop-on-fail", action="store_true",
                    help="сброс ответил «не готов» → закончить, код возврата 4 (worm_loop.sh --restart "
                         "перезапускает стенд и продолжает с этого эпизода)")
    ap.add_argument("--plan", default="", help="план замеров YAML (см. load_plan): свои поза сброса и "
                    "отрезки команд на каждый эпизод; --episodes, --spawn, --seconds не действуют")
    ap.add_argument("--wait-stand", type=float, default=300.0,
                    help="ждать узлы стенда (подписчик /worm/episode_reset и /clock), с настенных")
    a = ap.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import Pose2D
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Range
    from std_msgs.msg import Bool, Empty, Float32MultiArray, String

    sys.path.insert(0, str(SIM / "src" / "drone_sim"))
    from drone_sim.worm_reset_node import HeightHold, height_from_range

    rclpy.init()
    node = Node("worm_episodes")
    st = {"sim": 0.0, "ready": None, "phases": [], "rejects": [], "h": None, "h_t": None,
          "h_min": 0.2}
    lock = threading.Lock()

    def on_clock(m):
        st["sim"] = m.clock.sec + m.clock.nanosec * 1e-9

    def on_ready(m):
        st["ready"] = bool(m.data)

    def on_phase(m):
        with lock:
            st["phases"].append((st["sim"], m.data))

    def on_reject(m):
        with lock:
            st["rejects"].append((st["sim"], m.data))

    def on_height(m):
        st["h"] = height_from_range(float(m.range), float(m.min_range))
        st["h_t"] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        st["h_min"] = float(m.min_range)

    from rclpy.qos import QoSProfile, ReliabilityPolicy
    node.create_subscription(Clock, "/clock", on_clock,
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(Bool, "/worm/episode_ready", on_ready, 10)
    node.create_subscription(String, "/worm/reset_phase", on_phase, 20)
    node.create_subscription(String, "/worm/arm_reject", on_reject, 20)
    st["retries"] = []
    node.create_subscription(String, "/worm/reset_retry",
                             lambda m: st["retries"].append(m.data), 20)
    node.create_subscription(Range, "/worm/height", on_height, 10)
    reset_pub = node.create_publisher(Pose2D, "/worm/episode_reset", 10)
    assist_pub = node.create_publisher(Bool, "/worm/measure_assist", 10)
    assist_at_pub = node.create_publisher(Pose2D, "/worm/measure_assist_at", 10)
    st["assist"], st["assist_wall"] = (0.0, 0.0), 0.0

    def on_assist(m):
        st["assist"], st["assist_wall"] = (float(m.data[0]), float(m.data[1])), time.monotonic()

    node.create_subscription(Float32MultiArray, "/worm/measure_assist_cmd", on_assist, 10)
    reset_ground_pub = node.create_publisher(Pose2D, "/worm/episode_reset_ground", 10)
    cmd_pub = node.create_publisher(Float32MultiArray, "/worm/cmd_attitude", 10)
    st["ext_wall"], st["ext_n"] = 0.0, 0

    def on_cmd(m):                                  # чужая команда = не наша нулевая заглушка
        if external_cmd(m.data):
            st["ext_wall"], st["ext_n"] = time.monotonic(), st["ext_n"] + 1

    node.create_subscription(Float32MultiArray, "/worm/cmd_attitude", on_cmd, 10)
    # цель посадки (серия P): команда посадки и то, что по ней выдаёт узел цели
    from drone_sim.land_target import LandAlign
    land_pub = node.create_publisher(Bool, "/worm/land_cmd", 10)
    st["lt"] = (0.0, 0.0, 0.0, 0.0)
    node.create_subscription(Float32MultiArray, "/worm/land_target",
                             lambda m: st.__setitem__("lt", tuple(float(v) for v in m.data[:4])), 10)
    align = LandAlign()
    stop_pub = node.create_publisher(Empty, "/worm/record_stop", 10)
    ep_stop_pub = node.create_publisher(Empty, "/worm/episode_stop", 10)
    def spin() -> None:
        try:
            rclpy.spin(node)
        except Exception:  # noqa: BLE001 — остановка контекста при выходе
            pass

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    def finish() -> None:
        # без join поток spin иногда рушил интерпретатор на выходе (exit 134 при готовом отчёте)
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=3.0)

    x, y, yaw = (float(v) for v in a.spawn.split(","))
    tilt = math.radians(a.tilt_deg)
    plan = load_plan(Path(a.plan)) if a.plan else None
    if plan:
        a.episodes = len(plan)
    from sensor_msgs.msg import LaserScan
    st["tof_min"] = float("inf")

    def on_tof(m):
        vals = [v for v in m.ranges if math.isfinite(v) and v > 0.0]
        st["tof_min"] = min(vals) if vals else float("inf")

    node.create_subscription(LaserScan, "/worm/tof", on_tof, 10)
    end = time.monotonic() + a.wait_stand
    # подписчиков двое (узел сброса и рекордер): ждать ОБОИХ, иначе сброс уходит одному рекордеру
    # и серия висит (поймано 2026-12-28 при запуске на уже поднятом стенде)
    while (reset_pub.get_subscription_count() < 2 or st["sim"] == 0.0) and time.monotonic() < end:
        time.sleep(0.2)
    time.sleep(0.5)
    if reset_pub.get_subscription_count() == 0:
        print(f"worm_episodes: за {a.wait_stand:.0f} с нет подписчика /worm/episode_reset "
              f"(/clock={st['sim']:.1f}) — стенд --worm не поднят или другой ROS_AUTOMATIC_DISCOVERY_RANGE?",
              flush=True)
        finish()
        return 2

    episodes = []
    hh = None                                       # ни один эпизод мог не выйти на «готов»
    spawns = []
    stopped_at = None
    for ep in range(first_episode(a.first, a.episodes), a.episodes + 1):
        item = plan[ep - 1] if plan else None
        if item:
            x, y, yaw = item["spawn"]
        spawns.append((x, y, yaw))
        with lock:
            st["phases"].clear()
            st["rejects"].clear()
        st["ready"] = None
        t_sim0, t_wall0 = st["sim"], time.monotonic()
        rpub = reset_ground_pub if item and item["from_ground"] else reset_pub
        assist_pub.publish(Bool(data=bool(item and item["assist"])))
        rpub.publish(Pose2D(x=x, y=y, theta=yaw))
        while st["ready"] is None and time.monotonic() - t_wall0 < a.reset_timeout:
            time.sleep(0.02)
            if not st["phases"] and time.monotonic() - t_wall0 > 5.0 and "resent" not in st:
                st["resent"] = True                 # узел сброса не откликнулся фазой — повтор, один раз
                print("   узел сброса молчит 5 с — повторяю сброс", flush=True)
                rpub.publish(Pose2D(x=x, y=y, theta=yaw))
        st.pop("resent", None)
        with lock:
            phases, rejects = list(st["phases"]), list(st["rejects"])
        info = {"episode": ep, **({"name": item["name"], "assist": item["assist"]} if item else {}), "ready": bool(st["ready"]),
                "reset_sim_s": round(st["sim"] - t_sim0, 2),
                "reset_wall_s": round(time.monotonic() - t_wall0, 2),
                "phases_s": {phases[i][1]: round(phases[i + 1][0] - phases[i][0], 2)
                             for i in range(len(phases) - 1)},
                "arm_rejects": sorted({r[1] for r in rejects}),
                "reset_retries": list(st["retries"])}
        st["retries"] = []
        episodes.append(info)
        print(f"[эпизод {ep}/{a.episodes}] готов={info['ready']} сброс {info['reset_sim_s']} с sim "
              f"({info['reset_wall_s']} с настенных); отказы арма: {info['arm_rejects'] or 'нет'}; повторов сброса: {len(info['reset_retries'])}",
              flush=True)
        if not st["ready"]:
            if a.stop_on_fail:
                stopped_at = ep
                break
            continue
        # ── скрипт команд: роль пилота ──
        hold_alt = item["hold_alt"] if item else a.hold_alt
        hh = HeightHold(hold_alt, thrust0=0.318, climb_rate=0.5)
        hh.z_ref = a.hold_alt if not item else 1.0   # взлёт узла сброса — на 1 м; дальше плавно к hold_alt
        if item and item["from_ground"]:
            hh.z_ref = None                          # с пола: контур начинает от текущего отсчёта
        t0, last_h_t = st["sim"], None
        thrust = 0.318
        recent: list[float] = []                    # тяга контура за последнюю секунду — для заморозки
        frozen, was_hold = 0.318, True
        seconds = sum(sg["t"] for sg in item["segments"]) if item else a.seconds
        while st["sim"] - t0 < seconds:
            t = st["sim"] - t0
            if st["h"] is not None and st["h_t"] != last_h_t:
                last_h_t = st["h_t"]
                thrust = hh.update(st["h_t"], st["h"])
            if not item:
                r, p, w, dth, _tag = script_at(t, tilt)
                cmd_pub.publish(Float32MultiArray(data=[r, p, w, thrust + dth]))
                time.sleep(1.0 / a.rate)
                continue
            sg = plan_segment(t, item["segments"])
            if sg is None:
                break
            if sg["external"]:
                if "ext_n0" not in info:
                    info["ext_n0"] = st["ext_n"]
                    print("   отрезок внешнего пилота: жду команды в /worm/cmd_attitude, держу тягу 0",
                          flush=True)
                seen = st["ext_n"] > info["ext_n0"]
                if seen and "external_first_cmd_s" not in info:
                    info["external_first_cmd_s"] = round(t, 2)
                    print(f"   внешний пилот подал первую команду на {t:.2f} с", flush=True)
                if external_hold_zero(seen, time.monotonic() - st["ext_wall"], st["h"]):
                    cmd_pub.publish(Float32MultiArray(data=[0.0, 0.0, 0.0, 0.0]))
                time.sleep(1.0 / a.rate)
                continue
            if item["tof_guard_m"] > 0 and st["tof_min"] < item["tof_guard_m"]:
                info["stopped"] = f"ToF {st['tof_min']:.2f} м < {item['tof_guard_m']} м на {t:.2f} с ({sg['tag']})"
                print(f"   стоп скрипта: {info['stopped']}", flush=True)
                break
            if sg["alt"] is not None:                # новая высота контура: спуск 0.3 м/с
                hh.hold_alt = max(float(sg["alt"]), hh.hold_alt - 0.3 / a.rate) \
                    if hh.hold_alt > float(sg["alt"]) else float(sg["alt"])
            if sg["hold"] and sg["thrust"] is None:
                recent = (recent + [thrust])[-int(a.rate):]
            elif was_hold:
                frozen = sum(recent) / len(recent) if recent else thrust
            was_hold = sg["hold"] and sg["thrust"] is None
            ar = ap_ = lw = 0.0
            land_pub.publish(Bool(data=bool(sg["land"])))
            if sg["land"]:
                ar, ap_, lw = align.update(st["sim"], st["lt"])
                if "land_first_valid_s" not in info and st["lt"][3] > 0.5:
                    info["land_first_valid_s"] = round(t, 2)
            else:
                align.reset()
            if item["assist"] and sg["at"] is not None:       # точка удержания помощи переносится
                assist_at_pub.publish(Pose2D(x=float(sg["at"][0]), y=float(sg["at"][1])))
            if (item["assist"] and not sg["roll"] and not sg["pitch"]
                    and time.monotonic() - st["assist_wall"] < 0.5):
                ar, ap_ = st["assist"]
            cmd_pub.publish(Float32MultiArray(data=[
                math.radians(sg["roll"]) + ar, math.radians(sg["pitch"]) + ap_, float(sg["yaw_rate"]) + lw,
                plan_thrust(sg, thrust, frozen)]))
            time.sleep(1.0 / a.rate)

    # ── посадка: плавное снижение по дальномеру, затем выключение моторов узлом сброса нет —
    #    тяга в ноль у пола; запись закрывается ──
    land_pub.publish(Bool(data=False))
    stop_pub.publish(Empty())
    if hh is not None and not a.no_land:
        print("посадка …", flush=True)
        t_end = time.monotonic() + 25
        z_ref, last_h_t, thrust = a.hold_alt, None, 0.318
        while time.monotonic() < t_end:
            z_ref = max(0.0, z_ref - 0.3 / a.rate)
            hh.hold_alt = hh.z_ref = z_ref
            if st["h"] is not None and st["h_t"] != last_h_t:
                last_h_t = st["h_t"]
                thrust = hh.update(st["h_t"], st["h"])
            cmd_pub.publish(Float32MultiArray(data=[0.0, 0.0, 0.0, thrust]))
            if st["h"] is not None and st["h"] <= st["h_min"] + 0.03 and z_ref <= 0.05:
                break
            time.sleep(1.0 / a.rate)
        for _ in range(int(2 * a.rate)):
            cmd_pub.publish(Float32MultiArray(data=[0.0, 0.0, 0.0, 0.0]))
            time.sleep(1.0 / a.rate)

    ep_stop_pub.publish(Empty())                    # ворота закрыть, моторы выключить
    # ── отчёт ──
    import os
    rec_dir = Path(a.records) if a.records else None
    if rec_dir is None:
        root = Path(os.environ.get("DRONE_MEDIA_ROOT", "/data/drone_media")) / "sim" / "worm_records"
        runs = sorted((d for d in root.glob("*") if d.is_dir()), key=lambda d: d.stat().st_mtime)
        rec_dir = runs[-1] if runs else None
    time.sleep(1.0)
    signs, drift, rows, quality = [], [], [], []
    if rec_dir:
        ready_spawns = [sp for sp, e in zip(spawns, episodes) if e["ready"]]
        files = sorted(p for p in rec_dir.glob("ep_*.csv") if "." not in p.stem)[-len(ready_spawns):] if ready_spawns else []
        for f, (x, y, yaw) in zip(files, ready_spawns):
            rec = load_csv(f)
            if not rec:
                continue
            rows.append(len(rec["t"]))
            meta = json.loads(f.with_suffix("").with_suffix(".meta.json").read_text())
            signs.append(channel_signs(rec, float(meta["control_dt"])))
            drift.append(math.hypot(rec["x"][0] - x, rec["y"][0] - y))
            quality.append({"record": f.name, **episode_quality(rec, (x, y), spawn_yaw=yaw)})
    layers = series_layers(rec_dir, files) if rec_dir and rows else None
    ok = [e for e in episodes if e["ready"]]
    keys = sorted({k for s in signs for k in s})
    report = {
        "what": "серия эпизодов стенда worm без GPS: сброс → взлёт → скрипт команд → запись",
        "when": time.strftime("%F %T"),
        "spawn": {"x": x, "y": y, "yaw": yaw} if not plan else "по плану (у каждого эпизода своя)",
        "plan": a.plan or None,
        "episodes_requested": a.episodes, "episodes_ready": len(ok),
        "first_episode": a.first, "episodes_run": len(episodes), "stopped_at_episode": stopped_at,
        "script_seconds": a.seconds, "tilt_deg": a.tilt_deg,
        "reset_time_sim_s": stat3([e["reset_sim_s"] for e in ok]),
        "reset_time_wall_s": stat3([e["reset_wall_s"] for e in ok]),
        "arm_rejected_in_episodes": sum(1 for e in episodes if e["arm_rejects"]),
        "reset_retries_total": sum(len(e.get("reset_retries", [])) for e in episodes),
        "reset_retried_in_episodes": sum(1 for e in episodes if e.get("reset_retries")),
        "takeoff_drift_m": stat3(drift),
        "records_dir": str(rec_dir) if rec_dir else None, "record_rows": rows,
        "channel_signs": {k: stat3([s[k] for s in signs if k in s]) for k in keys},
        "entry_speed_mps": stat3([q["entry_speed_mps"] for q in quality]),
        "tilt_est_err_deg": stat3([q["tilt_est_err_deg"] for q in quality]),
        "start_yaw_err_deg": stat3([q["start_yaw_err_deg"] for q in quality
                                    if "start_yaw_err_deg" in q]),
        "records_near_obstacle": int(sum(q["near_obstacle"] for q in quality)),
        # «светофор» слоёв по эпизодам серии (layer_check.py, TASK-184): строка итога + meta.json
        "layers": layers,
        "quality": quality,
        "episodes": episodes}
    text = yaml.safe_dump(report, allow_unicode=True, sort_keys=False)
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(text)
    print(text)
    finish()
    return series_exit_code(len(ok), len(episodes), a.episodes, a.first, stopped_at)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
