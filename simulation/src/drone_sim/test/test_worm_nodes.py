"""Тесты узлов профиля worm без GPS (WORM1 B2-1): команды наклона, контур высоты сброса,
строка рекордера, состав профиля запуска (путь команды — остаток TASK-128)."""
from __future__ import annotations

import pytest
import csv
import importlib.util
import io
import math
import sys
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

from drone_sim import worm_cmd_node as cn
from drone_sim import worm_recorder_node as rn
from drone_sim import worm_reset_node as rs

SIM = Path(__file__).resolve().parents[3]
LAUNCH = SIM / "src" / "drone_sim" / "launch" / "krot_bridges.launch.py"
WORM_ENV = Path("/data/git/worm-env")


# ── worm_cmd_node ──
def test_type_mask_is_one_the_autopilot_accepts() -> None:
    # стенд 2026-12-28: маска 3 (игнор только крена и тангажа) — ArduCopter молча отбрасывал
    # команду, дрон армился и стоял на полу
    AT = cn.AttitudeTarget
    assert cn.autopilot_accepts(cn.TYPE_MASK)
    assert not cn.autopilot_accepts(AT.IGNORE_ROLL_RATE | AT.IGNORE_PITCH_RATE)
    assert cn.autopilot_accepts(AT.IGNORE_ROLL_RATE | AT.IGNORE_PITCH_RATE | AT.IGNORE_YAW_RATE)
    assert not cn.autopilot_accepts(AT.IGNORE_THRUST)
    assert not cn.TYPE_MASK & AT.IGNORE_ATTITUDE


def test_arm_reject_is_not_confused_with_successful_arming() -> None:
    assert rs.is_arm_reject("Arm: Accels inconsistent")
    assert rs.is_arm_reject("PreArm: Rangefinder 1: No Data")
    assert not rs.is_arm_reject("Arming motors")
    assert not rs.is_arm_reject("Disarming motors")


def test_mavros_namespace_follows_installed_version() -> None:
    # MAVROS 2.16 сам добавляет имя узла: с remap __ns получалось /mavros/mavros/state
    sh = (SIM / "help_scripts" / "launch.sh").read_text()
    assert "dpkg --compare-versions" in sh and "ge 2.16" in sh
    assert "mavros_node --ros-args $mavros_ns" in sh
    assert "мосты НЕ запускаю" in sh          # нет /mavros/state → ошибка, а не тихое ожидание


def test_worm_loop_joins_stand_discovery_range() -> None:
    sh = (SIM / "help_scripts" / "worm_loop.sh").read_text()
    assert "ROS_AUTOMATIC_DISCOVERY_RANGE" in sh and "LOCALHOST" in sh


def test_clip_limits_tilt_yaw_rate_and_thrust() -> None:
    t = math.radians(15)
    assert cn.clip_cmd([1.0, -1.0, 9.0, 2.0], t, 1.5, 0.0, 0.8) == (t, -t, 1.5, 0.8)
    assert cn.clip_cmd([0.05, -0.02, 0.3, 0.4], t, 1.5, 0.0, 0.8) == (0.05, -0.02, 0.3, 0.4)


def test_clip_turns_nan_into_safe_command() -> None:
    assert cn.clip_cmd([float("nan"), 0.0, 0.0, 0.5], 0.26, 1.5, 0.0, 0.8) == (0.0, 0.0, 0.0, 0.0)


def test_quaternion_roundtrip_and_signs() -> None:
    """+roll — вращение вокруг оси вперёд (правый борт вниз), +pitch — вокруг оси влево (нос вниз)."""
    w, x, y, z = cn.quat_from_euler(0.1, 0.0, 0.0)
    assert x > 0 and abs(y) < 1e-12 and abs(z) < 1e-12
    w, x, y, z = cn.quat_from_euler(0.0, 0.1, 0.0)
    assert y > 0 and abs(x) < 1e-12
    q = cn.quat_from_euler(0.05, -0.08, 1.2)
    assert abs(cn.yaw_from_quat(*q) - 1.2) < 1e-9
    r, p, yw = rn.euler_from_quat(*q)
    assert abs(r - 0.05) < 1e-9 and abs(p + 0.08) < 1e-9 and abs(yw - 1.2) < 1e-9


def test_source_selection() -> None:
    sel = cn.select_source
    assert sel(10.0, False, 9.99, 9.99, False, 0.3) == 0                    # ворота закрыты
    assert sel(10.0, True, None, 9.9, False, 0.3) == cn.SRC_SYS             # взлёт узлом сброса
    assert sel(10.0, True, 9.9, 9.9, True, 0.3) == cn.SRC_PILOT             # пилот главнее
    assert sel(10.0, True, 9.0, 9.9, True, 0.3) == cn.SRC_TIMEOUT           # пилот замолчал
    assert sel(10.0, True, None, 9.0, False, 0.3) == cn.SRC_TIMEOUT         # никого нет


# ── контур высоты сброса ──
def test_height_from_range_conventions() -> None:
    assert rs.height_from_range(float("-inf"), 0.2) == 0.2
    assert rs.height_from_range(float("inf"), 0.2) is None
    assert rs.height_from_range(float("nan"), 0.2) is None
    assert rs.height_from_range(0.9, 0.2) == 0.9


def test_height_hold_climbs_and_settles_on_measured_stand_numbers() -> None:
    """Контур на модели «тяга → ускорение» с числами паспорта стенда (0.343; 30.6 м/с² на ед.)."""
    hover, gain, dt = 0.343, 30.6, 1.0 / 30.0
    hh = rs.HeightHold(1.0, thrust0=0.30)
    z, vz, th_act, t = 0.22, 0.0, 0.0, 0.0
    for _ in range(int(12.0 / dt)):
        th = hh.update(t, z)
        for _ in range(10):                                   # физика 300 Гц, тяга с τ 0.05 с
            th_act += (dt / 10) / 0.05 * (th - th_act)
            az = gain * (th_act - hover)
            vz += az * dt / 10
            z += vz * dt / 10
            if z < 0.22:
                z, vz = 0.22, max(0.0, vz)
        t += dt
    assert abs(z - 1.0) < 0.05 and abs(vz) < 0.05
    assert hh.settled(0.08, 0.10)
    assert abs(hh.th_i - hover) < 0.02                        # интегратор нашёл тягу висения


# ── рекордер ──
def test_record_row_matches_worm_env_reader() -> None:
    row = rn.make_row(0.05, (0.01, 0.02, 0.3, 0.35, 1.0), (1.0, 2.0, 0.9, 0.5, 0.0, 0.0),
                      (0.1, 0.0, 0.0), [0.5, 1.2, 1.2, 1.2, 1.2, 0.7], 0.01, 0.93,
                      (0.0, 0.0, 0.0, 0.0, 0.3, 0.0, 0.0, 9.8))
    assert len(row) == len(rn.FIELDS)
    rec = dict(zip(rn.FIELDS, row))
    assert float(rec["thrust_cmd"]) == 0.35 and float(rec["yaw"]) == 0.5
    assert float(rec["tof5"]) == 0.7 and float(rec["cmd_src"]) == 1.0
    assert float(rec["height"]) == 0.93 and float(rec["gyro_z"]) == 0.3


def test_record_has_every_column_of_worm_record_v0() -> None:
    assert rn.FIELDS[:len(rn.BASE_FIELDS)] == rn.BASE_FIELDS
    parity = WORM_ENV / "worm_env" / "parity.py"
    if not parity.is_file():
        return
    text = parity.read_text()
    for name in rn.HEAD_FIELDS:
        assert f'"{name}"' in text, name                      # формат читателя не разошёлся
    # лучи читатель берёт по именам tof0…tofN-1, сколько есть в записи (v0 — шесть, v1 — по раскладке)
    assert '"tof0"' in text and 'f"tof{' in text


def test_record_row_without_data_is_nan_not_crash() -> None:
    buf = io.StringIO()
    csv.writer(buf).writerow(rn.make_row(0.0, None, None, (float("nan"),) * 3, None,
                                         float("nan"), float("nan"), None))
    assert buf.getvalue().count("nan") >= 20


# ── путь команды в профиле worm (остаток TASK-128, цель R2) ──
def _launch():
    spec = importlib.util.spec_from_file_location("krot_bridges_launch_w", LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.generate_launch_description()


def _running(worm: str) -> set[str]:
    ld = _launch()
    ctx = LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            e.execute(ctx)
    ctx.launch_configurations["worm"] = worm
    return {e._Node__node_name for e in ld.entities
            if isinstance(e, Node) and (e.condition is None or e.condition.evaluate(ctx))}


V5_VELOCITY_NODES = {"vel_setpoint_mux", "yaw_slave_node", "reset_node", "flight_recorder",
                     "wall_gt_node"}
WORM_NODES = {"worm_cmd_node", "worm_reset_node", "worm_recorder_node", "tof_worm_node",
              "height_worm_node"}


def test_worm_profile_runs_no_v5_velocity_nodes() -> None:
    on = _running("true")
    assert not (on & V5_VELOCITY_NODES), on & V5_VELOCITY_NODES
    assert WORM_NODES <= on


def test_v5_profile_is_unchanged_and_has_no_worm_command_nodes() -> None:
    on = _running("false")
    assert V5_VELOCITY_NODES <= on
    assert not (on & WORM_NODES)


def test_only_cmd_node_publishes_setpoints_to_autopilot_in_worm_profile() -> None:
    """Из узлов профиля worm команды автопилоту (/mavros/setpoint_*) шлёт только worm_cmd_node."""
    src = SIM / "src" / "drone_sim" / "drone_sim"
    files = {"worm_cmd_node": "worm_cmd_node.py", "worm_reset_node": "worm_reset_node.py",
             "worm_recorder_node": "worm_recorder_node.py", "tof_worm_node": "tof_ring_node.py",
             "height_worm_node": "height_worm_node.py", "collision_node": "collision_node.py"}
    senders = {n for n, f in files.items() if "/mavros/setpoint" in (src / f).read_text()
               .split('"""', 2)[2]}
    assert senders == {"worm_cmd_node"}, senders


def test_recorder_does_not_publish_truth() -> None:
    """Истинная поза — только в файл: у рекордера нет ни одного издателя (цель R3)."""
    text = (SIM / "src" / "drone_sim" / "drone_sim" / "worm_recorder_node.py").read_text()
    assert "create_publisher" not in text


# ── строгая проверка R1 для экзамена ──
sys.path.insert(0, str(SIM / "help_scripts"))
_spec = importlib.util.spec_from_file_location("goal_check_sim_w", SIM / "help_scripts" / "goal_check_sim.py")
gc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gc)


def _rec(start=1000, taken=1040, sp="worm", dp="worm"):
    return {"stand_start": {"started_epoch": start, "started": "s", "profile": sp},
            "ap_params_dump": {"taken_epoch": taken, "taken": "t", "profile": dp}}


def test_exam_passes_when_dump_belongs_to_this_stand_launch() -> None:
    assert gc.check_exam(_rec(), {"taken_epoch": 1040}) == []


def test_exam_fails_on_dump_older_than_stand_start() -> None:
    bad = gc.check_exam(_rec(start=2000, taken=1040), {"taken_epoch": 1040})
    assert len(bad) == 1 and "РАНЬШЕ старта стенда" in bad[0]


def test_exam_fails_on_gps_profile_and_on_replaced_dump() -> None:
    assert any("профиле «gps»" in b for b in gc.check_exam(_rec(sp="gps"), {"taken_epoch": 1040}))
    assert any("перезапускали" in b for b in gc.check_exam(_rec(), {"taken_epoch": 5000}))


def test_exam_fails_without_stand_start_in_record() -> None:
    assert gc.check_exam({"ap_params_dump": {"taken_epoch": 1}}, {"taken_epoch": 1})


# ── удержание места и курса при сбросе (TASK-154) ──
def test_place_hold_signs_match_command_channels() -> None:
    # знаки каналов проверены полётом 2026-12-28: +roll → вправо, +pitch → вперёд, +yaw_rate → CCW
    ph = rs.PlaceHold(1.0, 0.0, 0.0, ki=0.0)
    roll, pitch, _ = ph.update(0.05, 0.0, 0.0, 0.0, 0.0, 0.0)       # цель впереди
    assert pitch > 0 and abs(roll) < 1e-9
    ph = rs.PlaceHold(0.0, 1.0, 0.0, ki=0.0)
    roll, pitch, _ = ph.update(0.05, 0.0, 0.0, 0.0, 0.0, 0.0)       # цель слева
    assert roll < 0 and abs(pitch) < 1e-9
    ph = rs.PlaceHold(1.0, 0.0, 0.0, ki=0.0)
    roll, pitch, w = ph.update(0.05, 0.0, 0.0, math.pi / 2, 0.0, 0.0)   # нос на +Y: цель справа
    assert roll > 0 and abs(pitch) < 1e-9 and w < 0                  # и довернуть по часовой
    ph = rs.PlaceHold(0.0, 0.0, 0.0, ki=0.0)
    roll, pitch, _ = ph.update(0.05, 0.0, 0.0, 0.0, 1.0, 0.0)       # летит вперёд → тормозить
    assert pitch < 0


def test_place_hold_limits_tilt_and_yaw_rate() -> None:
    ph = rs.PlaceHold(50.0, -50.0, 3.0)
    roll, pitch, w = ph.update(0.05, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert abs(roll) <= ph.tilt_max + 1e-9 and abs(pitch) <= ph.tilt_max + 1e-9
    assert abs(w) <= ph.yaw_rate_max + 1e-9


def test_place_hold_brings_drifting_drone_back_despite_tilt_estimate_error() -> None:
    # модель: наклон → ускорение g·угол с запаздыванием 0.25 с; автопилот ошибается в наклоне
    # на 1° (замер стенда: до 0.99°); старт в 1.5 м от точки со скоростью 0.6 м/с, курс 40° мимо
    ph = rs.PlaceHold(0.0, 0.0, 0.0)
    dt, g, bias = 0.02, 9.81, math.radians(1.0)
    x, y, yaw, vx, vy, r_act, p_act = 1.2, -0.9, math.radians(40), 0.5, 0.3, 0.0, 0.0
    for _ in range(int(25 / dt)):
        roll, pitch, w = ph.update(dt, x, y, yaw, vx, vy)
        r_act += dt / 0.25 * (roll + bias - r_act)
        p_act += dt / 0.25 * (pitch - bias - p_act)
        fwd, right = g * p_act, g * r_act
        ax = fwd * math.cos(yaw) + right * math.sin(yaw)
        ay = fwd * math.sin(yaw) - right * math.cos(yaw)
        vx, vy = vx + ax * dt, vy + ay * dt
        x, y, yaw = x + vx * dt, y + vy * dt, yaw + w * dt
    ph.update(dt, x, y, yaw, vx, vy)
    assert ph.settled(0.20, 0.10, math.radians(5.0)), (ph.dist, ph.speed, ph.yaw_err)
    assert ph.dist < 0.05


def test_reset_node_does_not_publish_truth_pose() -> None:
    """Истина читается для удержания места, но наружу уходит только служебная команда."""
    text = (SIM / "src" / "drone_sim" / "drone_sim" / "worm_reset_node.py").read_text()
    pubs = [ln for ln in text.splitlines() if "create_publisher(" in ln]
    assert pubs and all(("Bool" in ln or "String" in ln or "Empty" in ln
                         or "/worm/cmd_attitude_sys" in ln
                         or "/worm/measure_assist_cmd" in ln) for ln in pubs), pubs
    assert "self.assist = False" in text            # помощь замерам выключена, пока не попросили


def test_recorder_takes_stand_files_of_its_own_session(tmp_path) -> None:
    # стенд 2026-12-28: сессия worm, а рекордер читал sim-* — в записи был дамп от 02.12
    import json as _j
    (tmp_path / "sim-ap-params.meta.json").write_text(_j.dumps({"taken_epoch": 1, "profile": "gps"}))
    (tmp_path / "worm-stand-start.json").write_text(
        _j.dumps({"started_epoch": 1000, "profile": "worm", "session": "worm"}))
    (tmp_path / "worm-ap-params.meta.json").write_text(_j.dumps({"taken_epoch": 5, "profile": "gps"}))
    (tmp_path / "worm-ap-params.worm.meta.json").write_text(
        _j.dumps({"taken_epoch": 1040, "profile": "worm"}))
    m = rn.stand_meta(tmp_path, "worm")
    assert m["stand_start"]["session"] == "worm"
    assert m["ap_params_dump"] == {"taken_epoch": 1040, "profile": "worm"}
    assert gc.check_exam(m, {"taken_epoch": 1040}) == []
    assert rn.stand_meta(tmp_path, "nosuch") == {"stand_start": None, "ap_params_dump": None}


def test_stand_passes_its_session_to_worm_nodes() -> None:
    sh = (SIM / "help_scripts" / "launch.sh").read_text()
    assert "export SIM_SESSION='$SESSION'" in sh and "export LOG_DIR='$LOG_DIR'" in sh
    assert "'session': os.environ.get('SIM_SESSION'" in LAUNCH.read_text()


# ── качество эпизода по записи (worm_episodes.py) ──
def _episodes_mod():
    spec = importlib.util.spec_from_file_location("worm_episodes",
                                                  SIM / "help_scripts" / "worm_episodes.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _flight(n: int = 40, **over) -> dict[str, list[float]]:
    base = {k: [0.0] * n for k in ("t", "x", "y", "vx_gt", "vy_gt", "roll_gt", "pitch_gt",
                                   "roll_imu", "pitch_imu")}
    base.update({f"tof{i}": [2.0] * n for i in range(6)})
    base.update(over)
    return base


def test_episode_quality_reports_takeoff_drift_and_entry_speed() -> None:
    we = _episodes_mod()
    q = we.episode_quality(_flight(x=[3.0] * 39 + [7.0], y=[4.0] * 40, vx_gt=[1.2] + [0.0] * 39),
                           (0.0, 0.0))
    assert q["start_offset_m"] == 5.0 and q["entry_speed_mps"] == 1.2 and q["travel_m"] == 4.0
    assert q["near_obstacle"] == 0.0


def test_episode_quality_flags_record_near_obstacle_and_tilt_estimate_error() -> None:
    we = _episodes_mod()
    q = we.episode_quality(_flight(tof2=[2.0] * 20 + [0.18] * 20,
                                roll_gt=[math.radians(1.5)] * 40), (0.0, 0.0))
    assert q["near_obstacle"] == 1.0 and q["tof_min_m"] == 0.18
    assert abs(q["tilt_est_err_deg"] - 1.5) < 0.01
    assert we.episode_quality({}, (0.0, 0.0)) == {}


# ── план замеров (worm_episodes.py --plan, B2-2) ──
def test_measure_plan_fills_defaults_and_rejects_unknown_fields(tmp_path) -> None:
    we = _episodes_mod()
    f = tmp_path / "p.yaml"
    f.write_text("episodes:\n  - name: a\n    spawn: [1, 2, 0.5]\n    segments:\n"
                 "      - {t: 2}\n      - {t: 3, pitch: 5, hold: false, dthrust: 0.05}\n")
    plan = we.load_plan(f)
    assert plan[0]["spawn"] == [1.0, 2.0, 0.5] and plan[0]["hold_alt"] == 1.0
    assert plan[0]["segments"][0]["hold"] is True and plan[0]["segments"][0]["pitch"] == 0.0
    f.write_text("episodes:\n  - segments:\n      - {t: 1, pich: 5}\n")
    with pytest.raises(ValueError):
        we.load_plan(f)


def test_measure_plan_segment_by_time_and_thrust_modes() -> None:
    we = _episodes_mod()
    segs = [{**we.SEG_DEFAULTS, "t": 2.0, "tag": "a"},
            {**we.SEG_DEFAULTS, "t": 1.0, "dthrust": 0.05, "hold": False, "tag": "b"},
            {**we.SEG_DEFAULTS, "t": 0.3, "thrust": 0.8, "hold": False, "tag": "c"}]
    assert we.plan_segment(0.0, segs)["tag"] == "a" and we.plan_segment(2.5, segs)["tag"] == "b"
    assert we.plan_segment(3.1, segs)["tag"] == "c" and we.plan_segment(3.31, segs) is None
    assert we.plan_thrust(segs[0], 0.36, 0.34) == pytest.approx(0.36)      # контур высоты
    assert we.plan_thrust(segs[1], 0.36, 0.34) == pytest.approx(0.39)      # замороженная + добавка
    assert we.plan_thrust(segs[2], 0.36, 0.34) == pytest.approx(0.8)       # заданная прямо


def test_external_pilot_segment_holds_zero_thrust_only_on_floor(tmp_path) -> None:
    """Отрезок внешнего пилота: скрипт держит тягу 0, пока пилот не начал и когда он замолчал
    у пола; в воздухе при молчании НЕ вмешивается (ноль уронил бы дрон)."""
    we = _episodes_mod()
    f = tmp_path / "p.yaml"
    f.write_text("episodes:\n  - from_ground: true\n    segments:\n      - {t: 40, external: true}\n")
    assert we.load_plan(f)[0]["segments"][0]["external"] is True
    assert we.SEG_DEFAULTS["external"] is False
    assert not we.external_cmd([0.0, 0.0, 0.0, 0.0])            # заглушка скрипта
    assert we.external_cmd([0.0, 0.0, 0.0, 0.2]) and we.external_cmd([0.01, 0.0, 0.0, 0.0])
    assert not we.external_cmd([0.0, 0.0])                      # короткое сообщение — не команда
    assert we.external_hold_zero(False, 0.0, 1.0)               # пилот ещё не начал — всегда ноль
    assert not we.external_hold_zero(True, 0.1, 0.2)            # пилот управляет
    assert we.external_hold_zero(True, 0.5, 0.30)               # замолчал, дрон у пола
    assert not we.external_hold_zero(True, 0.5, 1.0)            # замолчал в воздухе
    assert not we.external_hold_zero(True, 0.5, None)           # высоты нет — не вмешиваться


def test_shipped_measure_plans_load() -> None:
    we = _episodes_mod()
    plans = sorted((SIM / "help_scripts" / "worm_plans").glob("*.yaml"))
    assert plans
    for f in plans:
        assert we.load_plan(f)


def test_measure_plan_ground_start_and_altitude_segment(tmp_path) -> None:
    we = _episodes_mod()
    f = tmp_path / "p.yaml"
    f.write_text("episodes:\n  - from_ground: true\n    segments:\n      - {t: 5, alt: 0.3}\n")
    plan = we.load_plan(f)
    assert plan[0]["from_ground"] is True and plan[0]["segments"][0]["alt"] == 0.3


def test_reset_node_has_ground_start_that_skips_takeoff() -> None:
    src = (SIM / "src/drone_sim/drone_sim/worm_reset_node.py").read_text()
    assert '"/worm/episode_reset_ground"' in src and "takeoff=False" in src
    rec = (SIM / "src/drone_sim/drone_sim/worm_recorder_node.py").read_text()
    assert '"/worm/episode_reset_ground"' in rec      # запись эпизода «с пола» тоже закрывается сбросом


def test_record_meta_says_how_episode_was_started() -> None:
    from drone_sim.worm_recorder_node import parse_reset_info
    assert parse_reset_info("reset_hold=truth;start=air") == {"reset_hold": "truth", "start": "air"}
    assert parse_reset_info("мусор;start=ground;x=1") == {"start": "ground"}
    src = (SIM / "src/drone_sim/drone_sim/worm_recorder_node.py").read_text()
    assert '"reset_hold"' in src and '"measure_assist"' in src


# ── защита пола узла команд: наклон у стоящего дрона обнуляется, отметка в записи ──
def test_floor_guard_zeroes_tilt_near_floor_at_any_thrust() -> None:
    """Защита пола — только по нижнему дальномеру (решение ревью hiha #410): тяга не участвует."""
    import inspect
    import yaml
    h_floor = cn.floor_guard_height()                          # общий файл: то же число у среды
    assert h_floor == 0.35
    shared = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["down"]["floor_guard"]
    assert set(shared) == {"height_m"}                         # ключа thrust_below больше нет
    assert "thrust" not in inspect.signature(cn.floor_guard).parameters
    tilt = math.radians(5.0)
    assert cn.floor_guard(tilt, 0.0, 0.22, h_floor) == (0.0, 0.0, True)
    assert cn.floor_guard(0.0, -tilt, float("-inf"), h_floor) == (0.0, 0.0, True)     # слепая зона
    assert cn.floor_guard(0.0, 0.0, 0.22, h_floor) == (0.0, 0.0, False)               # обнулять нечего
    assert cn.floor_guard(tilt, 0.0, 0.35, h_floor) == (0.0, 0.0, True)               # граница включена
    assert cn.floor_guard(tilt, 0.0, 0.36, h_floor) == (tilt, 0.0, False)             # выше порога
    assert cn.floor_guard(tilt, 0.0, 0.80, h_floor) == (tilt, 0.0, False)             # в воздухе
    assert cn.floor_guard(tilt, 0.0, float("inf"), h_floor) == (tilt, 0.0, False)
    for unknown in (None, float("nan")):                                   # показаний нет — не вмешиваемся
        assert cn.floor_guard(tilt, 0.0, unknown, h_floor) == (tilt, 0.0, False)


def test_record_row_carries_floor_guard_mark() -> None:
    args = ((1.0, 2.0, 0.21, 0.5, 0.0, 0.0), (0.0, 0.0, 0.0), [1.2] * 6, 0.01, 0.22,
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.8))
    i = rn.FIELDS.index("floor_guard")       # после yaw_ap идут колонки цели посадки (серия P, TASK-213)
    assert rn.FIELDS[i:i + 2] == ["floor_guard", "yaw_ap"] and rn.FIELDS[i + 2] == "land_cmd"
    on = dict(zip(rn.FIELDS, rn.make_row(0.05, (0.0, 0.0, 0.0, 0.25, 1.0, 1.0), *args)))
    old = dict(zip(rn.FIELDS, rn.make_row(0.05, (0.0, 0.0, 0.0, 0.25, 1.0), *args)))   # узел без отметки
    assert float(on["floor_guard"]) == 1.0 and float(old["floor_guard"]) == 0.0


# ── сопротивление корпуса в модели worm ──
def test_worm_model_gets_linear_body_drag_inside_frame_include() -> None:
    spec = importlib.util.spec_from_file_location("gen_worm_model_drag", SIM / "help_scripts" / "gen_worm_model.py")
    gw = importlib.util.module_from_spec(spec); spec.loader.exec_module(gw)
    src = (SIM / "src/drone_sim/models/iris_claudedrone/model.sdf").read_text()
    mass = gw.model_mass(src, [SIM / "src/drone_sim/models/iris_with_standoffs/model.sdf"])
    assert mass == pytest.approx(1.762, abs=0.001)
    out = gw.add_drag(src, 0.20, mass)
    inc = out[out.index("<include>"):out.index("</include>")]
    assert "gz::sim::systems::Hydrodynamics" in inc and "<link_name>base_link</link_name>" in inc
    assert "<xU>-0.35240</xU>" in inc and "<yV>-0.35240</yV>" in inc and "<zW>" not in inc
    assert gw.add_drag(src, 0.0, mass) == src                  # ноль — модель не меняется
    with pytest.raises(ValueError):
        gw.add_drag(out, 0.20, mass)                           # второй раз не добавляется


# ── проверка оценки автопилота перед «готов» (TASK-139, улёт 2026-12-28 19:04) ──
def _feed(chk, gz=0.0, roll=0.0, pitch=0.0, t0=0.0, seconds=2.5, noise=0.0):
    import random
    rnd = random.Random(1)
    for i in range(int(seconds * 50)):
        n = lambda: rnd.uniform(-noise, noise)                                # noqa: E731
        chk.add(t0 + i * 0.02, n(), n(), gz + n(), roll + n() * 0.1, pitch + n() * 0.1)


def test_estimate_check_passes_still_drone_and_rejects_the_flyaway_case():
    """Числа из записей 28.12: нормальный сброс — гироскоп ≤ 0.003 рад/с; улёт — 0.163 по курсу."""
    ok = rs.EstimateCheck()
    _feed(ok, gz=-0.003, roll=math.radians(0.10), pitch=math.radians(-0.07))
    assert ok.verdict()[0] is True
    bad = rs.EstimateCheck()
    _feed(bad, gz=0.163, roll=math.radians(0.02))
    verdict, text = bad.verdict()
    assert verdict is False and "+0.163" in text


def test_estimate_check_rejects_tilted_estimate_on_floor():
    chk = rs.EstimateCheck()
    _feed(chk, pitch=math.radians(3.0))
    assert chk.verdict()[0] is False


def test_estimate_check_needs_a_full_window_and_uses_median_not_peaks():
    chk = rs.EstimateCheck(window_s=2.0)
    _feed(chk, seconds=1.0)
    assert chk.verdict()[0] is None                       # окно не набрано — ни «да», ни «нет»
    _feed(chk, t0=1.0, seconds=2.5, noise=0.05)           # шум винтов ±0.05 при нулевой медиане
    assert chk.verdict()[0] is True
    chk.clear()
    assert chk.verdict()[0] is None


def test_estimate_check_forgets_old_samples():
    chk = rs.EstimateCheck(window_s=2.0)
    _feed(chk, gz=0.163, seconds=2.5)
    assert chk.verdict()[0] is False
    _feed(chk, gz=0.001, t0=2.5, seconds=2.5)             # оценка сошлась — старое окно ушло
    assert chk.verdict()[0] is True


def test_reset_info_carries_retries_and_estimate_to_meta():
    from drone_sim.worm_recorder_node import parse_reset_info
    d = parse_reset_info("reset_hold=none;start=ground;reset_retries=2;"
                         "estimate_at_ready=гироскоп +0.000 -0.000 +0.001 рад/с, оценка наклона +0.04° -0.03°")
    assert d["reset_retries"] == "2" and d["start"] == "ground"
    assert d["estimate_at_ready"].startswith("гироскоп +0.000")


# ── запись worm_record_v1: число лучей из раскладки, курс автопилота ──
def test_record_v1_columns_follow_beam_count_and_carry_autopilot_yaw() -> None:
    f8 = rn.fields(8)
    assert rn.FORMAT == "worm_record_v1"
    assert [c for c in f8 if c.startswith("tof") and c[3:].isdigit()] == [f"tof{i}" for i in range(8)]
    i = f8.index("yaw_ap")
    assert f8[i + 1:i + 12] == ["land_cmd", "lt_ex", "lt_ey", "lt_epsi", "lt_valid", "land_px",
                                "land_py", "land_pyaw", "lt_sx", "lt_sy", "lt_spsi"]
    assert f8[i + 12:] == ["state_true", "state_est", "alt_z", "alt_vz", "alt_sigma", "alt_floor", "alt_lid",
                           "alt_valid", "up_range", "alt_floor_step", "alt_floor_step_sigma"]   # TASK-224
    assert "tof_age" in f8 and len(set(f8)) == len(f8)
    assert rn.fields(6)[:15] == rn.BASE_FIELDS                 # шесть лучей — те же первые колонки, что в v0
    row = rn.make_row(0.05, (0.0, 0.0, 0.0, 0.3, 1.0), (1.0, 2.0, 1.0, 0.5, 0.0, 0.0), (0.0, 0.0, 0.0),
                      [0.1 * i for i in range(8)], 0.02, 1.0, (0.0,) * 8, n_tof=8, yaw_ap=0.7)
    d = dict(zip(f8, row))
    assert len(row) == len(f8) and float(d["tof7"]) == pytest.approx(0.7) and float(d["yaw_ap"]) == 0.7
    assert float(d["yaw"]) == 0.5 and float(d["tof_age"]) == pytest.approx(0.02)
    short = dict(zip(f8, rn.make_row(0.05, None, None, (0.0, 0.0, 0.0), [1.0] * 3, 0.0, 0.2, None, n_tof=8)))
    assert math.isnan(float(short["tof5"])) and math.isnan(float(short["yaw_ap"]))   # нет данных — nan


def test_reset_retry_counter_counts_retries_not_the_final_failure():
    """Три повтора — это три сообщения в /worm/reset_retry; четвёртая неудача — отказ, не повтор."""
    from drone_sim.worm_reset_node import next_retry
    done, sent = 0, 0
    while (nxt := next_retry(done, 3)) is not None:
        done, sent = nxt, sent + 1
    assert (done, sent) == (3, 3)
    assert next_retry(0, 0) is None                       # повторы выключены — сразу отказ


def test_reset_node_shifts_phase_timer_on_sim_clock_jump():
    """Запрос сброса сразу после старта узла: часы 0 → 31 с. Отсчёт фазы не должен дать тайм-аут."""
    from drone_sim.worm_reset_node import clock_jump
    assert clock_jump(None, 0.0) == 0.0                       # первый шаг — сравнивать не с чем
    assert clock_jump(5.0, 5.1) == 0.0 and clock_jump(5.0, 5.9) == 0.0   # обычный ход, даже с задержкой
    assert clock_jump(0.0, 31.4) == pytest.approx(31.4)       # старт: время симуляции пришло
    assert clock_jump(40.0, 2.0) == pytest.approx(-38.0)      # стенд перезапущен: время назад
    t_phase, prev = 0.0, 0.0                                  # фаза началась «в нуле»
    now = 31.4
    t_phase += clock_jump(prev, now)
    assert now - t_phase == pytest.approx(0.0)                # 10 с тайм-аута отсчитываются заново


# ── серия не останавливается на «не готов» (G-1 п.2) ──
def _episodes_module():
    spec = importlib.util.spec_from_file_location("worm_episodes_restart", SIM / "help_scripts" / "worm_episodes.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_series_exit_code_tells_restart_from_plain_failure():
    we = _episodes_module()
    assert we.series_exit_code(ready=5, run=5, total=5, first=1, stopped_at=None) == 0
    assert we.series_exit_code(ready=3, run=3, total=5, first=3, stopped_at=None) == 0   # продолжение с 3-го
    assert we.series_exit_code(ready=4, run=5, total=5, first=1, stopped_at=None) == 1   # прошли, но один не готов
    assert we.series_exit_code(ready=2, run=3, total=5, first=1, stopped_at=3) == 4      # остановка: перезапуск стенда
    assert we.first_episode(3, 5) == 3
    for bad in (0, 6):
        with pytest.raises(SystemExit):
            we.first_episode(bad, 5)


def test_loop_script_restarts_stand_and_resumes_same_episode():
    text = (SIM / "help_scripts" / "worm_loop.sh").read_text()
    assert "--restart)" in text and "--stop-on-fail --first" in text
    assert 'first="$stopped"' in text                       # тот же эпизод, не следующий
    assert "used >= RESTARTS" in text                       # предел перезапусков
    import subprocess
    assert subprocess.run(["bash", "-n", str(SIM / "help_scripts" / "worm_loop.sh")]).returncode == 0


def test_set_pose_is_retried_before_reset_fails() -> None:
    """Перенос дрона в Gazebo: пустой ответ (вызов не ответил за 3 с) — повтор, а не отказ сброса."""
    import types
    from drone_sim import worm_reset_node as wr
    assert wr.set_pose_ok("data: true\n") and not wr.set_pose_ok("") and not wr.set_pose_ok("Service call timed out")
    answers = iter(["", "Service call timed out", "data: true"])
    log = types.SimpleNamespace(warning=lambda *_a: None, error=lambda *_a: None)
    fake = types.SimpleNamespace(model="m", z_ground=0.2, _gz_world=lambda: "w",
                                 _gz_cli=lambda *_a: next(answers), get_logger=lambda: log)
    assert wr.WormResetNode._gz_set_pose(fake, 1.0, 2.0, 0.3) is True
    never = types.SimpleNamespace(model="m", z_ground=0.2, _gz_world=lambda: "w",
                                  _gz_cli=lambda *_a: "", get_logger=lambda: log)
    assert wr.WormResetNode._gz_set_pose(never, 1.0, 2.0, 0.3) is False


def test_yaw_rate_text_wraps_and_needs_time() -> None:
    from drone_sim import worm_reset_node as wr
    assert wr.yaw_rate_text((3.1, 0.0), (-3.1, 10.0)) == "+0.008 рад/с"       # через ±π, не −0.62
    assert wr.yaw_rate_text((0.0, 0.0), (-0.5, 10.0)) == "-0.050 рад/с"
    assert wr.yaw_rate_text((0.0, 0.0), (1.0, 0.1)) == "нет данных"


def test_teleport_keeps_current_yaw_unless_allowed() -> None:
    """Перенос курс не меняет: разворот переносом ломает оценку курса автопилота (TASK-173)."""
    import math
    from drone_sim import worm_reset_node as wr
    tol = math.radians(5.0)
    assert wr.teleport_yaw(math.pi, 0.0, False, tol) == (0.0, True)             # разворот — оставить текущий
    assert wr.teleport_yaw(0.05, 0.0, False, tol) == (0.05, False)              # в допуске — как просили
    assert wr.teleport_yaw(-3.1, 3.1, False, tol) == (-3.1, False)              # через ±π это 4.8°
    assert wr.teleport_yaw(math.pi, 0.0, True, tol) == (math.pi, False)         # разрешено явно
    info = rn.parse_reset_info("start=ground;yaw_requested=3.1416;yaw_used=0.0000")
    assert info["yaw_used"] == "0.0000" and info["yaw_requested"] == "3.1416"


def test_layer_columns_and_tap() -> None:
    """Слои сигнала в записи: имена с приставкой слоя, «нет отражения» — inf, нет отсчёта — nan."""
    import math
    import types
    f = rn.layer_fields(8)
    assert len(f) == 2 * (7 + 8 + 3) and f[0] == "s1_gyro_x" and "s2_tof7" in f and "s1_down_age" in f
    assert rn.scan_min([float("inf"), 0.8, 0.5]) == 0.5 and math.isinf(rn.scan_min([float("inf")] * 5))
    tap = rn.LayerTap(8)
    row = tap.row(10.0)
    assert len(row) == 18 and all(math.isnan(v) for v in row)                  # отсчётов ещё не было
    v3 = lambda x, y, z: types.SimpleNamespace(x=x, y=y, z=z)                  # noqa: E731
    tap.set_imu(9.99, v3(0.0, 0.0, 0.1), v3(0.0, 0.0, 9.8))
    for ch in range(8):
        tap.set_tof(ch, 9.95 - 0.001 * ch, [float("inf"), 1.0 + ch])
    tap.set_down(9.97, [float("inf")])
    row = tap.row(10.0)
    assert row[2] == 0.1 and row[5] == 9.8 and abs(row[6] - 0.01) < 1e-9       # гироскоп z, ускорение z, возраст
    assert row[7:15] == [1.0 + ch for ch in range(8)] and abs(row[15] - 0.057) < 1e-9   # возраст — самый старый канал
    assert math.isinf(row[16]) and abs(row[17] - 0.03) < 1e-9
    tap.set_imu(9.50, v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 9.8))                    # метка времени назад
    st = tap.take_stats()
    assert st["count"]["imu"] == 2 and st["count"]["tof3"] == 1 and st["time_back"] == {"imu": 1}
    assert tap.take_stats() == {"count": {}, "time_back": {}}                  # после чтения обнулены


def test_ready_check_rejects_autopilot_yaw_drift() -> None:
    """Находка «светофора» 29.12: гироскоп под порогом, а курс автопилота уходит от истины —
    «готов» давать нельзя. Порог — из config/layers.yaml, тест 3.4 (одно число на оба места)."""
    import math
    import yaml
    base, rate = rs.yaw_drift_limit()
    cfg = yaml.safe_load(rs.LAYERS_YAML.read_text())["tests"]["3.4"]
    assert (base, rate) == (cfg["base"], cfg["rate"])

    def run(drift_deg_s: float, truth_rate: float = 0.0):
        c = rs.YawDriftCheck(base_deg=base, rate_deg_s=rate, window_s=2.0)
        for i in range(101):
            t = 0.02 * i
            c.add(t, 3.1 + math.radians(drift_deg_s) * t + truth_rate * t, 3.1 + truth_rate * t)
        return c.verdict()

    assert run(0.0)[0] is True
    assert run(1.0)[0] is False and "уход курса" in run(1.0)[1]      # ~1°/с, как в записи 20261229-012402
    assert run(0.0, truth_rate=0.5)[0] is True                       # дрон и правда вращается: это не уход оценки
    c = rs.YawDriftCheck(base_deg=base, rate_deg_s=rate, window_s=2.0)
    c.add(0.0, 0.0, 0.0)
    assert c.verdict()[0] is None                                    # окно не набрано — не «готов»


def test_installed_reset_and_recorder_nodes_start(tmp_path) -> None:
    """Узлы запускаются УСТАНОВЛЕННЫМИ исполняемыми файлами (как на стенде), а не импортом модуля:
    29.12 узел сброса падал на старте — путь к config/layers.yaml считался от install/…/lib."""
    import os
    import subprocess
    import time
    from ament_index_python.packages import get_package_prefix
    lib = os.path.join(get_package_prefix("drone_sim"), "lib", "drone_sim")
    env = dict(os.environ, ROS_DOMAIN_ID="77", GZ_PARTITION="test_nodes_start")
    for exe, args in (("worm_reset_node", []),
                      ("worm_recorder_node", ["--ros-args", "-p", "world:=indoor_room",
                                              "-p", f"out_dir:={tmp_path}"])):
        pr = subprocess.Popen([os.path.join(lib, exe), *args], env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True)
        time.sleep(4.0)
        alive = pr.poll() is None
        pr.terminate()
        try:
            out = pr.communicate(timeout=10)[0]
        except subprocess.TimeoutExpired:
            pr.kill()
            out = pr.communicate()[0]
        assert alive, f"{exe} упал на старте:\n{out[-1500:]}"       # упавший на старте за 4 с уже мёртв


def test_estimate_fail_names_signal_layer() -> None:
    """TASK-184 (ревью #181 п.2): причина отказа сброса называет слой сигнала."""
    f = rs.estimate_fail_layer
    assert f(None, None, True, True).startswith("С2")             # нет /mavros/imu/data
    assert f(False, None, True, True).startswith("С3")            # оценка наклона/гироскопа
    assert f(True, None, True, False) == "С0 — нет истины Gazebo"  # курс не проверить без истины
    assert "уход курса" in f(True, False, True, True)
    assert "окно курса" in f(True, None, True, True)


def test_layer_tap_uses_cone_model() -> None:
    """TASK-205: слои С1/С2 рекордера сворачивают конус моделью конуса, а не всегда минимумом."""
    import math as _m
    offs = [_m.radians(a) for a in (-12.5, -6.25, 0.0, 6.25, 12.5)]
    tap = rn.LayerTap(1, "weighted_mean", offs)
    tap.set_tof(0, 1.0, [1.0, 1.1, 1.2, 1.3, float("inf")])
    assert 1.0 < tap.tof[0] < 1.3
    tap = rn.LayerTap(1, "min", offs)
    tap.set_tof(0, 1.0, [1.0, 1.1, 1.2, 1.3, float("inf")])
    assert tap.tof[0] == 1.0


def test_record_row_carries_floor_step_event_once() -> None:
    """Событие «перепад пола» (/worm/alt, поля 7–8) — в колонках alt_floor_step*, без события nan."""
    args = ((1.0, 2.0, 1.0, 0.5, 0.0, 0.0), (0.0, 0.0, 0.0), [1.0] * 8, 0.01, 1.0, None)
    f8 = rn.fields(8)
    ev = dict(zip(f8, rn.make_row(0.05, (0.0, 0.0, 0.0, 0.3, 1.0), *args, n_tof=8, floor_step=[0.29, 0.02])))
    no = dict(zip(f8, rn.make_row(0.05, (0.0, 0.0, 0.0, 0.3, 1.0), *args, n_tof=8)))
    assert (float(ev["alt_floor_step"]), float(ev["alt_floor_step_sigma"])) == (0.29, 0.02)
    assert no["alt_floor_step"] == "nan" and no["alt_floor_step_sigma"] == "nan"
    src = Path(rn.__file__).read_text()
    assert "self._step_event" in src and src.count("self._floor_step = ") == 1     # имя ступени мира не занято событием
