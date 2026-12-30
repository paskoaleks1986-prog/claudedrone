"""Цель посадки от слоя картографа на стенде (серия P, P-S1, TASK-213): общий модуль, узел, рекордер, план."""
from __future__ import annotations

import csv
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

from drone_sim import land_target as L
from drone_sim import worm_recorder_node as rn
from drone_sim import worm_truth

SIM = Path(__file__).resolve().parents[3]
SRC = SIM / "src" / "drone_sim" / "drone_sim"
LAUNCH = SIM / "src" / "drone_sim" / "launch" / "krot_bridges.launch.py"


def _lt(**over) -> L.LandTarget:
    return L.LandTarget(1, L.LandTargetConfig.load(over), 0.01, seed=1)


def test_config_numbers_are_the_ones_from_the_task() -> None:
    c = L.LandTargetConfig.load()
    assert (c.source, c.sigma_m, c.sigma_deg, c.rate_hz, c.delay_s, c.point) == ("truth", 0.02, 1.0, 10.0, 0.1, "start")
    with pytest.raises(ValueError):
        L.LandTargetConfig.load({"source": "lidar"})
    with pytest.raises(ValueError):
        _lt().set_external(np.zeros((1, 4)), np.zeros((1, 3)))                  # truth чужих значений не берёт


def test_error_is_vector_from_drone_to_point_in_body_axes() -> None:
    e = L.error_true(np.zeros((1, 2)), np.array([math.pi / 2]), np.array([[1.0, 0.0, 0.0]]))
    assert np.allclose(e, [[0.0, -1.0, -math.pi / 2]], atol=1e-12)          # цель справа, довернуть по часовой
    e = L.error_true(np.array([[2.0, 1.0]]), np.array([3.0]), np.array([[2.0, 1.0, -3.0]]))
    assert np.allclose(e[0, :2], 0.0) and abs(e[0, 2] - (2 * math.pi - 6.0)) < 1e-9     # курс — через wrap


def test_zeros_without_command_then_delay_then_held_sample() -> None:
    lt = _lt(sigma_m=0.0, sigma_deg=0.0)
    lt.reset(np.ones(1, bool), np.array([[1.0, 0.0, 0.0]]))
    pos, yaw = np.zeros((1, 2)), np.zeros(1)
    for _ in range(30):
        lt.update(pos, yaw, 0.01)
        assert not lt.value.any()
    lt.cmd[0] = True
    seen = []
    for k in range(25):
        lt.update(pos + [[0.01 * k, 0.0]], yaw, 0.01)                      # дрон едет к цели
        seen.append(lt.value[0].copy())
    assert not np.any(seen[:10]) and seen[10][3] == 1.0                    # 0.1 с задержки
    assert np.isclose(seen[10][0], 1.0) and np.isclose(seen[19][0], 1.0)   # держится отсчёт на момент замера
    assert np.isclose(seen[20][0], 0.9)                                    # следующий — через 0.1 с (10 Гц)
    lt.cmd[0] = False
    lt.update(pos, yaw, 0.01)
    assert not lt.value.any()
    lt.cmd[0] = True                                                       # хвоста прошлой посадки нет
    lt.update(pos, yaw, 0.01)
    assert not lt.value.any()


def test_noise_has_configured_sigma() -> None:
    lt = _lt(delay_s=0.0, rate_hz=100.0)
    lt.reset(np.ones(1, bool), np.array([[0.5, -0.2, 0.3]]))
    lt.cmd[0] = True
    out = []
    for _ in range(4000):
        lt.update(np.zeros((1, 2)), np.zeros(1), 0.01)
        out.append(lt.value[0, :3].copy())
    out = np.array(out)
    assert np.allclose(out.mean(0), [0.5, -0.2, 0.3], atol=0.003)
    assert 0.018 < out[:, 0].std() < 0.022 and 0.9 < np.degrees(out[:, 2].std()) < 1.1


def test_check_controller_signs_match_command_channels() -> None:
    a = L.LandAlign()
    r, p, w = a.update(0.0, (0.5, 0.0, 0.0, 1.0))
    assert p > 0 and r == 0 and w == 0                 # цель впереди → нос вниз (ускорение вперёд)
    a.reset()
    r, p, w = a.update(0.0, (0.0, 0.5, 0.2, 1.0))
    assert r < 0 and p == 0 and w > 0                  # цель слева → левый борт вниз; довернуть против часовой
    assert a.update(0.1, (5.0, -5.0, 3.0, 1.0)) == (a.tilt_max, a.tilt_max, a.yaw_rate_max)
    assert a.update(0.2, (0.3, 0.3, 0.3, 0.0)) == (0.0, 0.0, 0.0)          # нет отсчёта — нули


def test_record_row_has_land_columns_and_nan_without_node() -> None:
    f = rn.fields(8)
    for name in ("land_cmd", "lt_ex", "lt_ey", "lt_epsi", "lt_valid", "land_px", "land_py", "land_pyaw"):
        assert name in f
    args = (0.05, (0.0, 0.0, 0.0, 0.3, 1.0), (1.0, 2.0, 0.9, 0.5, 0.0, 0.0), (0.0, 0.0, 0.0), [1.0] * 8, 0.01, 0.9,
            (0.0,) * 8)
    rec = dict(zip(f, rn.make_row(*args, n_tof=8)))
    assert rec["land_cmd"] == "nan" and rec["lt_valid"] == "nan"
    rec = dict(zip(f, rn.make_row(*args, n_tof=8, land=(1.0, 0.1, -0.2, 0.05, 1.0, 3.0, 4.0, 0.5))))
    assert float(rec["land_cmd"]) == 1.0 and float(rec["lt_ey"]) == -0.2 and float(rec["land_pyaw"]) == 0.5
    assert len(rn.make_row(*args, n_tof=8)) == len(f)


def test_landing_result_from_record(tmp_path) -> None:
    # снижение 0.2 м/с с команды посадки; точка посадки (1, 2), курс 0.1; дрон в (1.03, 1.96), курс 0.2
    rows, z = [], 1.0
    for i in range(140):
        cmd = 1.0 if i >= 20 else 0.0
        z = max(0.22, z - 0.01) if cmd else z
        rows.append({"x": 1.03, "y": 1.96, "z": z, "yaw": 0.2, "roll_gt": 0.0, "pitch_gt": 0.0,
                     "vx_gt": 0.0, "vy_gt": 0.0, "vz_gt": -0.2 if z > 0.22 else 0.0,
                     "land_cmd": cmd, "land_px": 1.0, "land_py": 2.0, "land_pyaw": 0.1})
    p = tmp_path / "ep_001.csv"
    with p.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    truth = worm_truth.truth_from_csv(p, 0.319, 0.22)
    res = worm_truth.landing_from_csv(p, truth)
    assert res["touched"] and abs(res["miss_m"] - 0.05) < 1e-3 and abs(res["miss_yaw_deg"] + 5.73) < 0.01
    assert res["touch_vz"] == -0.2 and res["cmd_first_row"] == 20
    # без команды посадки итога нет; записи до серии P (нет колонок) — тоже
    for r in rows:
        r["land_cmd"] = 0.0
    with p.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    assert worm_truth.landing_from_csv(p, truth) is None


def _running(worm: str) -> set[str]:
    spec = importlib.util.spec_from_file_location("krot_bridges_launch_lt", LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            e.execute(ctx)
    ctx.launch_configurations["worm"] = worm
    return {e._Node__node_name for e in ld.entities
            if isinstance(e, Node) and (e.condition is None or e.condition.evaluate(ctx))}


def test_land_target_node_runs_only_in_worm_profile_and_is_installed() -> None:
    assert "worm_land_target_node" in _running("true")
    assert "worm_land_target_node" not in _running("false")
    assert "RENAME worm_land_target_node" in (SIM / "src" / "drone_sim" / "CMakeLists.txt").read_text()


def test_land_target_node_gives_pilot_only_the_error_and_only_on_command() -> None:
    """Истина выходит наружу двумя топиками: ошибка до цели (пилоту) и точка посадки (рекордеру)."""
    text = (SRC / "worm_land_target_node.py").read_text()
    pubs = [ln for ln in text.splitlines() if "create_publisher(" in ln]
    assert len(pubs) == 3 and any('"/worm/land_sigma"' in ln for ln in pubs) and any('"/worm/land_target"' in ln for ln in pubs) \
        and any('"/worm/land_state"' in ln for ln in pubs), pubs
    assert "self.lt.cmd[0] = False" in text                  # сброс эпизода снимает команду посадки
    # пилотные узлы стенда точку посадки в мире не читают
    for name in ("worm_cmd_node.py", "worm_reset_node.py"):
        assert "/worm/land_state" not in (SRC / name).read_text()


def test_plan_segment_carries_land_command() -> None:
    sys.path.insert(0, str(SIM / "help_scripts"))
    import worm_episodes as we
    plan = we.load_plan(SIM / "help_scripts" / "worm_plans" / "land_target.yaml")
    assert len(plan) == 3
    for ep in plan:
        flags = [sg["land"] for sg in ep["segments"]]
        assert not flags[0] and flags[-1] and not ep["assist"]
        assert ep["segments"][-1]["thrust"] == 0.0
    assert we.SEG_DEFAULTS["land"] is False


def test_carto_values_pass_only_on_command_and_while_fresh() -> None:
    lt = _lt(source="carto", carto_timeout_s=0.3)
    lt.reset(np.ones(1, bool), np.zeros((1, 3)))
    pos, yaw, big = np.zeros((1, 2)), np.zeros(1), [10.0, 10.0, math.pi]
    lt.update(pos, yaw, 0.01)
    assert not lt.value.any() and np.allclose(lt.sigma, big)               # картограф молчит
    lt.set_external(np.array([[0.4, -0.1, 0.2, 1.0]]), np.array([[0.05, 0.3, 0.02]]))
    lt.update(pos, yaw, 0.01)
    assert not lt.value.any() and np.allclose(lt.sigma, big)               # команды посадки нет
    lt.cmd[0] = True
    lt.update(pos, yaw, 0.01)
    assert np.allclose(lt.value, [[0.4, -0.1, 0.2, 1.0]]) and np.allclose(lt.sigma, [[0.05, 0.3, 0.02]])
    for _ in range(40):
        lt.update(pos, yaw, 0.01)
    assert not lt.value.any() and np.allclose(lt.sigma, big)               # отсчёт устарел
    lt.set_external(np.array([[0.4, -0.1, 0.2, 0.0]]), np.zeros((1, 3)))   # картограф сам говорит «нет»
    lt.update(pos, yaw, 0.01)
    assert not lt.value.any() and np.allclose(lt.sigma, big)
    lt.set_external(np.array([[np.nan, 0.0, 0.0, 1.0]]), np.zeros((1, 3)))  # не число — не цель
    lt.update(pos, yaw, 0.01)
    assert not lt.value.any()


def test_truth_sigma_is_configured_noise_and_big_without_target() -> None:
    lt = _lt(delay_s=0.0)
    lt.reset(np.ones(1, bool), np.zeros((1, 3)))
    lt.update(np.zeros((1, 2)), np.zeros(1), 0.01)
    assert np.allclose(lt.sigma, [10.0, 10.0, math.pi])
    lt.cmd[0] = True
    lt.update(np.zeros((1, 2)), np.zeros(1), 0.01)
    assert np.allclose(lt.sigma, [0.02, 0.02, math.radians(1.0)])
