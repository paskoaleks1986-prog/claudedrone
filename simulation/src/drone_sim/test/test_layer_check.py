"""«Светофор» по слоям сигнала стенда: вердикты, пороги по истории, сохранение прогона (TASK-183)."""
import csv
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import yaml

SIM = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("layer_check", SIM / "help_scripts" / "layer_check.py")
lc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lc)
CFG = yaml.safe_load((SIM / "config" / "layers.yaml").read_text())
FIELDS = ["t", "thrust_cmd", "x", "y", "z", "yaw", "roll_gt", "pitch_gt", "vx_gt", "vy_gt", "vz_gt",
          "roll_imu", "pitch_imu", "gyro_x", "gyro_y", "gyro_z", "yaw_ap"]


def _write(d: Path, name: str, *, gyro_z: float = 0.0, tilt_err: float = 0.0, yaw_drift: float = 0.0,
           n: int = 100) -> None:
    """Эпизод: дрон стоит на полу n шагов по 0.05 с; ошибки заданы в единицах СИ."""
    with (d / f"{name}.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(FIELDS)
        for i in range(n):
            t = 0.05 * (i + 1)
            w.writerow([t, 0.0, 1.0, 2.0, 0.22, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0,
                        tilt_err, 0.0, 0.0, 0.0, gyro_z, 0.3 + yaw_drift * t])
    (d / f"{name}.meta.json").write_text(json.dumps(
        {"world": "w", "code_sha": "abc1234", "control_dt": 0.05, "spawn": {"x": 1.0, "y": 2.0, "yaw": 0.3},
         "sim_t0": 10.0, "wall_start": "2026-12-29 03:00:00"}))


def _verdicts(d: Path, history=()) -> dict:
    rows, _ = lc.check_record(d, CFG, list(history))
    return {r["test"]: r for r in rows}


def test_healthy_standing_drone_is_all_green(tmp_path: Path) -> None:
    _write(tmp_path, "ep_001")
    v = _verdicts(tmp_path)
    assert {v[k]["verdict"] for k in ("0.1", "0.2", "3.1", "3.3", "3.4")} == {lc.GREEN}
    assert v["3.2"]["verdict"] == lc.NODATA                      # полёта не было — «нет данных», не зелёный


def test_reset_defect_makes_autopilot_layer_red_and_names_it_first(tmp_path: Path) -> None:
    """Дефект TASK-173: дрон стоит, а гироскоп автопилота показывает вращение и курс уходит."""
    _write(tmp_path, "ep_001", gyro_z=-0.1, yaw_drift=-0.1)
    rows, _ = lc.check_record(tmp_path, CFG, [])
    v = {r["test"]: r for r in rows}
    assert v["3.3"]["verdict"] == lc.RED and v["3.4"]["verdict"] == lc.RED
    assert v["0.1"]["verdict"] == lc.GREEN                       # истина чистая: врёт автопилот, не дрон
    assert "первым соврал слой С3" in lc.first_liar(rows)


def test_tolerance_depends_on_conditions(tmp_path: Path) -> None:
    """3.4: допуск растёт со временем стояния — один и тот же уход на длинной записи допустим."""
    _write(tmp_path, "ep_001", yaw_drift=math.radians(0.05), n=40)       # 0.05 град/с, 2 с
    short = _verdicts(tmp_path)["3.4"]
    _write(tmp_path, "ep_001", yaw_drift=math.radians(0.05), n=400)      # то же, 20 с
    long = _verdicts(tmp_path)["3.4"]
    assert short["verdict"] == long["verdict"] == lc.GREEN and long["limit"] > 2 * short["limit"]
    _write(tmp_path, "ep_001", tilt_err=math.radians(0.6))
    assert _verdicts(tmp_path)["3.1"]["verdict"] == lc.RED


def test_history_gives_yellow_for_unusual_and_for_creeping(tmp_path: Path) -> None:
    usual = [{"run": f"r{i}", "test": "3.3", "verdict": lc.GREEN, "value": str(0.0010 + 0.0001 * (i % 2))}
             for i in range(12)]
    assert lc.soft_verdict("3.3", 0.0011, usual, CFG) is None
    assert "вне привычного" in lc.soft_verdict("3.3", 0.015, usual, CFG)          # в допуске 0.02, но не как обычно
    rising = [{"run": f"r{i}", "test": "3.1", "verdict": lc.GREEN, "value": str(0.1 + 0.01 * i)} for i in range(4)]
    assert "ползёт" in lc.soft_verdict("3.1", 0.2, rising, CFG)
    assert lc.soft_verdict("3.1", 0.2, rising[:2], CFG) is None                  # истории мало


def test_every_run_is_saved_even_green(tmp_path: Path) -> None:
    rec = tmp_path / "rec"
    rec.mkdir()
    _write(rec, "ep_001")
    rows, series = lc.check_record(rec, CFG, [])
    summ, cond = lc.summary(rows), lc.conditions(rec)
    out = lc.save_run(tmp_path / "dbg", rec, SIM / "config" / "layers.yaml", rows, series, summ, cond,
                      lc.render(summ, cond, rec, rows))
    assert (out / "result.md").is_file() and (out / "layers.yaml").is_file()
    assert json.loads((out / "result.json").read_text())["conditions"]["world"] == "w"
    assert list((out / "series").glob("ep_001_3.3.csv"))
    hist = lc.read_history(tmp_path / "dbg" / "history.csv")
    assert {h["test"] for h in hist} >= {"0.1", "3.1", "3.3", "3.4"} and all(h["verdict"] == lc.GREEN for h in hist)
    assert np.isfinite(float(hist[0]["value"]))


LAYER_FIELDS = FIELDS + ["height", "tof_age"] + [f"tof{i}" for i in range(8)] + [
    f"{s}_{k}" for s in ("s1", "s2") for k in
    ["gyro_x", "gyro_y", "gyro_z", "acc_x", "acc_y", "acc_z", "imu_age", *[f"tof{i}" for i in range(8)],
     "tof_age", "down", "down_age"]]


def _write_layers(d: Path, *, shift: int = 0, s1_gyro_z: float = 0.0, n: int = 100) -> None:
    """Эпизод со всеми слоями: стоит, датчики согласованы. shift — кольцо сдвинуто на столько лучей."""
    walls = [0.5, 0.7, 0.9, 1.1, 1.3, 1.5, 0.6, 0.8]
    with (d / "ep_001.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(LAYER_FIELDS)
        for i in range(n):
            base = [0.05 * (i + 1), 0.0, 1.0, 2.0, 0.22, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.3]
            ring = [walls[(k + shift) % 8] for k in range(8)]
            s1 = [0.0, 0.0, s1_gyro_z, 0.0, 0.0, -9.8, 0.004, *walls, 0.02, 0.2, 0.02]
            s2 = [0.0, 0.0, -s1_gyro_z, 0.0, 0.0, 9.8, 0.004, *walls, 0.02, 0.2, 0.02]
            w.writerow(base + [0.2, 0.05] + ring + s1 + s2)
    (d / "ep_001.meta.json").write_text(json.dumps(
        {"world": "w", "code_sha": "abc1234", "control_dt": 0.05, "spawn": {"x": 1.0, "y": 2.0, "yaw": 0.3}}))


def test_all_layers_green_when_consistent(tmp_path: Path) -> None:
    _write_layers(tmp_path)
    v = _verdicts(tmp_path)
    assert {v[k]["verdict"] for k in ("1.1", "1.3", "2.1", "2.1i", "2.3", "4.1", "3.3")} == {lc.GREEN}


def test_shifted_beam_order_is_red_in_stand_node_layer(tmp_path: Path) -> None:
    """Самопроверка (в): кольцо со сдвинутым порядком лучей → красный С4, а датчик и транспорт чистые."""
    _write_layers(tmp_path, shift=1)
    rows, _ = lc.check_record(tmp_path, CFG, [])
    v = {r["test"]: r for r in rows}
    assert v["4.1"]["verdict"] == lc.RED and v["2.1"]["verdict"] == lc.GREEN
    assert "первым соврал слой С4" in lc.first_liar(rows)


def test_rotating_sensor_in_gazebo_is_red_in_sensor_layer(tmp_path: Path) -> None:
    _write_layers(tmp_path, s1_gyro_z=0.05)
    v = _verdicts(tmp_path)
    assert v["1.1"]["verdict"] == lc.RED and v["2.1i"]["verdict"] == lc.GREEN    # транспорт передал верно


def test_old_record_without_layer_columns_is_no_data(tmp_path: Path) -> None:
    _write(tmp_path, "ep_001")
    v = _verdicts(tmp_path)
    assert {v[k]["verdict"] for k in ("1.1", "2.1", "4.1")} == {lc.NODATA}


def test_habit_uses_only_green_runs_and_has_sigma_floor() -> None:
    same = [{"run": f"r{i}", "test": "3.3", "verdict": lc.GREEN, "value": "0.0010"} for i in range(12)]
    assert lc.soft_verdict("3.3", 0.00125, same, CFG) is None                  # разброс 0 → пол 10 % среднего ×3
    assert "вне привычного" in lc.soft_verdict("3.3", 0.0014, same, CFG)
    yellow = [dict(h, verdict=lc.YELLOW, value="0.019") for h in same]
    assert "вне привычного" in lc.soft_verdict("3.3", 0.015, same + yellow, CFG)   # жёлтые привычку не сдвигают
