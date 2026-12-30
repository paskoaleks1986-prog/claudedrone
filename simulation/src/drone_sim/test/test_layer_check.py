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


def _write_spin(d: Path, *, s1_sign: float = -1.0, lost: tuple = (), tilt_at_floor: float = 0.0) -> None:
    """Эпизод: висит на 1 м и поворачивается 0.5 рад/с; потом стоит на полу."""
    walls = [0.5, 0.7, 0.9, 1.1, 1.3, 1.5, 0.6, 0.8]
    with (d / "ep_001.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(LAYER_FIELDS + ["roll_cmd", "pitch_cmd"])
        for i in range(160):
            t, air = 0.05 * (i + 1), i < 100
            yaw, rate = (0.5 * t, 0.5) if air else (0.5 * 5.0, 0.0)
            z = 1.0 if air else 0.22
            base = [t, 0.3 if air else 0.0, 1.0, 2.0, z, yaw, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, rate, yaw]
            s2w = [float("nan") if k in lost else walls[k] for k in range(8)]
            s1 = [0.0, 0.0, s1_sign * rate, 0.0, 0.0, -9.8, 0.004, *walls, 0.02, z - 0.02, 0.02]
            s2 = [0.0, 0.0, rate, 0.0, 0.0, 9.8, 0.004, *s2w, 0.02, z - 0.02, 0.02]
            w.writerow(base + [z - 0.02, 0.05] + walls + s1 + s2 + [0.0 if air else tilt_at_floor, 0.0])
    (d / "ep_001.meta.json").write_text(json.dumps(
        {"world": "w", "code_sha": "abc1234", "control_dt": 0.05, "spawn": {"x": 1.0, "y": 2.0, "yaw": 0.0}}))


def test_spin_checks_gyro_sign_and_scale_in_both_layers(tmp_path: Path) -> None:
    _write_spin(tmp_path)
    v = _verdicts(tmp_path)
    assert v["1.2"]["verdict"] == v["2.1r"]["verdict"] == lc.GREEN and "поворот" in v["1.2"]["note"]
    _write_spin(tmp_path, s1_sign=+1.0)                         # знак оси перепутан
    v = _verdicts(tmp_path)
    assert v["1.2"]["verdict"] == lc.RED and v["2.1r"]["verdict"] == lc.GREEN


def test_lost_channel_and_floor_guard(tmp_path: Path) -> None:
    _write_spin(tmp_path)
    v = _verdicts(tmp_path)
    assert v["2.5"]["verdict"] == v["2.4"]["verdict"] == v["4.4"]["verdict"] == lc.GREEN
    _write_spin(tmp_path, lost=(6, 7))                           # как 28.12: каналы 6 и 7 не шли
    r = _verdicts(tmp_path)["2.5"]
    assert r["verdict"] == lc.RED and r["value"] == 2 and "[6, 7]" in r["note"]
    _write_spin(tmp_path, tilt_at_floor=0.05)                    # защита пола пропустила наклон
    assert _verdicts(tmp_path)["4.4"]["verdict"] == lc.RED


def test_worst_age_reports_its_own_number(tmp_path: Path) -> None:
    """2.3: в таблице — настоящий возраст худшего потока и его собственный допуск (ревью 29.12)."""
    _write_layers(tmp_path)
    r = _verdicts(tmp_path)["2.3"]
    assert r["value"] == 0.05 and r["limit"] == CFG["tests"]["2.3"]["base"] and "tof_age" in r["note"]


def test_every_test_has_tolerance_in_config_and_back() -> None:
    assert set(lc.TESTS) == set(CFG["tests"])
    assert all({"name", "layer", "unit", "base"} <= set(v) for v in CFG["tests"].values())


def test_rates_and_time_from_recorder_counters(tmp_path: Path) -> None:
    _write_layers(tmp_path)
    meta = json.loads((tmp_path / "ep_001.meta.json").read_text())
    cnt = {"imu": 500, "down": 150, **{f"tof{i}": 150 for i in range(8)}}
    meta.update(duration_s=5.0, layer_stats={"s1": {"count": cnt, "time_back": {}},
                                             "s2": {"count": dict(cnt), "time_back": {}}})
    (tmp_path / "ep_001.meta.json").write_text(json.dumps(meta))
    v = _verdicts(tmp_path)
    assert v["2.2"]["verdict"] == v["2.6"]["verdict"] == lc.GREEN
    meta["layer_stats"]["s2"]["count"]["tof3"] = 75                 # канал после моста идёт вдвое реже
    meta["layer_stats"]["s2"]["time_back"] = {"imu": 2}
    (tmp_path / "ep_001.meta.json").write_text(json.dumps(meta))
    v = _verdicts(tmp_path)
    assert v["2.2"]["verdict"] == lc.RED and "s2_tof" in v["2.2"]["note"]
    assert v["2.6"]["verdict"] == lc.RED and v["2.6"]["value"] == 2


def test_neighbour_frame_jump_is_not_a_mismatch() -> None:
    """Луч перескочил через угол между кадрами: слои на такт расходятся на величину скачка — не ошибка."""
    inf = float("inf")
    a = np.array([1.0, 1.0, 1.5, 1.5, inf, inf])
    b = np.array([1.0, 1.0, 1.0, 1.5, 1.5, inf])               # тот же ряд, но на кадр позже
    assert np.all(lc._frame_diff(a, b) == 0.0)
    c = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    assert lc._frame_diff(c, c + 0.09).max() > 0.08               # постоянное расхождение — ошибка
    assert np.isinf(lc._frame_diff(c, np.array([1.0, 1.0, inf, 1.0, 1.0, 1.0]))[2])


def test_layers_verdict_in_meta_and_series_line(tmp_path: Path) -> None:
    """TASK-184: итог слоёв — ключ layers.verdict в meta.json (источники рекордера сохранены)
    и одна строка в отчёт серии с первым совравшим слоем."""
    _write(tmp_path, "ep_001")
    _write(tmp_path, "ep_002", gyro_z=-0.1, yaw_drift=-0.1)
    m = json.loads((tmp_path / "ep_002.meta.json").read_text())
    m["layers"] = {"s1": ["imu"]}                                 # старый формат: только источники
    (tmp_path / "ep_002.meta.json").write_text(json.dumps(m))
    rows, _ = lc.check_record(tmp_path, CFG, [])
    assert lc.write_meta(tmp_path, rows, "run1") == 2
    good = json.loads((tmp_path / "ep_001.meta.json").read_text())["layers"]
    bad = json.loads((tmp_path / "ep_002.meta.json").read_text())["layers"]
    assert good["verdict"]["red"] is False and good["verdict"]["first_liar"] is None
    assert bad["sources"] == {"s1": ["imu"]}
    assert bad["verdict"]["first_liar"]["layer"] == "С3" and bad["verdict"]["run"] == "run1"
    assert "3.3" in bad["verdict"]["by_layer"]["С3"]["red_tests"]
    line = lc.layers_line(lc.layers_verdict(rows))
    assert line.index("С0") < line.index("С3") and "первым соврал С3" in line and "ep_002" in line
    only_good, _ = lc.check_record(tmp_path, CFG, [], files=[tmp_path / "ep_001.csv"])
    assert {r["episode"] for r in only_good} == {"ep_001"}        # серия берёт только свои эпизоды


# ── 1.4, 1.6, 4.2: лучи против геометрии мира (TASK-181, тесты по LAYERS_tests_v1) ──
_SQ = 1.5                                                         # квадратная комната ±1.5 м
_SEGS = np.array([[-_SQ, -_SQ, _SQ, -_SQ], [_SQ, -_SQ, _SQ, _SQ], [_SQ, _SQ, -_SQ, _SQ], [-_SQ, _SQ, -_SQ, -_SQ]])


def _beam_cols(n: int, x: np.ndarray, *, yaw: float = 0.0, pitch: float = 0.0) -> dict:
    t = 0.05 * np.arange(1, n + 1)
    z = np.zeros(n)
    return {"t": t, "x": x, "y": z.copy(), "yaw": z + yaw, "roll_gt": z.copy(), "pitch_gt": z + pitch,
            "vx_gt": z.copy(), "vy_gt": z.copy(), "vz_gt": z.copy(), "s1_tof_age": z.copy(), "tof_age": z.copy()}


def _geom(world: str) -> dict:
    lc._GEOM_CACHE[world] = (_SEGS, np.zeros((0, 3)))
    return {"world": world, "tof_angles_deg": [0, 45, 90, 135, 180, 225, 270, 315]}


def test_expected_beam_matches_hand_geometry_and_tilt() -> None:
    """Нос на стену x = 1.5 из центра: 1.5 − кольцо 0.10 = 1.40 м; тангаж 3° — 1.40 / cos 3°."""
    meta = _geom("sq_hand")
    e = lc.expected_beams(_beam_cols(3, np.zeros(3)), meta, _SEGS, np.zeros((0, 3)))
    assert np.allclose(e[:, 0], 1.40, atol=1e-6) and np.allclose(e[:, 2], 1.40, atol=1e-6)
    e = lc.expected_beams(_beam_cols(3, np.zeros(3), pitch=math.radians(3)), meta, _SEGS, np.zeros((0, 3)))
    assert np.allclose(e[:, 0], 1.40 / math.cos(math.radians(3)), atol=1e-6)


def _flight(n: int = 60):
    x = np.linspace(-0.6, 0.6, n)                                  # облёт вдоль x: дальности меняются
    return _beam_cols(n, x, yaw=0.2)


def test_beam_vs_geometry_green_and_offset_red() -> None:
    meta, c = _geom("sq_14"), _flight()
    e = lc.expected_beams(c, meta, _SEGS, np.zeros((0, 3)))
    rng = np.random.default_rng(0)
    for i in range(8):
        c[f"s1_tof{i}"] = np.where(e[:, i] < 2.0, e[:, i] + rng.normal(0, 0.003, len(e)), np.inf)
    spec = CFG["tests"]["1.4"]
    r = lc.t_1_4(c, meta, CFG, spec)
    assert r["value"] <= r["limit"]
    c["s1_tof3"] = c["s1_tof3"] + 0.06                             # один датчик врёт на 6 см
    r = lc.t_1_4(c, meta, CFG, spec)
    assert r["value"] > r["limit"]


def test_no_return_must_be_no_number() -> None:
    big = _SEGS * 2.0                                              # комната ±3 м: дальние стены за пределом 2 м
    meta, c = _geom("sq_16"), _flight()
    lc._GEOM_CACHE["sq_16"] = (big, np.zeros((0, 3)))
    e = lc.expected_beams(c, meta, big, np.zeros((0, 3)))
    for i in range(8):
        c[f"s1_tof{i}"] = np.where(e[:, i] < 2.0, e[:, i], np.inf)
    spec = CFG["tests"]["1.6"]
    assert lc.t_1_6(c, meta, CFG, spec)["value"] == 0.0
    far = int(np.argmax(e.max(axis=0)))                            # луч, у которого стена за пределом
    assert np.any(e[:, far] > 2.1)
    c[f"s1_tof{far}"] = np.where(e[:, far] > 2.1, 1.9, c[f"s1_tof{far}"])   # «эхо» без стены
    r = lc.t_1_6(c, meta, CFG, spec)
    assert r["value"] > r["limit"] and "без стены" in r["cond"]


def test_beam_order_physical_green_and_shift_red() -> None:
    meta = _geom("sq_42")
    n = 60
    c = _beam_cols(n, np.full(n, 1.0))                             # нос к стене x = 1.5, 0.4 м
    e = lc.expected_beams(c, meta, _SEGS, np.zeros((0, 3)))
    for i in range(8):
        c[f"tof{i}"] = np.minimum(e[:, i], 2.0)
    spec = CFG["tests"]["4.2"]
    r = lc.t_4_2(c, meta, CFG, spec)
    assert r["value"] == 0.0
    for i in range(8):
        c[f"tof{i}"] = np.minimum(e[:, (i + 1) % 8], 2.0)          # порядок сдвинут на один луч
    r = lc.t_4_2(c, meta, CFG, spec)
    assert r["value"] > r["limit"]


# ── S-S1 (TASK-205): модель конуса, установки лучей в meta, точка луча на стене (4.5) ──
def _bm(model: str) -> dict:
    tm = lc._tm()
    m = tm.TofModel.load(SIM / "config" / "tof_model.yaml")
    return tm.beam_mount(m, 0.10, m.angles_deg, 0.0) | {"cone_model": model}


def _ring_flight(model_ring: str, model_meta: str, yaw: float = 1.2):
    n = 80
    c = _beam_cols(n, np.linspace(-0.4, 0.4, n), yaw=yaw)
    meta = _geom(f"sq45_{model_ring}_{model_meta}") | {"beam_mount": _bm(model_meta)}
    rays, offs = lc.expected_rays(c, meta, _SEGS, np.zeros((0, 3)), age_col="tof_age")
    ring = np.asarray(lc._tm().cone_reduce(rays, offs, model_ring), float)
    for i in range(8):
        c[f"tof{i}"] = np.minimum(ring[:, i], 2.0)
    return c, meta


def test_cone_reduce_models() -> None:
    tm = lc._tm()
    offs = np.radians([-12.5, -6.25, 0.0, 6.25, 12.5])
    r = np.array([1.0, 1.1, 1.2, 1.3, np.inf])
    assert tm.cone_reduce(r, offs, "min") == 1.0
    w = np.cos(offs[:4]) / r[:4] ** 2
    assert math.isclose(tm.cone_reduce(r, offs, "weighted_mean"), float((w * r[:4]).sum() / w.sum()))
    assert tm.cone_reduce(np.full(5, np.inf), offs, "weighted_mean") == math.inf
    assert tm.cone_reduce(np.full((3, 2, 5), 1.5), offs, "weighted_mean").shape == (3, 2)


def test_point_on_wall_green_for_both_models_and_red_on_model_mismatch() -> None:
    spec = CFG["tests"]["4.5"]
    for model in ("min", "weighted_mean"):
        c, meta = _ring_flight(model, model)
        r = lc.t_4_5(c, meta, CFG, spec)
        assert r["value"] <= r["limit"], (model, r["cond"])
        assert model in r["cond"]
    c, meta = _ring_flight("min", "weighted_mean")                  # кольцо min, а meta говорит weighted_mean
    r = lc.t_4_5(c, meta, CFG, spec)
    assert r["value"] > r["limit"], r["cond"]


def test_beam_points_restored_from_meta_without_stand_code() -> None:
    """Нос на стену x = 1.5 из центра, дальность 1.40 → точка (1.5, 0, z); с тангажом 3° вниз по носу —
    точка ниже на 1.4·sin 3° (луч наклонён вместе с дроном)."""
    meta = _geom("sq_pts") | {"beam_mount": _bm("min")}
    c = _beam_cols(3, np.zeros(3))
    c["z"] = np.full(3, 1.0)
    for i in range(8):
        c[f"tof{i}"] = np.full(3, 2.0)                               # нет отражения — nan
    c["tof0"] = np.full(3, 1.40)
    p = lc.beam_points(c, meta)
    assert np.allclose(p[:, 0], [1.5, 0.0, 1.0], atol=1e-9) and np.isnan(p[:, 1]).all()
    c["pitch_gt"] = np.full(3, math.radians(3))
    p = lc.beam_points(c, meta)                                      # поворачиваются и начало луча (0.1 м), и ось
    assert math.isclose(abs(p[0, 0, 2] - 1.0), (1.40 + 0.10) * math.sin(math.radians(3)), rel_tol=1e-6)
    assert lc.cone_model_of({}) == "min" and lc.cone_model_of(meta) == "min"


def _write_drift(d: Path, name: str, *, err: float, sigma: float, n: int = 120) -> None:
    rng = np.random.default_rng(0)
    t = np.arange(n) * 0.05
    true = np.c_[0.1 * np.sin(t), 0.05 * t, 0.01 * t, np.zeros(n), np.zeros(n)]
    est = true[:, :3] + rng.normal(0, err, (n, 3))
    with (d / f"drift_{name}.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "drift_dx", "drift_dy", "drift_dpsi", "drift_sigma_x", "drift_sigma_y", "drift_sigma_psi",
                    "drift_vx", "drift_vy", "drift_vel_sigma_x", "drift_vel_sigma_y", "drift_level",
                    "true_dx", "true_dy", "true_dpsi", "true_vx", "true_vy"])
        for i in range(n):
            w.writerow([t[i], *est[i], sigma, sigma, sigma, 0.0, 0.0, 0.1, 0.1, 2, *true[i]])


def test_drift_layer_green_when_close_and_honest_red_when_sigma_lies(tmp_path: Path) -> None:
    """С5 (TASK-207): 5.1 — ошибка увода против истины, 5.2 — доля строк за 3σ; без drift.csv — нет данных."""
    _write(tmp_path, "ep_001")
    assert _verdicts(tmp_path)["5.1"]["verdict"] == lc.NODATA
    _write_drift(tmp_path, "ep_001", err=0.01, sigma=0.012)
    v = _verdicts(tmp_path)
    assert v["5.1"]["verdict"] == lc.GREEN and v["5.2"]["verdict"] == lc.GREEN
    _write_drift(tmp_path, "ep_001", err=0.01, sigma=0.002)        # σ занижена впятеро
    v = _verdicts(tmp_path)
    assert v["5.1"]["verdict"] == lc.GREEN and v["5.2"]["verdict"] == lc.RED
    _write_drift(tmp_path, "ep_001", err=0.12, sigma=0.5)          # честная σ, но уплыл
    assert _verdicts(tmp_path)["5.1"]["verdict"] == lc.RED
    assert "Г3 выкл" in _verdicts(tmp_path)["5.1"]["note"]          # колонки без tilt_predict
