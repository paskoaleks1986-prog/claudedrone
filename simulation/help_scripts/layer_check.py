#!/usr/bin/env python3
"""«Светофор» по слоям сигнала стенда worm: какой слой соврал (TASK-181…185).

    layer_check.py КАТАЛОГ_ЗАПИСИ [--config config/layers.yaml] [--debug-root ДИР] [--no-save]

Читает записи эпизодов (ep_NNN.csv + meta.json) и по каждому тесту говорит: зелёный, жёлтый,
красный или «нет данных», с числом, допуском и первым моментом нарушения. Каждый прогон —
и зелёный тоже — сохраняется в папку отладки: result.md, result.json, сверяемые ряды по
тестам, использованный layers.yaml; строка на тест дописывается в history.csv. По истории
считаются привычный порог (среднее ± 3 разброса зелёных прогонов) и тренд — это жёлтый:
«в допуске, но не как обычно» или «ползёт».

Слои: С0 истина Gazebo, С1 датчик в Gazebo, С2 транспорт, С3 автопилот, С4 узлы стенда, С5 расчёт увода
(worm_env.drift, TASK-207: колонки drift_ep_NNN.csv пишет worm-env scripts/drift_on_records.py --write).
Записи без колонок s1_*/s2_* (до 2026-12-29) дают по слоям С1, С2, С4 «нет данных». Код возврата: 0 — красных нет, 1 — есть красный, 2 — нет записей.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

SIM = Path(__file__).resolve().parents[1]
DEBUG_ROOT = Path(os.environ.get("LAYERS_DEBUG_ROOT", "/data/drone_media/sim/layers_debug"))
GREEN, YELLOW, RED, NODATA = "зелёный", "жёлтый", "красный", "нет данных"


def load_episode(csv_path: Path) -> tuple[dict, dict]:
    with csv_path.open() as f:
        rows = list(csv.DictReader(f))
    cols = {k: np.array([float(r[k]) if r[k] not in ("", None) else np.nan for r in rows])
            for k in (rows[0] if rows else {})}
    meta_path = csv_path.with_suffix(".meta.json")
    meta = json.loads(meta_path.read_text()) if meta_path.is_file() else {}
    meta["_csv"] = str(csv_path)
    return cols, meta


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def rest_mask(c: dict, cfg: dict) -> np.ndarray:
    """Строки, где дрон стоит на полу без тяги (по истине)."""
    r = cfg["rest"]
    speed = np.sqrt(c["vx_gt"] ** 2 + c["vy_gt"] ** 2 + c["vz_gt"] ** 2)
    return ((c["z"] <= cfg["z_rest_m"] + r["z_above_rest_m"]) & (c["thrust_cmd"] <= r["thrust_max"])
            & (speed <= r["speed_max_mps"]))


def longest_run(mask: np.ndarray) -> slice:
    best, start = (0, 0), None
    for i, v in enumerate(list(mask) + [False]):
        if v and start is None:
            start = i
        elif not v and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i)
            start = None
    return slice(*best)


# ── тесты: каждый → dict(value, limit, first_t, cond, series) или None (нет данных) ──
def t_0_1(c, meta, cfg, spec):
    m = rest_mask(c, cfg)
    if m.sum() < cfg["rest"]["min_rows"]:
        return None
    speed = np.sqrt(c["vx_gt"] ** 2 + c["vy_gt"] ** 2 + c["vz_gt"] ** 2)
    v = float(np.nanmax(speed[m]))
    bad = np.flatnonzero(m & (speed > spec["base"]))
    return {"value": v, "limit": spec["base"], "first_t": float(c["t"][bad[0]]) if len(bad) else None,
            "cond": f"строк покоя {int(m.sum())}", "series": {"t": c["t"][m], "speed_gt": speed[m]}}


def t_0_2(c, meta, cfg, spec):
    sp = meta.get("spawn")
    if not sp or not len(c["t"]):
        return None
    d = float(math.hypot(c["x"][0] - sp["x"], c["y"][0] - sp["y"]))
    return {"value": d, "limit": spec["base"], "first_t": float(c["t"][0]) if d > spec["base"] else None,
            "cond": f"запрошено ({sp['x']:.2f}, {sp['y']:.2f})",
            "series": {"t": c["t"][:1], "dx": c["x"][:1] - sp["x"], "dy": c["y"][:1] - sp["y"]}}


def t_3_1(c, meta, cfg, spec):
    m = rest_mask(c, cfg)
    if m.sum() < cfg["rest"]["min_rows"]:
        return None
    err = np.degrees(np.maximum(np.abs(c["roll_imu"] - c["roll_gt"]), np.abs(c["pitch_imu"] - c["pitch_gt"])))
    v = float(np.nanmedian(err[m]))
    bad = np.flatnonzero(m & (err > spec["base"]))
    return {"value": v, "limit": spec["base"], "first_t": float(c["t"][bad[0]]) if len(bad) and v > spec["base"] else None,
            "cond": f"строк покоя {int(m.sum())}", "series": {"t": c["t"][m], "tilt_err_deg": err[m]}}


def t_3_2(c, meta, cfg, spec):
    air = c["z"] > cfg["z_rest_m"] + 0.10
    if air.sum() < cfg["rest"]["min_rows"]:
        return None
    dt = float(meta.get("control_dt", 0.05))
    err = np.degrees(np.maximum(np.abs(c["roll_imu"] - c["roll_gt"]), np.abs(c["pitch_imu"] - c["pitch_gt"])))
    rate = np.degrees(np.maximum(np.abs(np.gradient(c["roll_gt"], dt)), np.abs(np.gradient(c["pitch_gt"], dt))))
    lim = spec["base"] + spec.get("rate", 0.0) * rate          # допуск зависит от скорости наклона
    over = err - lim
    i = int(np.nanargmax(np.where(air, over, -np.inf)))
    bad = np.flatnonzero(air & (over > 0))
    return {"value": float(err[i]), "limit": float(lim[i]), "first_t": float(c["t"][bad[0]]) if len(bad) else None,
            "cond": f"скорость наклона в худший момент {rate[i]:.1f} град/с",
            "series": {"t": c["t"][air], "tilt_err_deg": err[air], "limit_deg": lim[air]}}


def t_3_3(c, meta, cfg, spec):
    m = rest_mask(c, cfg)
    if m.sum() < cfg["rest"]["min_rows"]:
        return None
    g = np.maximum.reduce([np.abs(c["gyro_x"]), np.abs(c["gyro_y"]), np.abs(c["gyro_z"])])
    med = [float(np.nanmedian(np.abs(c[k][m]))) for k in ("gyro_x", "gyro_y", "gyro_z")]
    v = max(med)
    bad = np.flatnonzero(m & (g > spec["base"]))
    return {"value": v, "limit": spec["base"], "first_t": float(c["t"][bad[0]]) if len(bad) and v > spec["base"] else None,
            "cond": f"медианы осей {med[0]:.3f} {med[1]:.3f} {med[2]:.3f}",
            "series": {"t": c["t"][m], "gyro_z": c["gyro_z"][m]}}


def t_3_4(c, meta, cfg, spec):
    if "yaw_ap" not in c:
        return None
    s = longest_run(rest_mask(c, cfg))
    if s.stop - s.start < cfg["rest"]["min_rows"]:
        return None
    t = c["t"][s]
    d = np.degrees(np.unwrap(wrap(c["yaw_ap"][s] - c["yaw"][s])))     # курс автопилота минус истина
    drift = d - d[0]
    span = float(t[-1] - t[0])
    lim = spec["base"] + spec.get("rate", 0.0) * (t - t[0])           # допуск растёт со временем стояния
    bad = np.flatnonzero(np.abs(drift) > lim)
    return {"value": float(np.abs(drift[-1])), "limit": float(lim[-1]),
            "first_t": float(t[bad[0]]) if len(bad) else None, "cond": f"стояние {span:.1f} с",
            "series": {"t": t, "yaw_ap_minus_truth_deg": drift, "limit_deg": lim}}


def _first(c, mask) -> float | None:
    i = np.flatnonzero(mask)
    return float(c["t"][i[0]]) if len(i) else None


def _n_tof(c, prefix: str = "") -> int:
    n = 0
    while f"{prefix}tof{n}" in c:
        n += 1
    return n


def _n_s1_tof(c) -> int:
    """Число боковых каналов С1; записи без них — KeyError → «нет колонки» (как у других тестов)."""
    n = _n_tof(c, "s1_")
    if n == 0:
        raise KeyError("s1_tof0")
    return n


def t_1_1(c, meta, cfg, spec):
    m = rest_mask(c, cfg)
    if m.sum() < cfg["rest"]["min_rows"]:
        return None
    g = np.maximum.reduce([np.abs(c["s1_gyro_x"]), np.abs(c["s1_gyro_y"]), np.abs(c["s1_gyro_z"])])
    v = float(np.nanmedian(g[m]))
    return {"value": v, "limit": spec["base"], "first_t": _first(c, m & (g > spec["base"])) if v > spec["base"] else None,
            "cond": f"строк покоя {int(m.sum())}", "series": {"t": c["t"][m], "s1_gyro_abs_max": g[m]}}


def _spin(c, meta, cfg, spec, col: str, sign: float):
    """Интеграл гироскопа z слоя против набранного истинного курса на самом длинном участке поворота."""
    dt = float(meta.get("control_dt", 0.05))
    yaw = np.unwrap(c["yaw"])
    rate = np.gradient(yaw, dt)
    turn = (np.abs(rate) > spec["min_rate_radps"]) & (c["z"] > cfg["z_rest_m"] + 0.25) & np.isfinite(c[col])
    sl = longest_run(turn)
    if sl.stop - sl.start < cfg["rest"]["min_rows"]:
        return None
    g = sign * c[col][sl]
    truth = yaw[sl] - yaw[sl][0]
    integ = np.concatenate([[0.0], np.cumsum(0.5 * (g[1:] + g[:-1]) * dt)])
    span = (sl.stop - sl.start - 1) * dt
    lim = spec["base"] + spec["bias"] * span + spec["scale"] * abs(float(truth[-1]))
    err = float(abs(integ[-1] - truth[-1]))
    lims = spec["base"] + spec["bias"] * np.arange(len(g)) * dt + spec["scale"] * np.abs(truth)
    bad = np.flatnonzero(np.abs(integ - truth) > lims)
    return {"value": err, "limit": float(lim), "first_t": float(c["t"][sl][bad[0]]) if len(bad) else None,
            "cond": f"поворот {math.degrees(float(truth[-1])):+.0f}° за {span:.1f} с, по гироскопу "
                    f"{math.degrees(float(integ[-1])):+.0f}°",
            "series": {"t": c["t"][sl], "yaw_truth": truth, "yaw_gyro": integ}}


def t_1_2(c, meta, cfg, spec):
    return _spin(c, meta, cfg, spec, "s1_gyro_z", -1.0)        # ось z датчика модели — вниз


def t_2_1r(c, meta, cfg, spec):
    return _spin(c, meta, cfg, spec, "s2_gyro_z", +1.0)        # ось z ROS — вверх


def t_2_2(c, meta, cfg, spec):
    st, dur = meta.get("layer_stats"), float(meta.get("duration_s") or 0.0)
    if not st or dur < 2.0:
        return None
    worst, name, parts = 0.0, "", []
    for layer in ("s1", "s2"):
        cnt = st[layer]["count"]
        tof = [cnt.get(f"tof{i}", 0) / dur for i in range(_n_tof(c))]
        for key, hz in ((f"{layer}_imu", cnt.get("imu", 0) / dur), (f"{layer}_tof", min(tof) if tof else 0.0),
                        (f"{layer}_down", cnt.get("down", 0) / dur)):
            parts.append(f"{key} {hz:.1f}")
            nom = spec["nominal_hz"].get(key)
            if nom and abs(hz - nom) / nom > worst:
                worst, name = abs(hz - nom) / nom, key
    d1, d2 = st["s1"]["count"].get("down", 0), st["s2"]["count"].get("down", 0)
    if max(d1, d2) and abs(d1 - d2) / max(d1, d2) > worst:      # высота: до и после моста поровну
        worst, name = abs(d1 - d2) / max(d1, d2), "down s1/s2"
    return {"value": worst, "limit": spec["base"], "first_t": float(c["t"][0]) if worst > spec["base"] else None,
            "cond": f"худший {name or '—'}; Гц: " + ", ".join(parts), "series": {"t": c["t"][:1]}}


def t_2_6(c, meta, cfg, spec):
    st = meta.get("layer_stats")
    if not st:
        return None
    back = {f"{l}_{k}": v for l in ("s1", "s2") for k, v in st[l]["time_back"].items() if v}
    n = float(sum(back.values()))
    return {"value": n, "limit": float(spec["base"]), "first_t": float(c["t"][0]) if n else None,
            "cond": f"назад: {back}" if back else "скачков назад нет", "series": {"t": c["t"][:1]}}


def t_2_4(c, meta, cfg, spec):
    a = c["s2_tof_age"]
    ok = np.isfinite(a)
    if ok.sum() < cfg["rest"]["min_rows"]:
        return None
    stale = ok & (a > spec["stale_s"])
    v = float(stale.sum() / ok.sum())
    return {"value": v, "limit": spec["base"], "first_t": _first(c, stale) if v > spec["base"] else None,
            "cond": f"старых строк {int(stale.sum())} из {int(ok.sum())}", "series": {"t": c["t"], "s2_tof_age": a}}


def t_2_5(c, meta, cfg, spec):
    n = _n_tof(c)
    if n == 0 or "s1_tof0" not in c:
        return None
    seen1 = [bool((~np.isnan(c[f"s1_tof{i}"])).any()) for i in range(n)]
    seen2 = [bool((~np.isnan(c[f"s2_tof{i}"])).any()) for i in range(n)]
    if not any(seen1) and not any(seen2):
        return None
    lost = [i for i in range(n) if seen1[i] != seen2[i] or not seen1[i]]
    return {"value": float(len(lost)), "limit": float(spec["base"]),
            "first_t": float(c["t"][0]) if lost else None,
            "cond": f"не дошли каналы {lost}" if lost else f"все {n} каналов на местах",
            "series": {"t": c["t"][:1], "lost": np.array([len(lost)])}}


def t_4_4(c, meta, cfg, spec):
    thr = float(yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["down"]["floor_guard"]["height_m"])
    low = np.isfinite(c["height"]) & (c["height"] < thr - spec["margin_m"]) & np.isfinite(c["roll_cmd"])
    if low.sum() < cfg["rest"]["min_rows"]:
        return None
    tilt = np.maximum(np.abs(c["roll_cmd"]), np.abs(c["pitch_cmd"]))
    v = float(np.max(tilt[low]))
    return {"value": v, "limit": spec["base"], "first_t": _first(c, low & (tilt > spec["base"])),
            "cond": f"строк ниже {thr - spec['margin_m']:.2f} м: {int(low.sum())}",
            "series": {"t": c["t"][low], "tilt_cmd": tilt[low], "height": c["height"][low]}}


def t_1_3(c, meta, cfg, spec):
    m = rest_mask(c, cfg)
    if m.sum() < cfg["rest"]["min_rows"]:
        return None
    norm = np.sqrt(c["s1_acc_x"] ** 2 + c["s1_acc_y"] ** 2 + c["s1_acc_z"] ** 2)
    err = np.maximum.reduce([np.abs(norm - 9.80665), np.abs(c["s1_acc_x"]), np.abs(c["s1_acc_y"])])
    v = float(np.nanmedian(err[m]))
    return {"value": v, "limit": spec["base"], "first_t": _first(c, m & (err > spec["base"])) if v > spec["base"] else None,
            "cond": f"|a| в покое {float(np.nanmedian(norm[m])):.3f}", "series": {"t": c["t"][m], "acc_err": err[m]}}


def t_1_5(c, meta, cfg, spec):
    tilt = np.degrees(np.maximum(np.abs(c["roll_gt"]), np.abs(c["pitch_gt"])))
    m = (c["z"] > cfg["z_rest_m"] + 0.25) & (tilt < 2.0) & np.isfinite(c["s1_down"])
    if m.sum() < cfg["rest"]["min_rows"]:
        return None
    d = c["s1_down"] - c["z"]                              # постоянная: высота установки датчика
    off = float(np.median(d[m]))
    err = np.abs(d - off)
    lim = spec["base"] + np.abs(c["vz_gt"]) * (np.nan_to_num(c["s1_down_age"]) + spec.get("rate", 0.0))
    i = int(np.argmax(np.where(m, err - lim, -np.inf)))
    return {"value": float(err[i]), "limit": float(lim[i]), "first_t": _first(c, m & (err > lim)),
            "cond": f"дальность − z = {off:+.3f} м; худший момент при vz {c['vz_gt'][i]:+.2f} м/с",
            "series": {"t": c["t"][m], "down_minus_z": d[m], "limit": lim[m]}}


def _frame_diff(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Расхождение b с a сверх того, что объясняется соседним кадром датчика.
    Два слоя пишутся в один такт записи (50 мс), но отсчёт у них может быть из соседних кадров
    (33 мс). Поэтому из |b − a| вычитается размах a за соседние такты: если сам луч за это время
    изменился на X (поворот, перескок через угол комнаты), расхождение до X — не ошибка.
    Замер 29.12, поворот 0.5 рад/с: без поправки 2.1 и 4.1 красные (до 9 см на углах).
    inf против inf — совпадение; inf против числа — расхождение, если рядом в a не было inf;
    nan — нет данных."""
    big = 1e6                                                   # inf как «очень далеко» для размаха
    af, bf = np.where(np.isinf(a), big, a), np.where(np.isinf(b), big, b)
    stack = np.vstack([np.concatenate([af[:1], af[:-1]]), af, np.concatenate([af[1:], af[-1:]])])
    with np.errstate(invalid="ignore", all="ignore"):
        span = np.nanmax(stack, axis=0) - np.nanmin(stack, axis=0)
        d = np.clip(np.abs(bf - af) - span, 0.0, None)
    d[d > big / 2] = np.inf
    d[np.isnan(a) | np.isnan(b)] = np.nan
    return d


def t_2_1(c, meta, cfg, spec):
    n = _n_tof(c)
    if n == 0 or "s1_tof0" not in c:
        return None
    worst, wi, first, ser = 0.0, 0, None, {"t": c["t"]}
    for i in range(n):
        a, b = c[f"s1_tof{i}"], c[f"s2_tof{i}"]
        d = _frame_diff(a, b)
        ser[f"d{i}"] = d
        if np.all(np.isnan(d)):
            return None
        m = float(np.nanmax(d))
        if m > worst:
            worst, wi = m, i
        f = _first(c, np.nan_to_num(d, nan=0.0) > spec["base"])
        first = f if first is None or (f is not None and f < first) else first
    return {"value": worst, "limit": spec["base"], "first_t": first, "cond": f"худший канал {wi} из {n}", "series": ser}


def t_2_1i(c, meta, cfg, spec):
    m = rest_mask(c, cfg)
    if m.sum() < cfg["rest"]["min_rows"]:
        return None
    # оси: s1 — вперёд/вправо/вниз, s2 — вперёд/влево/вверх
    d = np.maximum.reduce([np.abs(c["s2_gyro_x"] - c["s1_gyro_x"]), np.abs(c["s2_gyro_y"] + c["s1_gyro_y"]),
                           np.abs(c["s2_gyro_z"] + c["s1_gyro_z"])])
    v = float(np.nanmedian(d[m]))
    return {"value": v, "limit": spec["base"], "first_t": _first(c, m & (d > spec["base"])) if v > spec["base"] else None,
            "cond": f"строк покоя {int(m.sum())}", "series": {"t": c["t"][m], "gyro_diff": d[m]}}


def t_2_3(c, meta, cfg, spec):
    ages = {"s1_tof_age": spec["base"], "s2_tof_age": spec["base"], "tof_age": spec["base"],
            "s1_imu_age": spec["imu_base"]}
    worst, name, first, ser, q95 = -1.0, "", None, {"t": c["t"]}, {}
    for k, lim in ages.items():
        a = c[k]
        if np.all(np.isnan(a)):
            return None
        ser[k] = a
        q95[k] = float(np.nanpercentile(a, 95))
        if q95[k] / lim > worst:                               # худший — по доле своего допуска
            worst, name = q95[k] / lim, k
        f = _first(c, np.nan_to_num(a) > lim) if q95[k] > lim else None
        first = f if first is None or (f is not None and f < first) else first
    return {"value": q95[name], "limit": ages[name], "first_t": first,      # возраст и допуск худшего потока
            "cond": "95-й процентиль; худший поток " + name + "; все: "
                    + ", ".join(f"{k} {v * 1000:.0f} мс" for k, v in q95.items()), "series": ser}


def _tof_noise() -> dict:
    return yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["tof"]


def t_4_1(c, meta, cfg, spec):
    tof = _tof_noise()
    nz, rmax, n = tof["noise"], float(tof["range_max_m"]), _n_tof(c)
    first, drops, total, outs, worst, wi, ser = None, 0, 0, 0, 0.0, 0, {"t": c["t"]}
    for i in range(n):
        raw, ring = c[f"s2_tof{i}"], c[f"tof{i}"]
        ok = np.isfinite(raw) & (raw < rmax - 0.15) & np.isfinite(ring)     # у предела дальности не сверяем
        if not ok.any():
            continue
        drop = ok & (ring >= rmax - 1e-6)                                    # пропуск замера по модели
        use = ok & ~drop
        lim = spec["base"] + spec["rate"] * np.maximum(nz["sigma_floor_m"], nz["sigma_frac"] * raw)
        diff = np.nan_to_num(_frame_diff(raw, ring), nan=0.0, posinf=0.0)
        out = use & (diff > lim)
        drops, total, outs = drops + int(drop.sum()), total + int(use.sum()), outs + int(out.sum())
        ser[f"d{i}"] = np.where(use, diff, np.nan)
        if use.any() and float(diff[use].max()) > worst:
            worst, wi = float(diff[use].max()), i
        f = _first(c, out)
        first = f if first is None or (f is not None and f < first) else first
    if total == 0:
        return None
    dshare, oshare = drops / (total + drops), outs / total
    if dshare > spec["dropout_share_max"]:
        return {"value": dshare, "limit": spec["dropout_share_max"], "first_t": float(c["t"][0]),
                "cond": f"доля пропусков замера в кольце {dshare:.1%}", "series": ser}
    return {"value": oshare, "limit": spec["outlier_share_max"],
            "first_t": first if oshare > spec["outlier_share_max"] else None,
            "cond": f"доля отсчётов за 3 СКО шума: {outs} из {total}; худшее {worst:.3f} м на луче {wi}; "
                    f"пропусков замера {dshare:.1%}", "series": ser}


def t_4_3(c, meta, cfg, spec):
    ok = np.isfinite(c["s2_down"]) & np.isfinite(c["height"]) & (c["z"] > cfg["z_rest_m"] + 0.25)
    if ok.sum() < cfg["rest"]["min_rows"]:
        return None
    d = np.abs(c["height"] - c["s2_down"])
    v = float(np.nanpercentile(d[ok], 95))
    return {"value": v, "limit": spec["base"], "first_t": _first(c, ok & (d > spec["base"])) if v > spec["base"] else None,
            "cond": "95-й процентиль в полёте", "series": {"t": c["t"][ok], "height_minus_down": (c["height"] - c["s2_down"])[ok]}}


# ── лучи против геометрии мира (1.4, 1.6, 4.2): расчёт дальности по позе истины ──
_GEOM_CACHE: dict = {}


def _surfaces(meta: dict):
    """Отрезки и окружности мира записи (<мир>.geometry.yaml); нет файла — None (тест «нет данных»)."""
    world = meta.get("world")
    if world not in _GEOM_CACHE:
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "worm_truth", SIM / "src" / "drone_sim" / "drone_sim" / "worm_truth.py")
        wt = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(wt)
        _GEOM_CACHE["wt"] = wt
        g = wt.find_geometry(world, roots=[SIM / "src" / "drone_sim" / "worlds"])
        _GEOM_CACHE[world] = wt.load_surfaces(g) if g else None
    return _GEOM_CACHE[world]


def _ray_dist(org: np.ndarray, dirs: np.ndarray, segs: np.ndarray, circ: np.ndarray) -> np.ndarray:
    """Дальности лучей (R, 2)+(R, 2, единичные) до ближайшей поверхности; нет пересечения — inf.
    Окружность — стена: луч изнутри (круглая комната) и снаружи (колонна)."""
    ox, oy, dx, dy = org[:, :1], org[:, 1:2], dirs[:, :1], dirs[:, 1:2]
    best = np.full(len(org), np.inf)
    if len(segs):
        ax, ay = segs[None, :, 0], segs[None, :, 1]
        sx, sy = segs[None, :, 2] - ax, segs[None, :, 3] - ay
        den = dx * sy - dy * sx
        ok = np.abs(den) > 1e-12
        den = np.where(ok, den, 1.0)
        t = ((ax - ox) * sy - (ay - oy) * sx) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
        best = np.where(ok & (t > 0) & (u >= 0) & (u <= 1), t, np.inf).min(axis=1)
    if len(circ):
        cx, cy, r = circ[None, :, 0] - ox, circ[None, :, 1] - oy, circ[None, :, 2]
        b = cx * dx + cy * dy
        disc = b * b - (cx * cx + cy * cy - r * r)
        sq = np.sqrt(np.where(disc >= 0, disc, 0.0))
        near, far = b - sq, b + sq
        tc = np.where(disc >= 0, np.where(near > 0, near, np.where(far > 0, far, np.inf)), np.inf)
        best = np.minimum(best, tc.min(axis=1))
    return best


def _tm():
    """drone_sim/tof_model.py по пути (без установки пакета): cone_reduce, beam_mount — один код со стендом."""
    if "tm" not in _GEOM_CACHE:
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "tof_model", SIM / "src" / "drone_sim" / "drone_sim" / "tof_model.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules["tof_model"] = mod                 # @dataclass ищет свой модуль в sys.modules
        spec.loader.exec_module(mod)
        _GEOM_CACHE["tm"] = mod
    return _GEOM_CACHE["tm"]


def cone_model_of(meta: dict) -> str:
    """Модель конуса эпизода: meta.beam_mount.cone_model; записи до TASK-205 — min (иной тогда не было)."""
    return ((meta.get("beam_mount") or {}).get("cone_model")) or "min"


def _mount(meta: dict) -> dict:
    """Установки лучей: из meta эпизода (S-S1), для старых записей — из текущих конфигов стенда."""
    bm = meta.get("beam_mount")
    if bm:
        return bm
    tof = _tof_noise()
    geo = yaml.safe_load((SIM / "config" / "drone_geometry.yaml").read_text())["geometry"]
    half, nr = float(tof["fov_deg"]) / 2.0, int(tof["rays"])
    offs = list(np.linspace(-half, half, nr)) if nr > 1 else [0.0]
    return {"angles_deg": meta.get("tof_angles_deg") or tof["angles_deg"], "ring_r_m": float(geo["sensor_ring_r"]),
            "z_m": 0.0, "pitch_deg": 0.0, "ray_offsets_deg": offs, "range_max_m": float(tof["range_max_m"]),
            "cone_model": "min"}


def _pose_at(c: dict, age: np.ndarray) -> tuple:
    """Поза истины на момент t − age (линейная интерполяция; курс — по развёрнутому углу)."""
    t = c["t"]
    tq = t - age
    yaw = np.unwrap(c["yaw"])

    def f(col):
        return np.interp(tq, t, col)
    return f(c["x"]), f(c["y"]), f(c["z"]) if "z" in c else np.zeros_like(t), f(yaw), \
        f(c["roll_gt"]), f(c["pitch_gt"])


def expected_rays(c: dict, meta: dict, segs, circ, age_col: str | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Дальность КАЖДОГО луча конуса каждого датчика по геометрии мира из позы истины на момент
    замера: (N строк, n датчиков, rays) и углы лучей от оси, рад. Начало луча — на кольце; луч
    наклонён вместе с дроном, стены вертикальные — дальность = горизонтальная / доля горизонтали."""
    bm = _mount(meta)
    ring_r = float(bm["ring_r_m"])
    offs = np.radians(np.asarray(bm["ray_offsets_deg"], float))
    angles = np.radians(np.asarray(bm["angles_deg"], float))
    t = c["t"]
    age = np.nan_to_num(c[age_col]) if age_col and age_col in c else np.zeros_like(t)
    x, y, _, yaw, roll, pitch = _pose_at(c, age)
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    cy_, sy_ = np.cos(yaw), np.sin(yaw)
    out = np.full((len(t), len(angles), len(offs)), np.inf)
    for k, a in enumerate(angles):
        ox, oy = ring_r * math.cos(a), ring_r * math.sin(a)      # начало луча в системе дрона
        org = np.stack([x + cy_ * ox - sy_ * oy, y + sy_ * ox + cy_ * oy], axis=1)
        for j, da in enumerate(offs):
            bx, by = math.cos(a + da), math.sin(a + da)
            # вектор луча в осях, выровненных по вертикали (курс дрона, без крена/тангажа): R_y(p) R_x(r)
            hx = cp * bx + sp * sr * by
            hy = cr * by
            h = np.hypot(hx, hy)
            dirs = np.stack([(cy_ * hx - sy_ * hy) / h, (sy_ * hx + cy_ * hy) / h], axis=1)
            out[:, k, j] = _ray_dist(org, dirs, segs, circ) / h
    return out, offs


def expected_beams(c: dict, meta: dict, segs, circ, age_col: str | None = None,
                   cone_model: str | None = None) -> np.ndarray:
    """Что должен показать каждый датчик, (N строк, n датчиков): лучи конуса по геометрии,
    свёрнутые моделью конуса эпизода (cone_reduce из drone_sim/tof_model.py — тот же код, что на
    стенде и в быстрой среде). cone_model — переопределить модель (по умолчанию — из meta)."""
    rays, offs = expected_rays(c, meta, segs, circ, age_col)
    return reduce_expected(rays, offs, cone_model or cone_model_of(meta), meta)


def reduce_expected(rays: np.ndarray, offs: np.ndarray, model: str, meta: dict) -> np.ndarray:
    """Свёртка ожидаемых лучей как у датчика: луч дальше range_max не отражается (inf) — в среднее
    weighted_mean он не входит (иначе расчёт «видит» стену, которой датчик не видит)."""
    rmax = float(_mount(meta).get("range_max_m") or _tof_noise()["range_max_m"])
    return np.asarray(_tm().cone_reduce(np.where(rays > rmax, np.inf, rays), offs, model), float)


def beam_points(c: dict, meta: dict, source: str = "ring", tilt: str = "gt") -> np.ndarray:
    """Точки лучей по записи и meta эпизода (S-S1), без кода стенда: (N, n, 3) в осях мира; нет
    отражения или нет отсчёта — nan. source: ring — кольцо tof* (С4, возраст tof_age), s1 — каналы
    Gazebo s1_tof* (возраст s1_tof_age). tilt: gt — крен/тангаж истины, imu — автопилота (С3).
    Поза — на момент замера луча (t − возраст), правило — meta.beam_mount.tilt_at_beam."""
    bm = _mount(meta)
    pre, age_col = ("", "tof_age") if source == "ring" else ("s1_", "s1_tof_age")
    n = len(bm["angles_deg"])
    t = c["t"]
    age = np.nan_to_num(c[age_col]) if age_col in c else np.zeros_like(t)
    x, y, z, yaw, roll, pitch = _pose_at(c, age)
    if tilt == "imu":
        roll, pitch = np.interp(t - age, t, c["roll_imu"]), np.interp(t - age, t, c["pitch_imu"])
    rmax = float(bm.get("range_max_m", 2.0))
    cr, sr, cp, sp, cy_, sy_ = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)

    def rot(vx, vy, vz):                                   # R = Rz(yaw)·Ry(pitch)·Rx(roll)
        y1, z1 = cr * vy - sr * vz, sr * vy + cr * vz      # Rx
        x2, z2 = cp * vx + sp * z1, -sp * vx + cp * z1     # Ry
        return cy_ * x2 - sy_ * y1, sy_ * x2 + cy_ * y1, z2
    out = np.full((len(t), n, 3), np.nan)
    zm = float(bm.get("z_m") or 0.0)
    for k, a in enumerate(np.radians(np.asarray(bm["angles_deg"], float))):
        d = c[f"{pre}tof{k}"].astype(float)
        ok = np.isfinite(d) & (d < rmax - 1e-6) if source == "ring" else np.isfinite(d)
        ox, oy, oz = rot(np.full_like(t, float(bm["ring_r_m"]) * math.cos(a)),
                         np.full_like(t, float(bm["ring_r_m"]) * math.sin(a)), np.full_like(t, zm))
        dx, dy, dz = rot(np.full_like(t, math.cos(a)), np.full_like(t, math.sin(a)), np.zeros_like(t))
        out[:, k, 0] = np.where(ok, x + ox + d * dx, np.nan)
        out[:, k, 1] = np.where(ok, y + oy + d * dy, np.nan)
        out[:, k, 2] = np.where(ok, z + oz + d * dz, np.nan)
    return out


def t_1_4(c, meta, cfg, spec):
    """Каждый луч С1 против расчёта по геометрии: систематическое смещение (медиана) по лучу
    и доля выбросов за шум датчика Gazebo; у предела дальности и у угла конуса не сверяем."""
    g = _surfaces(meta)
    if g is None:
        return None
    n = _n_s1_tof(c)
    tilt = np.degrees(np.maximum(np.abs(c["roll_gt"]), np.abs(c["pitch_gt"])))
    exp = expected_beams(c, meta, *g, age_col="s1_tof_age")
    rmax = float(_tof_noise()["range_max_m"])
    worst, wi, first, outs, total, ser = 0.0, 0, None, 0, 0, {"t": c["t"]}
    tilted = float(np.mean(tilt >= spec["tilt_max_deg"])) if len(tilt) else 0.0
    for i in range(n):
        raw = c[f"s1_tof{i}"]
        ok = np.isfinite(raw) & np.isfinite(exp[:, i]) & (exp[:, i] < rmax - spec["edge_m"]) & (tilt < spec["tilt_max_deg"])
        with np.errstate(invalid="ignore"):                        # inf − inf там, где ok = False
            d = raw - exp[:, i]
        ser[f"d{i}"] = np.where(ok, d, np.nan)
        if ok.sum() < cfg["rest"]["min_rows"]:
            continue
        lim = np.where(exp[:, i] <= spec["far_from_m"], spec["base"], spec["base_far"])
        bias = float(np.abs(np.median(d[ok])))                  # систематическое смещение луча
        if bias > worst:
            worst, wi = bias, i
        out = ok & (np.abs(d) > lim + spec["outlier_m"])
        outs, total = outs + int(out.sum()), total + int(ok.sum())
        f = _first(c, out)
        first = f if first is None or (f is not None and f < first) else first
    if total == 0:
        return None
    share = outs / total
    if share > spec["outlier_share_max"]:
        return {"value": share, "limit": spec["outlier_share_max"], "first_t": first,
                "cond": f"доля отсчётов дальше допуска + {spec['outlier_m']} м: {outs} из {total}; шагов вне "
                        f"сверки по наклону — {tilted:.1%}", "series": ser}
    return {"value": worst, "limit": spec["base"], "first_t": first if worst > spec["base"] else None,
            "cond": f"медиана |С1 − расчёт| худшего луча {wi}; выбросов {outs} из {total}; шагов вне сверки "
                    f"по наклону ≥ {spec['tilt_max_deg']:g}° — {tilted:.1%}", "series": ser}


def t_1_6(c, meta, cfg, spec):
    """«Нет отражения» честное: число вне [range_min, range_max] — красный; там, где по геометрии
    стены в пределе нет, датчик Gazebo обязан дать «нет» (inf), а не число."""
    n = _n_s1_tof(c)
    tof = _tof_noise()
    rmin, rmax = float(tof["range_min_m"]), float(tof["range_max_m"])
    g = _surfaces(meta)
    # «стены в пределе нет» — геометрия, не модель конуса: ближайший луч конуса дальше предела + запас
    exp = expected_rays(c, meta, *g, age_col="s1_tof_age")[0].min(axis=2) if g is not None else None
    bad = np.zeros(len(c["t"]), bool)
    checked, nbad, ghost = 0, 0, 0
    for i in range(n):
        raw = c[f"s1_tof{i}"]
        have, fin = ~np.isnan(raw), np.isfinite(raw)            # inf — честное «нет», nan — отсчёта нет
        b = fin & ((raw < rmin - 1e-6) | (raw > rmax + 1e-6))   # число вне пределов датчика
        if exp is not None:                                     # стены в пределе нет, а число есть
            g_ = have & fin & (exp[:, i] > rmax + spec["margin_m"])
            ghost += int(g_.sum())
            b |= g_
        checked += int(have.sum())
        nbad += int(b.sum())
        bad |= b
    if checked == 0:
        return None
    return {"value": float(nbad), "limit": 0.0, "first_t": _first(c, bad),
            "cond": f"чисел вне [{rmin}, {rmax}] м или «эхо» без стены в пределе: {nbad} "
                    f"(из них без стены {ghost}); геометрия {'есть' if exp is not None else 'нет — только пределы'}",
            "series": {"t": c["t"], "bad": bad.astype(float)}}


def t_4_2(c, meta, cfg, spec):
    """Порядок лучей физически верен: когда стена близко, ближайший по кольцу С4 луч = ближайший
    по расчёту из истины (левый борт — 90°, нос — 0°, правый — 270°). Доля несовпадений."""
    g = _surfaces(meta)
    if g is None:
        return None
    n = _n_tof(c)
    ring = np.stack([c[f"tof{i}"] for i in range(n)], axis=1)
    exp = expected_beams(c, meta, *g, age_col="tof_age")
    tilt = np.degrees(np.maximum(np.abs(c["roll_gt"]), np.abs(c["pitch_gt"])))
    se = np.sort(exp, axis=1)
    # однозначно: ближайшая стена близко и второй луч заметно дальше (не угол, не две стены)
    ok = ((se[:, 0] < spec["near_m"]) & (se[:, 1] > se[:, 0] * spec["gap_ratio"]) & (tilt < spec["tilt_max_deg"])
          & ~np.any(np.isnan(ring), axis=1))
    if ok.sum() < cfg["rest"]["min_rows"]:
        return None
    want, got = np.argmin(exp, axis=1), np.argmin(np.where(np.isfinite(ring), ring, np.inf), axis=1)
    miss = ok & (want != got)
    share = float(miss.sum() / ok.sum())
    pairs = {}
    for w_, g_ in zip(want[miss], got[miss]):
        pairs[(int(w_), int(g_))] = pairs.get((int(w_), int(g_)), 0) + 1
    top = ", ".join(f"ждал {a} → ближний {b}: {k}" for (a, b), k in sorted(pairs.items(), key=lambda kv: -kv[1])[:3])
    return {"value": share, "limit": spec["miss_share_max"],
            "first_t": _first(c, miss) if share > spec["miss_share_max"] else None,
            "cond": f"строк со стеной ближе {spec['near_m']} м: {int(ok.sum())}" + (f"; {top}" if top else ""),
            "series": {"t": c["t"][ok], "want": want[ok].astype(float), "got": got[ok].astype(float)}}


def t_4_5(c, meta, cfg, spec):
    """Точка луча (S-S1) лежит на стене: точка кольца С4, восстановленная по meta.beam_mount и позе
    истины на момент замера, отстоит от ближайшей стены не больше, чем шум датчика (3 СКО + смещение)
    плюс сдвиг модели конуса от оси (min — ближе оси на косой стене, weighted_mean — около оси).
    Значение — доля точек вне допуска; в условиях — медианы отступа и сдвига конуса."""
    g = _surfaces(meta)
    if g is None:
        return None
    segs, circ = g
    wt = _GEOM_CACHE["wt"]
    model = cone_model_of(meta)
    tof = _tof_noise()
    nz, rmax = tof["noise"], float(tof["range_max_m"])
    rays, offs = expected_rays(c, meta, segs, circ, age_col="tof_age")
    exp = reduce_expected(rays, offs, model, meta)
    axis = rays[:, :, int(np.argmin(np.abs(offs)))]               # луч по оси датчика
    pts = beam_points(c, meta, "ring", "gt")
    tilt = np.degrees(np.maximum(np.abs(c["roll_gt"]), np.abs(c["pitch_gt"])))
    n = pts.shape[1]
    out = np.zeros(len(c["t"]), bool)
    dist_all, bias_all, exc_all, total, bad = [], [], [], 0, 0
    for i in range(n):
        ok = (np.isfinite(pts[:, i, 0]) & np.isfinite(axis[:, i]) & (axis[:, i] < rmax - spec["edge_m"])
              & (exp[:, i] < rmax - spec["edge_m"]) & (tilt < spec["tilt_max_deg"]))
        if not ok.any():
            continue
        d = np.full(len(c["t"]), np.nan)
        d[ok] = wt.wall_clearance(pts[ok, i, :2], segs, circ)
        r = c[f"tof{i}"]
        sig = np.maximum(float(nz["sigma_floor_m"]), float(nz["sigma_frac"]) * np.nan_to_num(r))
        with np.errstate(invalid="ignore"):                        # inf − inf там, где ok = False
            cone = np.abs(axis[:, i] - exp[:, i])                  # где модель конуса ставит точку от оси
        lim = spec["base"] + float(nz["bias_max_m"]) + spec["k_sigma"] * sig + cone
        o = ok & (d > lim)
        out |= o
        total, bad = total + int(ok.sum()), bad + int(o.sum())
        dist_all.append(d[ok])
        bias_all.append(cone[ok])
        exc_all.append(d[ok] - cone[ok])
    if total == 0:
        return None
    share = bad / total
    dm, bm_ = float(np.median(np.concatenate(dist_all))), float(np.median(np.concatenate(bias_all)))
    exc = float(np.median(np.concatenate(exc_all)))
    if exc > spec["median_excess_max"]:      # систематика: точки стоят не там, где их ставит модель конуса
        return {"value": exc, "limit": spec["median_excess_max"], "first_t": _first(c, out) or float(c["t"][0]),
                "cond": f"модель конуса {model}: медиана отступа точки от стены {dm * 100:.1f} см, а модель даёт "
                        f"{bm_ * 100:.1f} см — систематический сдвиг {exc * 100:.1f} см (модель конуса не та?)",
                "series": {"t": c["t"], "out": out.astype(float)}}
    return {"value": share, "limit": spec["outlier_share_max"],
            "first_t": _first(c, out) if share > spec["outlier_share_max"] else None,
            "cond": f"модель конуса {model}; точек {total}, вне стены ± допуск {bad}; медиана отступа точки "
                    f"от стены {dm * 100:.1f} см, медиана сдвига конуса от оси {bm_ * 100:.1f} см",
            "series": {"t": c["t"], "out": out.astype(float)}}


def _drift(meta):
    """Колонки расчёта увода эпизода (drift_ep_NNN.csv) — или None, если расчёт по записи не делали."""
    c = Path(meta.get("_csv", ""))
    p = c.with_name(f"drift_{c.stem}.csv")
    if not p.is_file():
        return None
    d, _ = load_episode(p)
    return d if len(d.get("t", [])) else None


def _g3(d) -> str:
    """Подпись варианта расчёта: ключ drift.tilt_predict из колонки drift_ep (нет колонки — расчёт до Г3)."""
    v = d.get("tilt_predict")
    return "Г3 выкл" if v is None or not v[0] else "Г3 вкл"


def t_5_1(c, meta, cfg, spec):
    """Увод против истины: медиана ошибки положения (место → дрон, оси корпуса)."""
    d = _drift(meta)
    if d is None or len(d["t"]) < cfg["rest"]["min_rows"]:
        return None
    e = np.hypot(d["drift_dx"] - d["true_dx"], d["drift_dy"] - d["true_dy"])
    ea = np.degrees(np.abs(wrap(d["drift_dpsi"] - d["true_dpsi"])))
    v = float(np.median(e))
    return {"value": v, "limit": spec["base"], "first_t": _first(d, e > spec["base"]),
            "cond": f"{_g3(d)}; строк {len(e)}; курс {np.median(ea):.2f}°, скорость "
                    f"{np.median(np.hypot(d['drift_vx'] - d['true_vx'], d['drift_vy'] - d['true_vy'])) * 100:.1f} см/с (медианы)",
            "series": {"t": d["t"], "err_pos": e, "err_yaw_deg": ea}}


def t_5_2(c, meta, cfg, spec):
    """Доверие честное: доля строк, где ошибка по оси больше k·σ этой оси (положение x, y и курс)."""
    d = _drift(meta)
    if d is None or len(d["t"]) < cfg["rest"]["min_rows"]:
        return None
    k = spec["k_sigma"]
    z = np.c_[np.abs(d["drift_dx"] - d["true_dx"]) / d["drift_sigma_x"],
              np.abs(d["drift_dy"] - d["true_dy"]) / d["drift_sigma_y"],
              np.abs(wrap(d["drift_dpsi"] - d["true_dpsi"])) / d["drift_sigma_psi"]]
    out = (z > k).any(1)
    return {"value": float(out.mean()), "limit": spec["base"], "first_t": _first(d, out),
            "cond": f"{_g3(d)}; строк {len(out)}; |e|/σ медиана {np.median(z):.2f}",
            "series": {"t": d["t"], "z_max": z.max(1)}}


def _flight_state():
    """drone_sim/flight_state.py по пути (без установки пакета) — один код со стендом."""
    if "flight_state" not in sys.modules:
        from importlib.util import module_from_spec, spec_from_file_location
        sp = spec_from_file_location("flight_state", SIM / "src" / "drone_sim" / "drone_sim" / "flight_state.py")
        sys.modules["flight_state"] = module_from_spec(sp)
        sp.loader.exec_module(sys.modules["flight_state"])
    return sys.modules["flight_state"]


def t_5_5(c, meta, cfg, spec):
    """Состояние по борту совпадает с истинным: доля несовпавших строк. Касание стены борт не видит —
    для сверки оно считается полётом. Запись без колонок состояний — проверки нет."""
    fs = _flight_state()
    true, est = c.get("state_true"), c.get("state_est")
    if true is None or est is None:
        return None
    ok = np.isfinite(true) & np.isfinite(est)
    if ok.sum() < cfg["rest"]["min_rows"]:
        return None
    t_, e_ = np.where(true[ok] == fs.WALL, fs.FLIGHT, true[ok]), est[ok]
    bad = t_ != e_
    delays = []
    for code, name in ((fs.FALL, "падение"), (fs.ON_SIDE, "на боку")):
        if (t_ == code).any():
            start = c["t"][ok][np.argmax(t_ == code)]
            seen = (e_ == code) & (c["t"][ok] >= start - 0.2)
            delays.append(f"{name}: " + (f"{c['t'][ok][np.argmax(seen)] - start:+.2f} с" if seen.any() else "не замечено"))
    return {"value": float(bad.mean()), "limit": spec["base"], "first_t": _first({"t": c["t"][ok]}, bad),
            "cond": f"строк {int(ok.sum())}; " + ("; ".join(delays) or "падения и «на боку» не было"),
            "series": {"t": c["t"][ok], "bad": bad.astype(float)}}


def golden_est(c, fs, cfg):
    """Бортовое состояние по записи ТЕКУЩИМ кодом. Всплеск удара короче шага записи (20 Гц), поэтому
    «удар», увиденный узлом на полной частоте ИДУ, берётся из колонки state_est записи."""
    g = 9.80665
    roll, pitch = c["roll_imu"], c["pitch_imu"]
    acc = np.c_[c["acc_x"], c["acc_y"], c["acc_z"]]
    up = np.c_[-np.sin(pitch), np.cos(pitch) * np.sin(roll), np.cos(pitch) * np.cos(roll)]
    f = np.where(c["state_est"] == fs.IMPACT, cfg.impact_mps2 + 1.0, np.linalg.norm(acc, axis=1))
    a = np.linalg.norm(acc - g * up, axis=1)
    z = c["alt_z"] - c["alt_z"][np.isfinite(c["alt_z"])][:1].sum()      # первая оценка: дрон на месте старта
    tilt = np.arccos(np.clip(np.cos(roll) * np.cos(pitch), -1.0, 1.0))
    err = np.hypot(roll - np.nan_to_num(c["roll_cmd"]), pitch - np.nan_to_num(c["pitch_cmd"]))
    m, t, out = fs.FlightState(cfg, 1), c["t"], np.zeros(len(c["t"]), int)
    for i in range(len(t)):
        dt = float(t[i] - t[i - 1]) if i else 0.0
        out[i] = m.update(dt, *(np.array([v[i]]) for v in (z, tilt, err, f, a)))[0]
    return out


def golden(index: Path) -> list[str]:
    """index.yaml эталонов → список расхождений (пусто — зелёный). У записи: file, est_has, est_not,
    true_has (имена flight_state.STATES), alt_p95_max (м), floor_steps (события «перепад пола» по порядку, м; у записи
    с колонкой alt_floor_step без этого поля событий быть не должно)."""
    fs = _flight_state()
    cfg = fs.StateConfig.load(SIM / "config" / "tof_model.yaml")
    bad = []
    for r in yaml.safe_load(Path(index).read_text())["records"]:
        with (Path(index).parent / r["file"]).open() as fh:
            rows = list(csv.DictReader(fh))
        c = {k: np.array([float(x[k]) for x in rows]) for k in rows[0]}
        est = {fs.STATES[i] for i in golden_est(c, fs, cfg)}
        true = {fs.STATES[int(v)] for v in c["state_true"] if np.isfinite(v)}
        for n in r.get("est_has", []):
            if n not in est:
                bad.append(f"{r['file']}: борт не увидел «{n}»")
        for n in r.get("est_not", []):
            if n in est:
                bad.append(f"{r['file']}: ложное «{n}» на борту")
        for n in r.get("true_has", []):
            if n not in true:
                bad.append(f"{r['file']}: в истине нет «{n}»")
        if "alt_floor_step" in c:                # события «перепад пола»: ровно перечисленные в floor_steps, м
            got = [float(v) for v in c["alt_floor_step"] if np.isfinite(v)]
            want = [float(v) for v in r.get("floor_steps", [])]
            if len(got) != len(want) or any(abs(g - w) > r.get("floor_step_tol", 0.06) for g, w in zip(got, want)):
                bad.append(f"{r['file']}: перепады пола {[round(g, 3) for g in got]}, ожидались {want}")
        e = np.abs(c["alt_z"] - c["z"])
        p95 = float(np.percentile(e[np.isfinite(e)], 95))
        if p95 > r.get("alt_p95_max", np.inf):
            bad.append(f"{r['file']}: ошибка высоты p95 {p95:.2f} м больше {r['alt_p95_max']}")
    return bad


TESTS = {"5.5": t_5_5, "1.1": t_1_1, "1.2": t_1_2, "1.3": t_1_3, "1.5": t_1_5, "2.1": t_2_1, "2.1i": t_2_1i,
         "2.1r": t_2_1r, "2.2": t_2_2, "2.3": t_2_3, "2.6": t_2_6, "2.4": t_2_4, "2.5": t_2_5, "4.1": t_4_1, "4.3": t_4_3,
         "4.4": t_4_4, "1.4": t_1_4, "1.6": t_1_6, "4.2": t_4_2, "4.5": t_4_5, "0.1": t_0_1, "0.2": t_0_2, "3.1": t_3_1, "3.2": t_3_2, "3.3": t_3_3, "3.4": t_3_4, "5.1": t_5_1, "5.2": t_5_2}


def read_history(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    with path.open() as f:
        return list(csv.DictReader(f))


def soft_verdict(test: str, value: float, history: list[dict], cfg: dict) -> str | None:
    """Жёлтый по истории: вне привычного (среднее ± k·σ зелёных) или растёт trend_runs подряд."""
    runs: dict[str, float] = {}
    for h in history:                                   # худшее значение теста на прогон
        if h["test"] == test and h["verdict"] == GREEN:
            runs[h["run"]] = max(runs.get(h["run"], -math.inf), float(h["value"]))
    vals = list(runs.values())
    if len(vals) >= cfg["habit"]["min_runs"]:
        mu = float(np.mean(vals))
        sd = max(float(np.std(vals)), cfg["habit"].get("sigma_floor_share", 0.0) * abs(mu))
        if value > mu + cfg["habit"]["k_sigma"] * sd + 1e-12:
            return f"вне привычного: обычно {mu:.4g} ± {sd:.2g}"
    n = int(cfg["trend_runs"])
    seq = vals[-(n - 1):] + [value]
    if len(seq) == n and all(b > a for a, b in zip(seq, seq[1:])):
        return f"ползёт: растёт {n} прогонов подряд"
    return None


def check_record(rec_dir: Path, cfg: dict, history: list[dict],
                 files: list[Path] | None = None) -> tuple[list[dict], dict]:
    """→ строки результата (тест × эпизод) и ряды для сохранения. files — только эти эпизоды
    (отчёт серии берёт свои), по умолчанию все ep_*.csv каталога."""
    rows, series = [], {}
    for f in (sorted(files) if files is not None else sorted(p for p in rec_dir.glob("ep_*.csv") if "." not in p.stem)):  # без ep_NNN.drift.csv
        cols, meta = load_episode(f)
        if not cols or not len(cols.get("t", [])):
            continue
        for tid, fn in TESTS.items():
            spec = cfg["tests"][tid]
            base = {"episode": f.stem, "test": tid, "layer": spec["layer"], "name": spec["name"], "unit": spec["unit"]}
            try:
                r = fn(cols, meta, cfg, spec)
            except KeyError as e:                       # в записи нет колонки этого слоя
                rows.append({**base, "verdict": NODATA, "note": f"нет колонки {e}"})
                continue
            if r is None:
                rows.append({**base, "verdict": NODATA, "note": "мало строк для теста"})
                continue
            red = r["value"] > r["limit"]
            soft = None if red else soft_verdict(tid, r["value"], history, cfg)
            rows.append({**base, "verdict": RED if red else (YELLOW if soft else GREEN),
                         "value": round(r["value"], 5), "limit": round(r["limit"], 5),
                         "first_t": r["first_t"], "note": soft or r["cond"]})
            series[f"{f.stem}_{tid}"] = r["series"]
    return rows, series


def conditions(rec_dir: Path) -> dict:
    metas = [json.loads(p.read_text()) for p in sorted(rec_dir.glob("ep_*.meta.json"))]
    if not metas:
        return {}
    m0 = metas[0]
    out = {"world": m0.get("world"), "stand_sha": m0.get("code_sha"), "episodes": len(metas),
           "spawn": m0.get("spawn"), "start": m0.get("start"), "format": m0.get("format")}
    if len(metas) > 1:
        try:
            w = (time.mktime(time.strptime(metas[-1]["wall_start"], "%Y-%m-%d %H:%M:%S"))
                 - time.mktime(time.strptime(m0["wall_start"], "%Y-%m-%d %H:%M:%S")))
            out["tempo_sim_per_wall"] = round((metas[-1]["sim_t0"] - m0["sim_t0"]) / w, 3) if w > 0 else None
        except (KeyError, ValueError):
            pass
    return out


def summary(rows: list[dict]) -> list[dict]:
    """По тесту: худший вердикт по эпизодам и худшее число."""
    order = {RED: 3, YELLOW: 2, GREEN: 1, NODATA: 0}
    out = {}
    for r in rows:
        s = out.setdefault(r["test"], {"test": r["test"], "layer": r["layer"], "name": r["name"],
                                       "unit": r["unit"], "verdict": NODATA, "episodes": 0, "red": 0})
        s["episodes"] += 1
        s["red"] += r["verdict"] == RED
        if order[r["verdict"]] > order[s["verdict"]] or (
                order[r["verdict"]] == order[s["verdict"]] and r.get("value", -1) > s.get("value", -1)):
            s.update({k: r.get(k) for k in ("verdict", "value", "limit", "first_t", "note", "episode")})
    return [out[k] for k in sorted(out)]


def render(summ: list[dict], cond: dict, rec_dir: Path, rows: list[dict]) -> str:
    mark = {GREEN: "🟢", YELLOW: "🟡", RED: "🔴", NODATA: "⚪"}
    lines = [f"# Светофор по слоям: {rec_dir.name}", "",
             f"Запись: `{rec_dir}`. Условия: " + ", ".join(f"{k} = {v}" for k, v in cond.items()), "",
             "| Тест | Слой | Что | Итог | Число | Допуск | Худший эпизод, первый момент | Примечание |",
             "|---|---|---|---|---|---|---|---|"]
    for s in summ:
        val = "—" if s.get("value") is None else f"{s['value']:.4g} {s['unit']}"
        lim = "—" if s.get("limit") is None else f"{s['limit']:.4g}"
        where = "—" if s.get("episode") is None else (
            s["episode"] + ("" if s.get("first_t") is None else f", t = {s['first_t']:.2f} с"))
        lines.append(f"| {s['test']} | {s['layer']} | {s['name']} | {mark[s['verdict']]} {s['verdict']} "
                     f"({s['red']} из {s['episodes']} красных) | {val} | {lim} | {where} | {s.get('note') or ''} |")
    lines += ["", first_liar(rows)]
    return "\n".join(lines) + "\n"


def first_liar(rows: list[dict]) -> str:
    """Какой слой соврал первым: красный тест с самым ранним моментом в каждом эпизоде."""
    reds = [r for r in rows if r["verdict"] == RED and r.get("first_t") is not None]
    if not reds:
        return "Красных слоёв нет." if not any(r["verdict"] == RED for r in rows) else \
            "Красные есть, но без момента времени."
    out = []
    for ep in sorted({r["episode"] for r in reds}):
        r = min((x for x in reds if x["episode"] == ep), key=lambda x: (x["first_t"], x["test"]))
        out.append(f"**{ep}: первым соврал слой {r['layer']}** — тест {r['test']} «{r['name']}», "
                   f"t = {r['first_t']:.2f} с, {r['value']:.4g} {r['unit']} при допуске {r['limit']:.4g}.")
    return "\n".join(out) + ("\n\n_«Первым соврал» — самый ранний момент нарушения; при равных моментах — тест "
                              "с меньшим номером. Это порядок обнаружения, а не доказанная причина._")


# «первым соврал» — по самому раннему моменту нарушения; при равных моментах первым ставится тест
# с меньшим номером. Это порядок обнаружения, не доказательство причины (ревью DESKTOP-1 29.12).
ORDER_NOTE = "; «первым» — по раннему моменту, при равных — по номеру теста, не причинность"
LAYER_ORDER = ("С0", "С1", "С2", "С3", "С4", "С5", "С6", "С7")
_RANK = {RED: 3, YELLOW: 2, GREEN: 1, NODATA: 0}
_MARK = {GREEN: "🟢", YELLOW: "🟡", RED: "🔴", NODATA: "⚪"}


def _layer_key(name: str) -> tuple:
    return (LAYER_ORDER.index(name) if name in LAYER_ORDER else len(LAYER_ORDER), name)


def layers_verdict(rows: list[dict]) -> dict:
    """Строки (одного эпизода или серии) → итог по слоям для meta.json и отчёта серии:
    худший вердикт слоя, его красные тесты, первый совравший слой (по самому раннему моменту)."""
    by = {}
    for r in rows:
        s = by.setdefault(r["layer"], {"verdict": NODATA, "red_tests": []})
        if _RANK[r["verdict"]] > _RANK[s["verdict"]]:
            s["verdict"] = r["verdict"]
        if r["verdict"] == RED and r["test"] not in s["red_tests"]:
            s["red_tests"].append(r["test"])
    reds = [r for r in rows if r["verdict"] == RED]
    timed = [r for r in reds if r.get("first_t") is not None]
    first = min(timed, key=lambda x: (x["first_t"], x["test"])) if timed else (reds[0] if reds else None)
    return {"by_layer": {k: by[k] for k in sorted(by, key=_layer_key)},
            "first_liar": None if first is None else {
                "layer": first["layer"], "test": first["test"], "episode": first["episode"],
                "first_t": first.get("first_t")},
            "red": bool(reds)}


def layers_line(v: dict) -> str:
    """Итог слоёв одной строкой: «С0 🟢 · С3 🔴 3.3 · … — первым соврал С3 (тест 3.3, ep_002, t = 0.05 с)»."""
    parts = [f"{k} {_MARK[s['verdict']]}" + (" " + ",".join(s["red_tests"]) if s["red_tests"] else "")
             for k, s in v["by_layer"].items()]
    f = v["first_liar"]
    tail = "красных нет" if f is None else (
        f"первым соврал {f['layer']} (тест {f['test']}, {f['episode']}"
        + ("" if f.get("first_t") is None else f", t = {f['first_t']:.2f} с") + ")")
    return " · ".join(parts) + " — " + tail + ("" if f is None else ORDER_NOTE)


def write_meta(rec_dir: Path, rows: list[dict], run: str | None = None) -> int:
    """Ключ layers в ep_NNN.meta.json: {"sources": откуда колонки (пишет рекордер), "verdict": итог
    слоёв этого эпизода}. Старые записи (layers = только источники) переносятся в sources."""
    n = 0
    for ep in sorted({r["episode"] for r in rows}):
        mp = rec_dir / f"{ep}.meta.json"
        if not mp.is_file():
            continue
        meta = json.loads(mp.read_text())
        old = meta.get("layers")
        lay = old if isinstance(old, dict) and "sources" in old else {"sources": old}
        v = layers_verdict([r for r in rows if r["episode"] == ep])
        lay["verdict"] = {**v, "line": layers_line(v), "run": run,
                          "checked": time.strftime("%F %T")}
        meta["layers"] = lay
        mp.write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
        n += 1
    return n


def save_run(root: Path, rec_dir: Path, cfg_path: Path, rows, series, summ, cond, text: str) -> Path:
    sha = subprocess.run(["git", "-C", str(SIM), "rev-parse", "--short", "HEAD"],
                         capture_output=True, text=True).stdout.strip() or "nogit"
    run = f"{time.strftime('%Y%m%d-%H%M%S')}_{cond.get('stand_sha') or sha}"
    out = root / run
    (out / "series").mkdir(parents=True, exist_ok=True)
    (out / "result.md").write_text(text)
    (out / "result.json").write_text(json.dumps(
        {"run": run, "record": str(rec_dir), "script_sha": sha, "conditions": cond,
         "summary": summ, "rows": rows}, ensure_ascii=False, indent=2, default=str) + "\n")
    shutil.copy(cfg_path, out / "layers.yaml")
    for name, s in series.items():
        keys = list(s)
        with (out / "series" / f"{name}.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(keys)
            w.writerows(zip(*[np.asarray(s[k]).tolist() for k in keys]))
    hist = root / "history.csv"
    new = not hist.is_file()
    with hist.open("a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["run", "record", "world", "episode", "test", "layer", "value", "limit", "verdict",
                        "stand_sha", "tempo", "start", "spawn_yaw"])
        for r in rows:
            if r["verdict"] != NODATA:
                w.writerow([run, rec_dir.name, cond.get("world"), r["episode"], r["test"], r["layer"],
                            r["value"], r["limit"], r["verdict"], cond.get("stand_sha"),
                            cond.get("tempo_sim_per_wall"), cond.get("start"),
                            (cond.get("spawn") or {}).get("yaw")])
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("record", nargs="?")
    ap.add_argument("--golden", nargs="?", const="/data/drone_media/sim/worm_records/_golden/index.yaml",
                    help="проверить эталонные записи (index.yaml) текущим кодом")
    ap.add_argument("--config", default=str(SIM / "config" / "layers.yaml"))
    ap.add_argument("--debug-root", default=str(DEBUG_ROOT))
    ap.add_argument("--no-save", action="store_true", help="не писать папку прогона и историю")
    ap.add_argument("--write-meta", action="store_true",
                    help="вписать итог слоёв в ключ layers.verdict каждого ep_NNN.meta.json")
    a = ap.parse_args()
    if a.golden:
        bad = golden(Path(a.golden))
        print("\n".join(bad) if bad else "эталоны: зелёный")
        return 1 if bad else 0
    if not a.record:
        ap.error("нужна запись или --golden")
    rec_dir, cfg_path, root = Path(a.record), Path(a.config), Path(a.debug_root)
    cfg = yaml.safe_load(cfg_path.read_text())
    rows, series = check_record(rec_dir, cfg, read_history(root / "history.csv"))
    if not rows:
        print(f"в {rec_dir} нет записей эпизодов", file=sys.stderr)
        return 2
    cond = conditions(rec_dir)
    summ = summary(rows)
    text = render(summ, cond, rec_dir, rows) + "\nСлои серии: " + layers_line(layers_verdict(rows)) + "\n"
    print(text)
    out = None
    if not a.no_save:
        out = save_run(root, rec_dir, cfg_path, rows, series, summ, cond, text)
        print(f"прогон сохранён: {out}")
    if a.write_meta:
        print(f"итог слоёв вписан в meta.json: {write_meta(rec_dir, rows, out.name if out else None)} эпизодов")
    return 1 if any(s["verdict"] == RED for s in summ) else 0


if __name__ == "__main__":
    sys.exit(main())
