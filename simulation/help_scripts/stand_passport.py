#!/usr/bin/env python3
"""stand_passport.py — «паспорт стенда»: ИЗМЕРЕННЫЕ числа динамики и тракта данных.

WORM1 B1-7 (TASK-120). Каждое число в паспорте — с единицей, способом измерения и
источником. Число без замера в паспорт не пишется: вместо него строка
«не измерено: <причина>».

РЕЖИМ 1 — по записям, стенд НЕ нужен:
    stand_passport.py records \
        --logs-root /data/drone_media/sim/flight_logs/otladka \
        --bin /data/ardupilot/ArduCopter/logs/00000372.BIN [--bin …] \
        --profile krot-train-gps [--out docs/stand_passport/<дата>_<профиль>]

РЕЖИМ 2 — на живом стенде (поднять `launch.sh --krot-train`, затем):
    stand_passport.py live --profile krot-train-gps [--out …]
    (реализация — help_scripts/stand_passport_live.py; см. passport.md)

СРАВНЕНИЕ двух паспортов:
    stand_passport.py --diff <старый passport.yaml|каталог> <новый> [--threshold 0.10]

Результат: <out>/passport.yaml + passport.md + *.png.

Модель отклика (везде одна): задержка L + звено 1-го порядка (K, τ) — FOPDT; и для
сравнения 2-го порядка (K, ω, ζ) с той же задержкой — SOPDT. Подгонка по сетке
(L кратна шагу сетки времени), K — методом наименьших квадратов. В паспорт идут
обе модели с остатком rms; разрешение по времени указано рядом с каждым числом.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import math
import sys
from pathlib import Path

import numpy as np
import yaml

GRID_DT = 0.02          # шаг общей сетки времени для записей CSV, с
R2_MIN = 0.5            # подгонка с r2 ниже — в паспорт числом не идёт


# ══════════════════════════ числа с паспортом ══════════════════════════
def num(value, unit: str, method: str, source: str, **extra) -> dict:
    """Запись паспорта: число + единица + способ + источник."""
    if isinstance(value, (np.floating, float)):
        value = float(f"{float(value):.6g}")
    elif isinstance(value, np.integer):
        value = int(value)
    d = {"value": value, "unit": unit, "method": method, "source": source}
    d.update({k: (float(f"{float(v):.6g}") if isinstance(v, (float, np.floating)) else v)
              for k, v in extra.items()})
    return d


def not_measured(reason: str) -> dict:
    return {"value": None, "not_measured": reason}


# ══════════════════════════ подгонка моделей ═══════════════════════════
def _first_order(u: np.ndarray, a: float) -> np.ndarray:
    """y[k] = a·y[k-1] + (1-a)·u[k-1], y[0]=0 — точная дискретизация звена 1/(τs+1)."""
    from scipy.signal import lfilter
    return lfilter([0.0, 1.0 - a], [1.0, -a], u)


def _delay(u: np.ndarray, n: int) -> np.ndarray:
    if n <= 0:
        return u
    out = np.empty_like(u)
    out[:n] = u[0]
    out[n:] = u[:-n]
    return out


def fit_fopdt(segments: list[tuple[np.ndarray, np.ndarray]], dt_s: float,
              l_max: float = 1.2, tau_range: tuple[float, float] = (0.02, 4.0)) -> dict | None:
    """Подгонка y ≈ K·F_τ(u(t−L)) по набору отрезков (u, y) на равномерной сетке dt.

    Сетка: L = 0…l_max с шагом dt; τ — 60 значений геометрически. K — МНК (общий на все
    отрезки). Возвращает K, L, tau, rms остатка, r2, число точек, разрешение L.
    """
    segments = [(u, y) for u, y in segments if len(u) >= 10]
    if not segments or sum(float(np.sum(u * u)) for u, _ in segments) < 1e-9:
        return None
    taus = np.geomspace(tau_range[0], tau_range[1], 60)
    n_l = int(round(l_max / dt_s)) + 1
    syy = sum(float(np.dot(y, y)) for _, y in segments)
    n = sum(len(y) for _, y in segments)
    best = None
    for tau in taus:
        a = math.exp(-dt_s / tau)
        filt = [_first_order(u, a) for u, _ in segments]
        for il in range(n_l):
            sxy = sxx = 0.0
            for f, (_, y) in zip(filt, segments):
                fd = _delay(f, il)
                sxy += float(np.dot(fd, y))
                sxx += float(np.dot(fd, fd))
            if sxx < 1e-12:
                continue
            k = sxy / sxx
            sse = syy - k * sxy
            if best is None or sse < best[0]:
                best = (sse, k, il * dt_s, tau)
    sse, k, l, tau = best
    sse = max(sse, 0.0)
    mean = sum(float(np.sum(y)) for _, y in segments) / n
    sst = sum(float(np.sum((y - mean) ** 2)) for _, y in segments)
    return {"K": k, "L": l, "tau": tau, "rms": math.sqrt(sse / n),
            "r2": 1.0 - sse / sst if sst > 0 else float("nan"), "n": n, "l_resolution": dt_s}


def fit_sopdt(segments: list[tuple[np.ndarray, np.ndarray]], dt_s: float,
              l_max: float = 1.2) -> dict | None:
    """Подгонка 2-го порядка y ≈ K·ω²/(s²+2ζωs+ω²)·u(t−L). Сетка L×ω×ζ, K — МНК."""
    from scipy.signal import cont2discrete, lfilter
    segments = [(u, y) for u, y in segments if len(u) >= 10]
    if not segments or sum(float(np.sum(u * u)) for u, _ in segments) < 1e-9:
        return None
    step_l = max(1, int(round(0.04 / dt_s)))
    n_l = int(round(l_max / dt_s)) + 1
    syy = sum(float(np.dot(y, y)) for _, y in segments)
    n = sum(len(y) for _, y in segments)
    best = None
    for w in np.geomspace(0.5, 25.0, 24):
        for z in (0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.85, 1.0, 1.3, 1.8):
            bd, ad, _ = cont2discrete(([w * w], [1.0, 2 * z * w, w * w]), dt_s, method="zoh")
            filt = [lfilter(bd.ravel(), ad, u) for u, _ in segments]
            for il in range(0, n_l, step_l):
                sxy = sxx = 0.0
                for f, (_, y) in zip(filt, segments):
                    fd = _delay(f, il)
                    sxy += float(np.dot(fd, y))
                    sxx += float(np.dot(fd, fd))
                if sxx < 1e-12:
                    continue
                k = sxy / sxx
                sse = syy - k * sxy
                if best is None or sse < best[0]:
                    best = (sse, k, il * dt_s, w, z)
    sse, k, l, w, z = best
    return {"K": k, "L": l, "omega": w, "zeta": z, "rms": math.sqrt(max(sse, 0.0) / n),
            "n": n, "l_resolution": step_l * dt_s}


def response_entries(fo: dict | None, so: dict | None, unit_gain: str, how: str,
                     source: str, resolution_s: float = 0.0) -> dict:
    """Результат подгонки → записи паспорта.

    resolution_s — период исходных данных. Если подогнанные L+τ меньше него, динамика
    быстрее разрешения записи: числом не пишем, даём только верхнюю границу.
    """
    if fo is None:
        return {"fopdt": not_measured(f"нет возбуждения входа в данных ({source})")}
    if resolution_s > 0 and (fo["L"] + fo["tau"]) < resolution_s:
        return {"fopdt": not_measured(
            f"динамика быстрее разрешения записи: L+τ < {resolution_s * 1e3:.0f} мс "
            f"(данные {1 / resolution_s:.0f} Гц); усиление по МНК {fo['K']:.3g}, "
            f"r2 {fo['r2']:.2f} ({how}; {source})"),
            "lag_upper_bound": num(resolution_s, "с", "верхняя граница суммарного запаздывания "
                                   "(L+τ) = период записи; " + how, source)}
    if not fo["r2"] >= R2_MIN:
        return {"fopdt": not_measured(
            f"модель задержка+1-й порядок не описывает данные: r2={fo['r2']:.2f} < {R2_MIN} "
            f"(подгонка дала L={fo['L']:.2f}с τ={fo['tau']:.2f}с K={fo['K']:.2f} — в паспорт "
            f"не идёт) ({how}; {source})")}
    m1 = (f"{how}; модель задержка+1-й порядок, сетка L шаг {fo['l_resolution'] * 1e3:.0f} мс, "
          "K по МНК")
    out = {"fopdt": {
        "total_lag": num(fo["L"] + fo["tau"], "с", m1 + "; L+τ (устойчивее к обмену между L и τ, "
                         "чем каждое по отдельности)", source),
        "delay": num(fo["L"], "с", m1, source, resolution_s=fo["l_resolution"]),
        "time_constant": num(fo["tau"], "с", m1, source),
        "gain": num(fo["K"], unit_gain, m1, source),
        "fit_rms": num(fo["rms"], unit_gain.split("/")[0] if "/" in unit_gain else unit_gain,
                       "rms остатка модели", source),
        "fit_r2": num(fo["r2"], "—", "доля объяснённой дисперсии", source),
        "samples": num(fo["n"], "точек", "число точек подгонки", source),
    }}
    if so is not None:
        m2 = (f"{how}; модель задержка+2-й порядок, сетка L шаг {so['l_resolution'] * 1e3:.0f} мс")
        out["sopdt"] = {
            "delay": num(so["L"], "с", m2, source, resolution_s=so["l_resolution"]),
            "natural_freq": num(so["omega"], "рад/с", m2, source),
            "damping": num(so["zeta"], "—", m2, source),
            "gain": num(so["K"], unit_gain, m2, source),
            "fit_rms": num(so["rms"], unit_gain.split("/")[0] if "/" in unit_gain else unit_gain,
                           "rms остатка модели", source),
        }
    return out


# ══════════════════════════ записи CSV рекордера ═══════════════════════
def load_csv(path: Path, max_rows: int | None = None) -> np.ndarray:
    if not path.is_file() or path.stat().st_size == 0:
        return np.empty((0, 0))
    a = np.loadtxt(path, delimiter=",", skiprows=1, max_rows=max_rows, ndmin=2)
    return a


def load_events(path: Path) -> list[tuple[float, str, str]]:
    out = []
    if not path.is_file():
        return out
    with path.open() as f:
        r = csv.reader(f)
        next(r, None)
        for row in r:
            if len(row) >= 2:
                try:
                    out.append((float(row[0]), row[1], row[2] if len(row) > 2 else ""))
                except ValueError:
                    continue
    return out


def flying_segments(events: list[tuple[float, str, str]], t_end: float,
                    min_len: float = 1.0) -> list[tuple[float, float]]:
    """Отрезки полёта под управлением mux: episode_ready(1) → первое collision/reset."""
    segs = []
    t0 = None
    for t, ev, val in events:
        if ev == "episode_ready" and val.strip() in ("1", "True", "true"):
            t0 = t
        elif ev in ("collision", "episode_reset") and t0 is not None:
            if ev == "collision" and val.strip() not in ("1", "True", "true"):
                continue
            if t - t0 >= min_len:
                segs.append((t0, t))
            t0 = None
    if t0 is not None and t_end - t0 >= min_len:
        segs.append((t0, t_end))
    return segs


def reset_and_duty(events: list[tuple[float, str, str]], segs: list[tuple[float, float]],
                   t_end: float, src: str) -> dict:
    """Длительность сброса эпизода (episode_reset → episode_ready) и доля полезного полёта.
    Всё в sim-time (метки рекордера); в настенное время переводится через RTF (режим 2)."""
    durs, failed, t_reset = [], 0, None
    for t, ev, val in events:
        if ev == "episode_reset":
            t_reset = t
        elif ev == "episode_ready" and t_reset is not None:
            if val.strip() in ("1", "True", "true"):
                durs.append(t - t_reset)
            else:
                failed += 1
            t_reset = None
    resets = [t for t, ev, _ in events if ev == "episode_reset"]
    out: dict = {}
    how = "интервал episode_reset → episode_ready(1) в events.csv, sim-time"
    if durs:
        d = np.array(durs)
        out["reset_duration"] = {
            "median": num(np.median(d), "с (sim)", how + "; медиана", src, n=len(d)),
            "p05": num(np.percentile(d, 5), "с (sim)", how, src),
            "p95": num(np.percentile(d, 95), "с (sim)", how, src),
            "max": num(d.max(), "с (sim)", how, src),
            "failed": num(failed, "шт", "сбросы, закончившиеся episode_ready(0)", src),
        }
    else:
        out["reset_duration"] = {"median": not_measured(f"нет пар reset→ready ({src})")}
    if resets and segs and t_end > resets[0]:
        span = t_end - resets[0]
        fly = sum(b - a for a, b in segs if a >= resets[0])
        out["useful_flight_share"] = num(
            fly / span, "доля", "время полёта под управлением (episode_ready → первое "
            "столкновение/сброс) / время от первого episode_reset до конца записи; sim-time",
            src, flight_s=fly, span_s=span)
    else:
        out["useful_flight_share"] = not_measured(f"нет сбросов/полёта в записи ({src})")
    return out


def stream_stats(t: np.ndarray, segs: list[tuple[float, float]], name: str, source: str) -> dict:
    """Частота и джиттер потока внутри отрезков полёта (по меткам рекордера = sim-time приёма)."""
    dts = []
    for a, b in segs:
        tt = t[(t >= a) & (t <= b)]
        if len(tt) > 2:
            dts.append(np.diff(tt))
    if not dts:
        return {"rate": not_measured(f"нет данных потока {name} в отрезках полёта ({source})")}
    d = np.concatenate(dts)
    d = d[d > 0]
    how = (f"интервалы между строками {name}.csv внутри отрезков полёта; метка = sim-time "
           "приёма рекордером, квант записи 1 мс")
    if name == "cmd":
        how += ("; ⚠ строки пишутся и на cmd_vel, и на yaw_cmd — это частота СМЕСИ двух "
                "потоков, не частота команд политики")
    med = float(np.median(d))
    return {
        "rate": num(1.0 / med, "Гц", how + "; 1/медиана", source, n=int(len(d))),
        "period_median": num(med, "с", how, source),
        "period_p05": num(np.percentile(d, 5), "с", how, source),
        "period_p95": num(np.percentile(d, 95), "с", how, source),
        "period_max": num(d.max(), "с", how + "; максимум (самая длинная дыра)", source),
        "jitter_std": num(d.std(), "с", how + "; СКО интервала", source),
    }


def resample_run(cmd: np.ndarray, gt: np.ndarray, a: float, b: float,
                 pre: float = 0.0) -> dict | None:
    """Отрезок [a−pre, b] на сетке GRID_DT: команда (ZOH, до a — ноль: gate закрыт),
    истинная поза (линейно), истинная скорость (центральная разность)."""
    t = np.arange(a - pre, b, GRID_DT)
    g = gt[(gt[:, 0] >= a - pre - 0.5) & (gt[:, 0] <= b + 0.5)]
    c = cmd[(cmd[:, 0] >= a - pre - 0.5) & (cmd[:, 0] <= b + 0.5)]
    if len(t) < 20 or len(g) < 20 or len(c) < 5:
        return None
    x, y, z, yaw = (np.interp(t, g[:, 0], g[:, i]) for i in (1, 2, 3, 4))
    idx = np.clip(np.searchsorted(c[:, 0], t, side="right") - 1, 0, len(c) - 1)
    ux, uy = c[idx, 1].copy(), c[idx, 2].copy()
    ux[t < a] = 0.0
    uy[t < a] = 0.0
    return {"t": t, "x": x, "y": y, "z": z, "yaw": yaw, "ux": ux, "uy": uy,
            "vx": np.gradient(x, GRID_DT), "vy": np.gradient(y, GRID_DT)}


def analyse_csv_run(run_dir: Path, rel: str, plots: Path, max_rows: int | None,
                    wall_x: float | None) -> dict:
    """Один ран рекордера → частоты, gt↔odom, отклик команда→скорость, колебания отступа."""
    src = f"flight_logs/{rel}"
    cmd = load_csv(run_dir / "cmd.csv", max_rows)
    gt = load_csv(run_dir / "gt.csv", None if max_rows is None else max_rows * 4)
    odom = load_csv(run_dir / "odom.csv", max_rows)
    tof = load_csv(run_dir / "tof.csv", max_rows)
    events = load_events(run_dir / "events.csv")
    if cmd.size == 0 or gt.size == 0:
        return {"skipped": not_measured(f"пустые cmd.csv/gt.csv ({src})")}
    t_end = float(min(cmd[-1, 0], gt[-1, 0]))
    events = [e for e in events if e[0] <= t_end]
    segs = flying_segments(events, t_end)
    out: dict = {"flying_segments": num(len(segs), "шт", "episode_ready(1) → первое "
                                        "collision/episode_reset, длиной ≥1 с", src),
                 "flying_time": num(sum(b - a for a, b in segs), "с", "сумма длин отрезков полёта",
                                    src)}
    if max_rows is not None:
        out["truncated"] = num(max_rows, "строк cmd.csv", "прочитано только начало записи "
                               "(--max-rows)", src)
    if not segs:
        out["note"] = not_measured(f"нет отрезков полёта под mux ({src})")
        return out

    out.update(reset_and_duty(events, segs, t_end, src))

    out["streams"] = {n: stream_stats(a[:, 0], segs, n, src)
                      for n, a in (("cmd", cmd), ("tof", tof), ("odom", odom), ("gt", gt))
                      if a.size}

    # ── расхождение истинной позы (gz) и одометрии (EKF) ──
    if odom.size:
        errs, zerr = [], []
        for a, b in segs:
            o = odom[(odom[:, 0] >= a) & (odom[:, 0] <= b)]
            if len(o) < 5:
                continue
            gx, gy, gz = (np.interp(o[:, 0], gt[:, 0], gt[:, i]) for i in (1, 2, 3))
            errs.append(np.hypot(o[:, 1] - gx, o[:, 2] - gy))
            zerr.append(np.abs(o[:, 3] - gz))
        if errs:
            e, ez = np.concatenate(errs), np.concatenate(zerr)
            how = ("|odom − gt| в моменты строк odom.csv, gt линейно интерполирована; "
                   "включает задержку доставки odom (метка = приём рекордером)")
            out["gt_vs_odom"] = {
                "xy_median": num(np.median(e), "м", how, src, n=int(len(e))),
                "xy_p95": num(np.percentile(e, 95), "м", how, src),
                "xy_max": num(e.max(), "м", how, src),
                "z_median": num(np.median(ez), "м", how, src),
                "z_p95": num(np.percentile(ez, 95), "м", how, src),
            }

    # ── отклик команда скорости → истинная скорость ──
    # ⚠ cmd.csv: рекордер пишет строку И на /krot/cmd_vel_world, И на /krot/yaw_cmd, повторяя
    # последнюю скорость. Свежесть команды по файлу не видна → отклик считаем только там,
    # где команда реально меняется (летит политика); ступеньки — только по DataFlash.
    runs = [r for r in (resample_run(cmd, gt, a, b, pre=0.0) for a, b in segs) if r]
    inseg = np.zeros(len(cmd), bool)
    for a, b in segs:
        inseg |= (cmd[:, 0] >= a) & (cmd[:, 0] <= b)
    cs = cmd[inseg]
    changing = float(np.mean((np.abs(np.diff(cs[:, 1])) + np.abs(np.diff(cs[:, 2]))) > 1e-6)) \
        if len(cs) > 2 else 0.0
    out["cmd_changing_share"] = num(
        changing, "доля", "доля строк cmd.csv в полёте, где скорость отличается от предыдущей "
        "строки (0 = команда постоянна/не обновлялась)", src)
    if changing < 0.05:
        out["cmd_to_velocity"] = not_measured(
            f"команда в записи не меняется (доля {changing:.3f}) — возбуждения нет; ступеньки "
            f"этих ранов меряются по DataFlash (cmd.csv не хранит момент подачи) ({src})")
    else:
        how = ("вход — cmd.csv (мировая скорость, ZOH), выход — производная gt.csv (поза "
               f"Gazebo), сетка {GRID_DT * 1e3:.0f} мс, {len(runs)} отрезков полёта политики")
        resp = {}
        for axis, pairs in (("x", [(r["ux"], r["vx"]) for r in runs]),
                            ("y", [(r["uy"], r["vy"]) for r in runs])):
            fo = fit_fopdt(pairs, GRID_DT)
            so = fit_sopdt(pairs, GRID_DT) if fo else None
            resp[axis] = response_entries(fo, so, "(м/с)/(м/с)", how + f", ось {axis} мира", src)
        out["cmd_to_velocity"] = resp
    out["velocity_step"] = not_measured(
        "по CSV не измеряется: cmd.csv повторяет последнюю команду на каждом yaw_cmd, момент "
        f"подачи ступеньки не записан — см. dataflash.*.velocity_step ({src})")

    # ── максимальные скорости/ускорения/наклон по истинной позе ──
    trim = int(0.3 / GRID_DT)                          # без последних 0.3 с (удар/сброс)
    vv = np.concatenate([np.hypot(r["vx"], r["vy"])[:-trim] for r in runs])
    acc = np.concatenate([np.hypot(np.gradient(r["vx"], GRID_DT),
                                   np.gradient(r["vy"], GRID_DT))[:-trim] for r in runs])
    hm = (f"по производным gt.csv на сетке {GRID_DT * 1e3:.0f} мс в отрезках полёта "
          "(последние 0.3 с перед столкновением/сбросом отброшены)")
    out["envelope"] = {
        "speed_p99": num(np.percentile(vv, 99), "м/с", hm + "; 99-й перцентиль |v|", src),
        "speed_max": num(vv.max(), "м/с", hm + "; максимум |v|", src),
        "accel_p99": num(np.percentile(acc, 99), "м/с²", hm + "; 99-й перцентиль |a|", src),
        "altitude_std": num(float(np.std(np.concatenate([r["z"][50:] for r in runs
                                                         if len(r["z"]) > 60]))), "м",
                            "СКО высоты gt в полёте (без первой секунды)", src),
    }

    # ── колебания отступа от стены ──
    if wall_x is not None:
        out["standoff_oscillation"] = standoff_oscillation(runs, segs, wall_x, src, plots, rel)
    return out


def standoff_oscillation(runs: list[dict], segs, wall_x: float, src: str, plots: Path,
                         rel: str) -> dict:
    """Период и размах колебаний отступа (центр дрона → стена x=wall_x) по отрезкам полёта."""
    periods, p2p, sig, used = [], [], [], 0
    spec_acc = None
    for r, (a, _) in zip(runs, segs):
        m = r["t"] >= a + 2.0                                # без разгона
        d = np.abs(wall_x - r["x"][m])
        if len(d) < int(8.0 / GRID_DT):                      # нужно ≥ 8 с
            continue
        d = d - np.polyval(np.polyfit(np.arange(len(d)), d, 1), np.arange(len(d)))
        n = len(d)
        spec = np.abs(np.fft.rfft(d * np.hanning(n))) ** 2
        f = np.fft.rfftfreq(n, GRID_DT)
        band = (f >= 0.1) & (f <= 2.0)
        if not band.any() or spec[band].max() <= 0:
            continue
        periods.append(1.0 / f[band][np.argmax(spec[band])])
        p2p.append(float(np.percentile(d, 97.5) - np.percentile(d, 2.5)))
        sig.append(float(d.std()))
        used += 1
        fi = np.linspace(0.1, 2.0, 96)
        s = np.interp(fi, f, spec / spec[band].max())
        spec_acc = s if spec_acc is None else spec_acc + s
    if not used:
        return {"period": not_measured(f"нет отрезков полёта ≥ 10 с ({src})")}
    how = (f"отступ = |x_стены − x_gt|, x_стены={wall_x} м (arena.yaml); отрезки полёта ≥10 с, "
           f"первые 2 с отброшены, линейный тренд снят; {used} отрезков")
    _plot_spectrum(np.linspace(0.1, 2.0, 96), spec_acc / used,
                   plots / f"standoff_spectrum_{rel.replace('/', '_')}.png", rel)
    return {
        "period_median": num(np.median(periods), "с", how + "; пик спектра 0.1–2 Гц, медиана",
                             src, n=used),
        "period_p25": num(np.percentile(periods, 25), "с", how, src),
        "period_p75": num(np.percentile(periods, 75), "с", how, src),
        "swing_median": num(np.median(p2p), "м", how + "; размах 2.5–97.5 перцентиль, медиана",
                            src),
        "sigma_median": num(np.median(sig), "м", how + "; СКО, медиана", src),
    }


# ══════════════════════════ DataFlash (.BIN) ═══════════════════════════
DF_WANT = {
    "GUIP": ["TimeUS", "Type", "vX", "vY", "vZ"],
    "PSCN": ["TimeUS", "DVN", "TVN", "VN", "TAN", "AN"],
    "PSCE": ["TimeUS", "DVE", "TVE", "VE", "TAE", "AE"],
    "ATT": ["TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch"],
    "RATE": ["TimeUS", "RDes", "R", "PDes", "P", "YDes", "Y"],
    "CTUN": ["TimeUS", "ThO", "ThH", "Alt"],
}


def load_dataflash(path: Path) -> dict[str, dict[str, np.ndarray]]:
    from pymavlink import DFReader
    log = DFReader.DFReader_binary(str(path), zero_time_base=False)
    rows: dict[str, list] = {k: [] for k in DF_WANT}
    while True:
        m = log.recv_match(type=list(DF_WANT))
        if m is None:
            break
        k = m.get_type()
        rows[k].append([getattr(m, c) for c in DF_WANT[k]])
    out = {}
    for k, r in rows.items():
        a = np.array(r, float).reshape(-1, len(DF_WANT[k]))
        out[k] = {c: a[:, i] for i, c in enumerate(DF_WANT[k])}
        out[k]["t"] = out[k]["TimeUS"] * 1e-6
    return out


def _contiguous(t: np.ndarray, mask: np.ndarray, max_gap: float, min_len: float):
    """Интервалы времени, где mask истинна без разрывов > max_gap."""
    tt = t[mask]
    if len(tt) < 2:
        return []
    cuts = np.flatnonzero(np.diff(tt) > max_gap)
    starts = np.r_[0, cuts + 1]
    ends = np.r_[cuts, len(tt) - 1]
    return [(float(tt[a]), float(tt[b])) for a, b in zip(starts, ends) if tt[b] - tt[a] >= min_len]


def analyse_dataflash(path: Path, plots: Path) -> dict:
    """Один .BIN → разложение по звеньям, контур наклона, газ висения, огибающие."""
    src = f"DataFlash {path.name}"
    d = load_dataflash(path)
    if len(d["PSCN"]["t"]) < 50 or len(d["GUIP"]["t"]) < 50:
        return {"skipped": not_measured(f"нет PSCN/GUIP в логе ({src})")}
    g, pn, pe, att, rate, ctun = (d[k] for k in ("GUIP", "PSCN", "PSCE", "ATT", "RATE", "CTUN"))
    # полёт под velocity-командами: GUIP Type≠позиция и газ > 10%
    vel_cmd = g["Type"] != 2          # 2 = SubMode::Pos... фильтруем позиционные (reset hold)
    segs = _contiguous(g["t"], vel_cmd, max_gap=0.5, min_len=2.0)
    tho = lambda t: np.interp(t, ctun["t"], ctun["ThO"])     # noqa: E731
    segs = [(a, b) for a, b in segs if np.median(tho(np.linspace(a, b, 20))) > 0.1]
    rate_psc = 1.0 / float(np.median(np.diff(pn["t"])))
    if not 1.0 <= rate_psc <= 1000.0:
        return {"skipped": not_measured(
            f"PSC в логе разрежены (медианный интервал {1 / rate_psc:.0f} с) — полёта нет ({src})")}
    rate_guip = 1.0 / float(np.median(np.diff(g["t"][vel_cmd]))) if vel_cmd.sum() > 2 else 0.0
    out: dict = {
        "log_rates": {
            "GUIP": num(rate_guip, "Гц", "1/медиана интервала TimeUS (velocity-команды)", src),
            "PSC_ATT_RATE_CTUN": num(rate_psc, "Гц", "1/медиана интервала TimeUS PSCN", src),
        },
        "velocity_segments": num(len(segs), "шт", "интервалы непрерывных velocity-команд GUIP "
                                 "(разрыв ≤0.5 с, длина ≥2 с) при газе >10%", src),
    }
    if not segs:
        out["note"] = not_measured(f"нет интервалов полёта под velocity-командами ({src})")
        return out
    dt_s = 0.05                                         # сетка 20 Гц (GUIP 20 Гц, PSC 10 Гц)
    res_note = (f"сетка {dt_s * 1e3:.0f} мс; ⚠ PSC/ATT/RATE логируются {rate_psc:.0f} Гц — "
                f"разрешение по времени {1e3 / rate_psc:.0f} мс")

    def grid(a, b):
        return np.arange(a, b, dt_s)

    def zoh(t, ts, v):
        return v[np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 1)]

    chain = {"cmd_to_desired": [], "desired_to_actual": [], "cmd_to_actual": []}
    tilt = {"roll": [], "pitch": []}
    rates = {"roll_rate": [], "pitch_rate": []}
    gt_, gvx, gvy = g["t"][vel_cmd], g["vX"][vel_cmd], g["vY"][vel_cmd]
    for a, b in segs:
        t = grid(a, b)
        if len(t) < 40:
            continue
        for cmd_v, v, dv, ts in ((gvx, pn["VN"], pn["DVN"], pn["t"]),
                                 (gvy, pe["VE"], pe["DVE"], pe["t"])):
            u = zoh(t, gt_, cmd_v)
            vi, dvi = (np.interp(t, ts, x) for x in (v, dv))
            chain["cmd_to_desired"].append((u, dvi))
            chain["desired_to_actual"].append((dvi, vi))
            chain["cmd_to_actual"].append((u, vi))
        for name, des, act in (("roll", "DesRoll", "Roll"), ("pitch", "DesPitch", "Pitch")):
            tilt[name].append((np.interp(t, att["t"], att[des]), np.interp(t, att["t"], att[act])))
        for name, des, act in (("roll_rate", "RDes", "R"), ("pitch_rate", "PDes", "P")):
            rates[name].append((np.interp(t, rate["t"], rate[des]),
                                np.interp(t, rate["t"], rate[act])))

    labels = {
        "cmd_to_desired": "команда GUIP.vX/vY → желаемая после сглаживания PSCN.DVN/PSCE.DVE",
        "desired_to_actual": "желаемая PSC*.DV* → факт PSC*.V* (оценка EKF)",
        "cmd_to_actual": "команда GUIP.vX/vY → факт PSC*.V* (всё звено автопилота)",
    }
    out["velocity_chain"] = {}
    for key, pairs in chain.items():
        fo = fit_fopdt(pairs, dt_s, l_max=1.5)
        so = fit_sopdt(pairs, dt_s, l_max=1.5) if fo and key == "cmd_to_actual" else None
        out["velocity_chain"][key] = response_entries(
            fo, so, "(м/с)/(м/с)", f"{labels[key]}; оси N и E вместе, все интервалы полёта; "
            f"{res_note}", src, resolution_s=1.0 / rate_psc)
    out["tilt_loop"] = {}
    for key, pairs in {**tilt, **rates}.items():
        fo = fit_fopdt(pairs, dt_s, l_max=0.6, tau_range=(0.02, 1.5))
        unit = "град/град" if key in tilt else "(град/с)/(град/с)"
        what = ("ATT Des→факт" if key in tilt else "RATE Des→факт")
        out["tilt_loop"][key] = response_entries(fo, None, unit, f"{what} ({key}); {res_note}",
                                                 src, resolution_s=1.0 / rate_psc)

    # ── ступеньки скорости: команда 0 → const, по точному времени GUIP ──
    out["velocity_step"] = df_velocity_steps(d, vel_cmd, src, plots, path.stem)

    # ── газ висения, наклоны, ускорения ──
    def in_segs(t):
        m = np.zeros(len(t), bool)
        for a, b in segs:
            m |= (t >= a + 1.0) & (t <= b)
        return m
    mc, ma, mp = in_segs(ctun["t"]), in_segs(att["t"]), in_segs(pn["t"])
    hm = "в интервалах полёта под velocity-командами (без первой секунды)"
    env = {}
    if mc.sum() > 10:
        env["hover_throttle_ThH"] = num(np.median(ctun["ThH"][mc]), "доля 0–1",
                                        f"CTUN.ThH (оценка газа висения автопилотом), медиана {hm}",
                                        src, n=int(mc.sum()))
        env["throttle_out_median"] = num(np.median(ctun["ThO"][mc]), "доля 0–1",
                                         f"CTUN.ThO, медиана {hm}", src)
        env["throttle_out_p99"] = num(np.percentile(ctun["ThO"][mc], 99), "доля 0–1",
                                      f"CTUN.ThO, 99-й перцентиль {hm}", src)
    if ma.sum() > 10:
        tl = np.maximum(np.abs(att["Roll"][ma]), np.abs(att["Pitch"][ma]))
        td = np.maximum(np.abs(att["DesRoll"][ma]), np.abs(att["DesPitch"][ma]))
        env["tilt_actual_p99"] = num(np.percentile(tl, 99), "град",
                                     f"max(|Roll|,|Pitch|) ATT, 99-й перцентиль {hm}", src)
        env["tilt_actual_max"] = num(tl.max(), "град", f"max(|Roll|,|Pitch|) ATT, максимум {hm}",
                                     src)
        env["tilt_desired_max"] = num(td.max(), "град",
                                      f"max(|DesRoll|,|DesPitch|) ATT, максимум {hm}", src)
    if mp.sum() > 10:
        acc = np.hypot(pn["AN"][mp], pe["AE"][mp])
        tacc = np.hypot(pn["TAN"][mp], pe["TAE"][mp])
        spd = np.hypot(pn["VN"][mp], pe["VE"][mp])
        env["accel_actual_p99"] = num(np.percentile(acc, 99), "м/с²",
                                      f"|(PSCN.AN, PSCE.AE)|, 99-й перцентиль {hm}", src)
        env["accel_actual_max"] = num(acc.max(), "м/с²", f"|(AN, AE)|, максимум {hm}", src)
        env["accel_target_max"] = num(tacc.max(), "м/с²", f"|(TAN, TAE)|, максимум {hm}", src)
        env["speed_max"] = num(spd.max(), "м/с", f"|(VN, VE)|, максимум {hm}", src)
    out["envelope"] = env
    _plot_chain(d, segs, plots / f"chain_{path.stem}.png", path.name)
    return out


def df_velocity_steps(d: dict, vel_cmd: np.ndarray, src: str, plots: Path, stem: str) -> dict:
    """Ступеньки команды скорости в DataFlash: |v_cmd| 0 → const (≥0.05 м/с, держится ≥0.4 с,
    до неё ≥0.5 с нуля). Отклик — PSC*.V* вдоль команды. Время — TimeUS автопилота."""
    g, pn, pe = d["GUIP"], d["PSCN"], d["PSCE"]
    t, vx, vy = g["t"][vel_cmd], g["vX"][vel_cmd], g["vY"][vel_cmd]
    sp = np.hypot(vx, vy)
    steps = []
    i = 1
    while i < len(t) - 2:
        if sp[i] >= 0.05 and sp[i - 1] < 0.01 and (t[i] - t[i - 1]) < 0.3:
            j0 = int(np.searchsorted(t, t[i] - 0.5))
            j = i
            while j + 1 < len(t) and abs(sp[j + 1] - sp[i]) < 0.02 and (t[j + 1] - t[j]) < 0.3:
                j += 1
            hold = t[j] - t[i]
            if hold >= 0.4 and sp[j0:i].max(initial=0.0) < 0.01:
                amp = float(sp[i])
                ux, uy = vx[i] / amp, vy[i] / amp
                m = (pn["t"] >= t[i] - 1.0) & (pn["t"] <= t[j] + 0.05)
                tt = pn["t"][m] - t[i]
                v = pn["VN"][m] * ux + np.interp(pn["t"][m], pe["t"], pe["VE"]) * uy
                dv = pn["DVN"][m] * ux + np.interp(pn["t"][m], pe["t"], pe["DVE"]) * uy
                ta = pn["TAN"][m] * ux + np.interp(pn["t"][m], pe["t"], pe["TAE"]) * uy
                post = np.flatnonzero(tt >= 0)
                cut = len(tt)
                if len(post):
                    runmax = np.maximum.accumulate(v[post])
                    drop = np.flatnonzero(v[post] < runmax - 0.3 * amp)
                    if len(drop):
                        cut = post[drop[0]]            # удар о стену: дальше не отклик
                hit = cut < len(tt)
                tt, v, dv, ta = tt[:cut], v[:cut], dv[:cut], ta[:cut]
                if (tt >= 0).sum() >= 3:
                    steps.append({"amp": amp, "hold": float(tt[-1]), "t": tt, "v": v, "dv": dv,
                                  "ta": ta, "hit": hit})
            i = j + 1
        else:
            i += 1
    if not steps:
        return {"count": not_measured(f"ступенек команды скорости в логе нет ({src})")}

    def cross(s, key, level):
        post = s["t"] >= 0
        tt, y = s["t"][post], s[key][post]
        k = np.flatnonzero(y >= level * s["amp"])
        if not len(k):
            return float("nan")
        k = k[0]
        if k == 0:
            return float(tt[0])
        y0, y1 = y[k - 1], y[k]                      # линейная интерполяция между отсчётами
        return float(tt[k - 1] + (level * s["amp"] - y0) / (y1 - y0) * (tt[k] - tt[k - 1]))

    rate = 1.0 / float(np.median(np.diff(pn["t"])))
    how = (f"ступеньки команды GUIP (0 → const ≥0.05 м/с, удержание ≥0.4 с); отклик PSC*.V* "
           f"вдоль команды, лог {rate:.0f} Гц (разрешение {1e3 / rate:.0f} мс, пороги — линейной "
           "интерполяцией); t от первого ненулевого GUIP; медиана по ступенькам")
    out = {"count": num(len(steps), "шт", "число найденных ступенек", src),
           "amplitude_median": num(np.median([s["amp"] for s in steps]), "м/с",
                                   "величина команды, медиана", src),
           "hold_median": num(np.median([s["hold"] for s in steps]), "с",
                              "длина наблюдения ступеньки: до снятия команды или до удара "
                              "(факт. скорость упала на 30% команды от максимума), медиана", src),
           "ended_by_collision": num(sum(1 for s in steps if s["hit"]), "шт",
                                     "ступеньки, оборванные ударом (по падению скорости)", src)}
    for key, name in (("dv", "desired"), ("v", "actual")):
        for lvl, lab in ((0.1, "t10"), (0.5, "t50"), (0.9, "t90")):
            vals = [c for c in (cross(s, key, lvl) for s in steps) if math.isfinite(c)]
            label = f"{name}_{lab}"
            what = "желаемая DV*" if key == "dv" else "факт V*"
            out[label] = (num(np.median(vals), "с", how + f"; {what} до {int(lvl * 100)}% команды",
                              src, n=len(vals)) if vals else
                          not_measured(f"{what} не достигла {int(lvl * 100)}% за время удержания "
                                       f"команды ({src})"))
    post = [s for s in steps if (s["t"] >= 0).sum() > 3]
    if post:
        out["target_accel_plateau"] = num(
            np.median([np.max(s["ta"][s["t"] >= 0]) for s in post]), "м/с²",
            "макс. целевое ускорение PSC*.TA* вдоль команды за ступеньку, медиана — предел "
            "разгона, который задаёт сглаживание автопилота", src)
        out["actual_slew_rate"] = num(
            np.median([np.max(np.gradient(s["v"][s["t"] >= 0], s["t"][s["t"] >= 0]))
                       for s in post]), "м/с²",
            f"макс. производная факт. скорости за ступеньку (лог {rate:.0f} Гц), медиана", src)
        out["peak_velocity_ratio"] = num(
            np.median([np.max(s["v"][s["t"] >= 0]) / s["amp"] for s in post]), "доля команды",
            "макс. факт. скорость за время удержания / команда, медиана (<1 = не успел "
            "разогнаться до снятия команды или столкновения)", src)
    # FOPDT только по ступенькам (окно −1 с … конец удержания), сетка 50 мс
    dt_s = 0.05
    pairs = []
    for s in steps:
        tt = np.arange(-1.0, s["hold"], dt_s)
        if len(tt) < 10:
            continue
        pairs.append((np.where(tt >= 0, s["amp"], 0.0), np.interp(tt, s["t"], s["v"])))
    fo = fit_fopdt(pairs, dt_s, l_max=1.5)
    out["model"] = response_entries(fo, None, "(м/с)/(м/с)", how + "; подгонка по окнам ступенек "
                                    f"(сетка {dt_s * 1e3:.0f} мс)", src)
    _plot_df_steps(steps, fo, plots / f"step_{stem}.png", stem)
    return out


# ══════════════════════════ графики ════════════════════════════════════
def _mpl():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def _plot_df_steps(steps: list[dict], fo: dict | None, path: Path, title: str) -> None:
    plt = _mpl()
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    for k, s in enumerate(steps[:40]):
        ax.plot(s["t"], s["v"] / s["amp"], "C0", lw=0.9, alpha=0.6,
                label="факт V (EKF)" if k == 0 else None)
        ax.plot(s["t"], s["dv"] / s["amp"], "C1", lw=0.8, alpha=0.5,
                label="желаемая DV (после сглаживания)" if k == 0 else None)
    ax.axhline(1.0, color="k", ls="--", lw=0.8, label="команда")
    if fo:
        tt = np.arange(0, max(s["hold"] for s in steps), 0.02)
        ax.plot(tt, fo["K"] * (1 - np.exp(-np.clip(tt - fo["L"], 0, None) / fo["tau"])), "r",
                lw=1.6, label=f"модель L={fo['L']:.2f}с τ={fo['tau']:.2f}с K={fo['K']:.2f}")
    ax.set(xlabel="время от подачи команды (GUIP), с", ylabel="скорость / команда",
           title=f"Ступеньки скорости (DataFlash) — {title}, {len(steps)} шт", xlim=(-0.5, None))
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _plot_spectrum(f: np.ndarray, s: np.ndarray, path: Path, title: str) -> None:
    plt = _mpl()
    fig, ax = plt.subplots(figsize=(7, 3.5))
    ax.plot(f, s)
    ax.set(xlabel="частота, Гц", ylabel="норм. мощность", title=f"Спектр отступа — {title}")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _plot_chain(d: dict, segs, path: Path, title: str) -> None:
    plt = _mpl()
    g, pn, pe = d["GUIP"], d["PSCN"], d["PSCE"]
    # самый «живой» отрезок: максимум изменения команды
    best, score = segs[0], -1.0
    for a, b in segs:
        m = (g["t"] >= a) & (g["t"] <= b)
        sc = float(np.abs(np.diff(g["vX"][m])).sum() + np.abs(np.diff(g["vY"][m])).sum())
        if sc > score:
            best, score = (a, b), sc
    a, b = best
    b = min(b, a + 20.0)
    fig, axes = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
    for ax, (cv, p, tv, v, name) in zip(axes, (("vX", pn, "DVN", "VN", "N"),
                                               ("vY", pe, "DVE", "VE", "E"))):
        m = (g["t"] >= a) & (g["t"] <= b)
        ax.step(g["t"][m] - a, g[cv][m], where="post", label="команда GUIP", lw=1)
        m = (p["t"] >= a) & (p["t"] <= b)
        ax.plot(p["t"][m] - a, p[tv][m], label="желаемая после сглаживания (DV)", lw=1)
        ax.plot(p["t"][m] - a, p[v][m], label="факт (EKF)", lw=1.2)
        ax.set_ylabel(f"скорость {name}, м/с")
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=8, ncol=3)
    axes[0].set_title(f"Разложение по звеньям — {title}")
    axes[1].set_xlabel("время, с")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ══════════════════════════ вывод ══════════════════════════════════════
def strip_private(d):
    if isinstance(d, dict):
        return {k: strip_private(v) for k, v in d.items() if not k.startswith("_")}
    return d


def flatten(d: dict, prefix: str = "") -> dict[str, dict]:
    """passport → {путь: запись} для записей-чисел."""
    out = {}
    for k, v in d.items():
        p = f"{prefix}.{k}" if prefix else str(k)
        if isinstance(v, dict) and ("value" in v):
            out[p] = v
        elif isinstance(v, dict):
            out.update(flatten(v, p))
    return out


def write_md(passport: dict, path: Path, commands: list[str]) -> None:
    meta = passport["meta"]
    lines = [f"# Паспорт стенда — {meta['profile']} ({meta['mode']})", "",
             f"Снят: {meta['taken']}. Инструмент: `help_scripts/stand_passport.py`, "
             f"git `{meta['git_sha']}`.", "",
             "Каждое число — с единицей и способом измерения. «не измерено» — причина указана.",
             "", "## Команды", ""]
    lines += [f"```\n{c}\n```" for c in commands]
    lines += ["", "## Источники", ""] + [f"- {s}" for s in meta["sources"]] + [""]
    section = None
    for key, e in flatten({k: v for k, v in passport.items() if k != "meta"}).items():
        top = key.split(".")[0] + (" / " + key.split(".")[1] if key.count(".") > 1 else "")
        if top != section:
            section = top
            lines += ["", f"## {section}", "", "| Величина | Значение | Ед. | Способ измерения |",
                      "|---|---|---|---|"]
        name = ".".join(key.split(".")[2:]) if key.count(".") > 1 else key.split(".", 1)[-1]
        if e.get("value") is None:
            lines.append(f"| {name} | не измерено | | {e.get('not_measured', '')} |")
        else:
            lines.append(f"| {name} | {e['value']} | {e.get('unit', '')} | {e.get('method', '')} |")
    pngs = sorted(p.name for p in path.parent.glob("*.png"))
    if pngs:
        lines += ["", "## Графики", ""] + [f"![{p}]({p})" for p in pngs]
    path.write_text("\n".join(lines) + "\n")


def git_sha() -> str:
    import subprocess
    try:
        return subprocess.run(["git", "-C", str(Path(__file__).parent), "rev-parse", "--short",
                               "HEAD"], capture_output=True, text=True, timeout=5).stdout.strip()
    except Exception:  # noqa: BLE001
        return "unknown"


def cmd_diff(old: str, new: str, threshold: float) -> int:
    def load(p):
        p = Path(p)
        p = p / "passport.yaml" if p.is_dir() else p
        return flatten(yaml.safe_load(p.read_text()))
    a, b = load(old), load(new)
    changed = 0
    for key in sorted(set(a) | set(b)):
        va, vb = a.get(key, {}).get("value"), b.get(key, {}).get("value")
        if key not in a:
            print(f"+ {key}: {vb} {b[key].get('unit', '')}  (новое)")
            changed += 1
        elif key not in b:
            print(f"- {key}: {va} {a[key].get('unit', '')}  (исчезло)")
            changed += 1
        elif isinstance(va, (int, float)) and isinstance(vb, (int, float)):
            if va == 0 and vb != 0:
                print(f"~ {key}: 0 → {vb} {b[key].get('unit', '')}  (было 0)")
                changed += 1
                continue
            base = max(abs(va), 1e-9)
            rel = abs(vb - va) / base
            if rel > threshold:
                print(f"~ {key}: {va} → {vb} {b[key].get('unit', '')}  ({(vb - va) / base:+.0%})")
                changed += 1
        elif va != vb:
            print(f"~ {key}: {va} → {vb}")
            changed += 1
    print(f"изменилось больше порога {threshold:.0%}: {changed} из {len(set(a) | set(b))}")
    return 0


def find_runs(root: Path) -> list[Path]:
    return sorted(p.parent for p in root.rglob("cmd.csv"))


def cmd_records(a: argparse.Namespace) -> int:
    root = Path(a.logs_root)
    date = dt.date.today().isoformat()
    out = Path(a.out) if a.out else (Path(__file__).resolve().parents[2] / "docs" /
                                     "stand_passport" / f"{date}_{a.profile}_records")
    out.mkdir(parents=True, exist_ok=True)
    wall_x = None
    if a.arena and Path(a.arena).is_file():
        spec = yaml.safe_load(Path(a.arena).read_text())
        seg = next((w for w in spec.get("followable", []) if w["type"] == "segment"), None)
        if seg and abs(seg["p1"][0] - seg["p2"][0]) < 1e-9:
            wall_x = float(seg["p1"][0])
    passport: dict = {"meta": {
        "profile": a.profile, "mode": "records (режим 1, по записям)",
        "taken": dt.datetime.now().strftime("%F %T"), "git_sha": git_sha(),
        "sources": [], "grid_dt_s": GRID_DT}}
    runs = find_runs(root) if root.is_dir() else []
    passport["flight_logs"] = {}
    for run in runs:
        rel = str(run.relative_to(root))
        if a.only and not any(o in rel for o in a.only):
            continue
        big = (run / "cmd.csv").stat().st_size > a.max_mb * 1e6
        print(f"[passport] {rel}{'  (начало записи: --max-rows)' if big else ''}", flush=True)
        passport["flight_logs"][rel] = analyse_csv_run(
            run, rel, out, a.max_rows if big else None, wall_x)
        passport["meta"]["sources"].append(f"{run} (CSV рекордера)")
    passport["dataflash"] = {}
    for b in a.bin or []:
        p = Path(b)
        if not p.is_file():
            passport["dataflash"][p.stem] = {"skipped": not_measured(f"файла нет: {p}")}
            continue
        if p.stat().st_size > a.bin_max_mb * 1e6:
            passport["dataflash"][p.stem] = {"skipped": not_measured(
                f"{p.name} {p.stat().st_size / 1e6:.0f} МБ > --bin-max-mb {a.bin_max_mb}")}
            continue
        print(f"[passport] {p.name}", flush=True)
        passport["dataflash"][p.stem] = analyse_dataflash(p, out)
        passport["meta"]["sources"].append(f"{p} (DataFlash SITL)")
    passport["not_measured_in_records"] = {
        "rtf": not_measured("RTF в записях нет (настенное время не писалось) — режим 2"),
        "reset_phases": not_measured("разбивка сброса ПО ФАЗАМ: в events.csv только "
                                     "episode_reset/episode_ready (общая длительность — "
                                     "flight_logs.*.reset_duration) — режим 2"),
        "topic_age": not_measured("до B1-6 в топиках /krot/* не было меток времени — режим 2"),
        "yaw_rate_step": not_measured("ступенек yaw_rate в записях нет — режим 2"),
        "altitude_step": not_measured("ступенек высоты в записях нет — режим 2"),
    }
    clean = strip_private(passport)
    (out / "passport.yaml").write_text(yaml.safe_dump(clean, allow_unicode=True, sort_keys=False,
                                                      width=110))
    cmdline = "python3 help_scripts/stand_passport.py " + " ".join(sys.argv[1:])
    write_md(clean, out / "passport.md", [
        cmdline, "python3 help_scripts/stand_passport.py --diff <старый> <новый> --threshold 0.10"])
    print(f"[passport] ✅ {out}/passport.yaml, passport.md, "
          f"{len(list(out.glob('*.png')))} графиков")
    return 0


def main() -> int:
    if len(sys.argv) > 1 and sys.argv[1] == "--diff":
        ap = argparse.ArgumentParser()
        ap.add_argument("--diff", nargs=2, metavar=("OLD", "NEW"))
        ap.add_argument("--threshold", type=float, default=0.10)
        a = ap.parse_args()
        return cmd_diff(a.diff[0], a.diff[1], a.threshold)
    if len(sys.argv) > 1 and sys.argv[1] == "live":
        try:
            from stand_passport_live import main as live_main   # режим 2 — отдельный модуль (ROS)
        except ImportError as e:
            print(f"[passport] режим 2 (live) недоступен: {e} — нужен source ROS/install",
                  file=sys.stderr)
            return 2
        return live_main(sys.argv[2:])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    r = sub.add_parser("records", help="режим 1 — по записям, стенд не нужен")
    r.add_argument("--logs-root", default="/data/drone_media/sim/flight_logs/otladka")
    r.add_argument("--bin", action="append", help="DataFlash .BIN SITL (можно несколько)")
    r.add_argument("--profile", default="krot-train-gps")
    r.add_argument("--arena", default=str(
        Path(__file__).resolve().parents[1] / "src/drone_sim/worlds/v5_krot/v5_p0_straight/"
        "v5_p0_straight.arena.yaml"), help="arena.yaml (стена для колебаний отступа)")
    r.add_argument("--only", action="append", help="только раны, содержащие подстроку")
    r.add_argument("--max-mb", type=float, default=60.0,
                   help="cmd.csv больше → читать только --max-rows строк")
    r.add_argument("--max-rows", type=int, default=600_000)
    r.add_argument("--bin-max-mb", type=float, default=500.0)
    r.add_argument("--out", default="")
    sub.add_parser("live", help="режим 2 — на живом стенде (см. stand_passport_live.py -h)")
    a = ap.parse_args()
    return cmd_records(a)


if __name__ == "__main__":
    sys.exit(main())
