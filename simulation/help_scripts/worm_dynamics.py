#!/usr/bin/env python3
"""worm_dynamics.py — числа динамики стенда worm из записей серии замеров (WORM1 B2-2).

Вход: каталог записей (worm_record_v0) и план, по которому серия летала
(worm_episodes.py --plan). Отрезки плана находятся в записи ПО КОЛОНКАМ КОМАНД
(cmd_src == 1 и значение команды), а не по времени плана: между «готов» и первой командой
скрипта проходит неизвестная доля шага.

Что считает, по тегу отрезка:
  наклон (roll/pitch ≠ 0, hold: true)   скорость вдоль оси в кадре тела по истине: начальное
        ускорение, скорость в конце, подгонка v = v_уст·(1 − exp(−(t − d)/τ)), истинный наклон
  наклон при hold: false                 вертикальное ускорение (потеря высоты при наклоне)
  тяга (dthrust или thrust, hold: false) вертикальное ускорение по истине
  рыскание (yaw_rate ≠ 0)                достигнутая скорость рыскания по истине, время выхода

    worm_dynamics.py --records <каталог> --plan <план.yaml> --report <отчёт серии.yaml> --out <файл.yaml>
Истина берётся из записи; на стенд скрипт не ходит.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from worm_episodes import load_csv, load_plan  # noqa: E402

G = 9.80665


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def body_vel(rec: dict, i: int) -> tuple[float, float]:
    """Истинная скорость в кадре тела: (вперёд, вправо), м/с."""
    yaw, vx, vy = rec["yaw"][i], rec["vx_gt"][i], rec["vy_gt"][i]
    return vx * math.cos(yaw) + vy * math.sin(yaw), vx * math.sin(yaw) - vy * math.cos(yaw)


def find_segments(rec: dict, segments: list[dict], tol: float = 1e-3,
                  assist: bool = False) -> list[tuple[int, int] | None]:
    """Индексы [i, j] каждого отрезка плана в записи. Ищется подряд: первая строка пилота, где
    команда наклона и рыскания совпала с отрезком; конец — где перестала совпадать или вышло
    время отрезка. Отрезки без отличий от соседа (висение подряд) делятся по длительности."""
    n, dt = len(rec["t"]), rec["t"][1] - rec["t"][0]
    out: list[tuple[int, int] | None] = []
    i = 0
    while i < n and rec["cmd_src"][i] != 1.0:
        i += 1
    for sg in segments:
        want = (math.radians(sg["roll"]), math.radians(sg["pitch"]), float(sg["yaw_rate"]))

        # с помощью замерам (assist) на отрезках без своего наклона в команде лежит добавка удержания —
        # наклон там не сверяется; отрезок с выключенным контуром высоты узнаётся по ПОСТОЯННОЙ тяге
        loose = assist and not sg["roll"] and not sg["pitch"]
        frozen = not sg["hold"] or sg["thrust"] is not None

        def match(k: int, sg=sg, want=want, loose=loose, frozen=frozen) -> bool:
            if rec["cmd_src"][k] != 1.0 or abs(rec["yaw_rate_cmd"][k] - want[2]) >= tol:
                return False
            if not loose and (abs(rec["roll_cmd"][k] - want[0]) >= tol
                              or abs(rec["pitch_cmd"][k] - want[1]) >= tol):
                return False
            if frozen:
                if sg["thrust"] is not None:
                    return abs(rec["thrust_cmd"][k] - float(sg["thrust"])) < 1e-4
                k2 = k + 1 if k + 1 < n else k - 1
                return abs(rec["thrust_cmd"][k] - rec["thrust_cmd"][k2]) < 1e-6
            return True

        k = i
        while k < n and not match(k):
            k += 1
        if k >= n or k - i > int((1.0 if not frozen else 8.0) / dt):   # отрезок не начался (скрипт остановлен)
            out.append(None)
            continue
        j, limit = k, k + int(round(sg["t"] / dt)) - 1
        while j + 1 < n and j < limit and match(j + 1):
            j += 1
        out.append((k, j))
        if not frozen and j - k + 1 < int(round(sg["t"] / dt)) - 2:
            j = k                                    # отрезок оборван следующим — искать сразу за началом
        i = j + 1
    return out


def slope(ts: list[float], vs: list[float]) -> float:
    """Наклон прямой по МНК."""
    n = len(ts)
    if n < 2:
        return float("nan")
    mt, mv = sum(ts) / n, sum(vs) / n
    den = sum((t - mt) ** 2 for t in ts)
    return sum((t - mt) * (v - mv) for t, v in zip(ts, vs)) / den if den else float("nan")


def fit_first_order(ts: list[float], vs: list[float]) -> dict:
    """v(t) = v_ss·(1 − exp(−(t − d)/τ)), t ≥ d. Перебор τ и d, v_ss — по МНК. Возвращает ещё
    rms остатка. Если отрезок короче ~1.5 τ, v_ss и τ по отдельности не определяются
    (определяется только их отношение — начальное ускорение): это видно по полю `tau_at_edge`."""
    best = None
    taus = [0.2 * 1.12 ** k for k in range(48)]       # 0.2 … ~41 с
    for d in (0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3):
        for tau in taus:
            f = [(1.0 - math.exp(-(t - d) / tau)) if t > d else 0.0 for t in ts]
            den = sum(x * x for x in f)
            if den <= 0:
                continue
            vss = sum(x * v for x, v in zip(f, vs)) / den
            err = sum((vss * x - v) ** 2 for x, v in zip(f, vs))
            if best is None or err < best[0]:
                best = (err, vss, tau, d)
    err, vss, tau, d = best
    return {"v_ss_mps": round(vss, 3), "tau_s": round(tau, 2), "delay_s": d,
            "rms_mps": round(math.sqrt(err / len(ts)), 4), "tau_at_edge": tau >= taus[-1] * 0.99}


def tilt_run(rec: dict, i: int, j: int, axis: str, deg: float) -> dict:
    """Отрезок постоянного наклона с удержанием высоты."""
    sign = 1.0 if deg > 0 else -1.0
    idx = 0 if axis == "pitch" else 1
    ts = [rec["t"][k] - rec["t"][i] for k in range(i, j + 1)]
    v0 = body_vel(rec, i)[idx]
    vs = [sign * (body_vel(rec, k)[idx] - v0) for k in range(i, j + 1)]
    col = "pitch_gt" if axis == "pitch" else "roll_gt"
    half = (i + j) // 2
    tilt_true = sum(rec[col][k] for k in range(half, j + 1)) / (j - half + 1)
    # начальное ускорение: окно 0.4–1.2 с (после запаздывания наклона)
    w = [(t, v) for t, v in zip(ts, vs) if 0.4 <= t <= 1.2]
    a0 = slope([p[0] for p in w], [p[1] for p in w])
    a_end = slope(ts[-int(1.0 / (ts[1] - ts[0])):], vs[-int(1.0 / (ts[1] - ts[0])):])
    fit = fit_first_order(ts, vs)
    z = [rec["z"][k] for k in range(i, j + 1)]
    return {"axis": axis, "cmd_deg": deg, "seconds": round(ts[-1], 2),
            "tilt_true_deg": round(math.degrees(tilt_true), 2),
            "v_start_mps": round(v0, 3), "v_end_mps": round(vs[-1], 3),
            "accel_start_mps2": round(a0, 3), "accel_end_mps2": round(a_end, 3),
            "g_tan_mps2": round(G * math.tan(math.radians(abs(deg))), 3),
            "fit": fit,
            "reached_of_v_ss": round(vs[-1] / fit["v_ss_mps"], 2) if fit["v_ss_mps"] else None,
            "z_min_m": round(min(z), 2), "z_max_m": round(max(z), 2),
            "path_m": round(math.hypot(rec["x"][j] - rec["x"][i], rec["y"][j] - rec["y"][i]), 2)}


def vertical_run(rec: dict, i: int, j: int, lag_s: float = 0.15) -> dict:
    """Отрезок с выключенным контуром высоты: вертикальное ускорение по истине (МНК по vz)."""
    dt = rec["t"][1] - rec["t"][0]
    k0 = min(j, i + int(round(lag_s / dt)))
    ts = [rec["t"][k] for k in range(k0, j + 1)]
    vz = [rec["vz_gt"][k] for k in range(k0, j + 1)]
    th = [rec["thrust_cmd"][k] for k in range(i, j + 1)]
    tilt = [math.acos(max(-1.0, min(1.0, math.cos(rec["roll_gt"][k]) * math.cos(rec["pitch_gt"][k]))))
            for k in range(k0, j + 1)]
    return {"seconds": round(rec["t"][j] - rec["t"][i], 2), "thrust_cmd": round(sum(th) / len(th), 4),
            "accel_z_mps2": round(slope(ts, vz), 3), "vz_start_mps": round(rec["vz_gt"][i], 3),
            "vz_end_mps": round(rec["vz_gt"][j], 3),
            "tilt_true_deg": round(math.degrees(sum(tilt) / len(tilt)), 2),
            "dz_m": round(rec["z"][j] - rec["z"][i], 3)}


def yaw_run(rec: dict, i: int, j: int, rate_cmd: float) -> dict:
    """Отрезок постоянной команды рыскания: достигнутая скорость (вторая половина) и время выхода."""
    ts = [rec["t"][k] - rec["t"][i] for k in range(i, j + 1)]
    yaw = [0.0]
    for k in range(i + 1, j + 1):
        yaw.append(yaw[-1] + wrap(rec["yaw"][k] - rec["yaw"][k - 1]))
    half = len(ts) // 2
    rate = slope(ts[half:], yaw[half:])
    # время выхода на 63 %: по производной истинного курса
    dt = ts[1] - ts[0]
    r = [(yaw[k + 1] - yaw[k]) / dt for k in range(len(yaw) - 1)]
    t63 = next((ts[k] for k, v in enumerate(r) if rate and v / rate >= 0.63), float("nan"))
    gz = [rec["gyro_z"][k] for k in range(i + half, j + 1)]
    return {"rate_cmd_radps": rate_cmd, "seconds": round(ts[-1], 2),
            "rate_true_radps": round(rate, 3), "gain": round(rate / rate_cmd, 3) if rate_cmd else None,
            "t63_s": round(t63, 2), "gyro_z_mean_radps": round(sum(gz) / len(gz), 3),
            "dyaw_rad": round(yaw[-1], 3)}


def analyse(rec: dict, item: dict) -> list[dict]:
    rows = []
    for sg, span in zip(item["segments"],
                        find_segments(rec, item["segments"], assist=item.get("assist", False))):
        if span is None or sg["tag"] in ("hover", "brake", ""):
            continue
        i, j = span
        row: dict = {"tag": sg["tag"]}
        if j - i < 4:
            row["skipped"] = "отрезок короче 0.25 с в записи"
        elif sg["yaw_rate"]:
            row.update(kind="yaw", **yaw_run(rec, i, j, float(sg["yaw_rate"])))
        elif not sg["hold"] or sg["thrust"] is not None:
            row.update(kind="vertical", cmd_roll_deg=sg["roll"], cmd_pitch_deg=sg["pitch"],
                       dthrust=sg["dthrust"], thrust_abs=sg["thrust"], **vertical_run(rec, i, j))
        elif sg["roll"] or sg["pitch"]:
            axis = "pitch" if sg["pitch"] else "roll"
            row.update(kind="tilt", **tilt_run(rec, i, j, axis, float(sg[axis])))
        else:
            continue
        rows.append(row)
    return rows


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--records", required=True)
    ap.add_argument("--plan", required=True)
    ap.add_argument("--report", required=True, help="отчёт серии worm_episodes.py (какие эпизоды готовы)")
    ap.add_argument("--out", default="")
    ap.add_argument("--upto", type=int, default=0, help="номер последней записи серии (ep_NNN); 0 — "
                    "последняя в каталоге. Нужен, когда в один каталог легло несколько серий подряд")
    a = ap.parse_args(argv)
    plan = load_plan(Path(a.plan))
    report = yaml.safe_load(Path(a.report).read_text())
    ready = [e["ready"] for e in report["episodes"]]
    items = [it for it, ok in zip(plan, ready) if ok]
    files = sorted(p for p in Path(a.records).glob("ep_*.csv") if "." not in p.stem)
    if a.upto:
        files = [f for f in files if int(f.stem.split("_")[1]) <= a.upto]
    files = files[-len(items):]
    out = []
    for f, it, q in zip(files, items, report.get("quality", [{}] * len(items))):
        rec = load_csv(f)
        out.append({"record": f.name, "name": it["name"],
                    "entry_speed_mps": q.get("entry_speed_mps"),
                    "start_offset_m": q.get("start_offset_m"),
                    "start_yaw_err_deg": q.get("start_yaw_err_deg"),
                    "tof_min_m": q.get("tof_min_m"),
                    "measured": analyse(rec, it)})
    text = yaml.safe_dump({"records_dir": a.records, "plan": a.plan, "episodes": out},
                          allow_unicode=True, sort_keys=False)
    if a.out:
        Path(a.out).write_text(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
