#!/usr/bin/env python3
"""tof_model.py — загрузка config/tof_model.yaml (единая модель ToF-датчика, WORM1 B1-9).

    from drone_sim.tof_model import TofModel
    m = TofModel.load()
    m.ray_angles_rad()      # углы лучей конуса относительно оси датчика
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

_DEFAULT_YAML = Path(__file__).resolve().parents[3] / "config" / "tof_model.yaml"


@dataclass(frozen=True)
class TofModel:
    rate_hz: float
    fov_deg: float
    rays: int
    range_min_m: float
    range_max_m: float
    sigma_frac: float
    sigma_floor_m: float
    bias_max_m: float
    p_dropout: float
    src: str = ""
    angles_deg: tuple[float, ...] = ()   # оси датчиков кольца worm; пусто — раскладка drone_geometry.yaml
    cone_model: str = "min"              # лучи конуса → дальность: min | weighted_mean (cone_reduce)

    @classmethod
    def load(cls, path: str | Path | None = None) -> "TofModel":
        p = Path(path) if path else _DEFAULT_YAML
        if not p.is_file():
            raise FileNotFoundError(f"tof_model.yaml не найден: {p}")
        t = yaml.safe_load(p.read_text())["tof"]
        n = t["noise"]
        m = cls(rate_hz=float(t["rate_hz"]), fov_deg=float(t["fov_deg"]), rays=int(t["rays"]),
                range_min_m=float(t["range_min_m"]), range_max_m=float(t["range_max_m"]),
                sigma_frac=float(n["sigma_frac"]), sigma_floor_m=float(n["sigma_floor_m"]),
                bias_max_m=float(n["bias_max_m"]), p_dropout=float(n["p_dropout"]), src=str(p),
                angles_deg=tuple(float(a) for a in t.get("angles_deg", ())),
                # WORM_CONE_MODEL — переопределить модель конуса для проб на стенде (TASK-205);
                # стенд пишет фактическую модель в meta эпизода (beam_mount.cone_model)
                cone_model=str(os.environ.get("WORM_CONE_MODEL") or t.get("cone_model", "min")))
        if m.cone_model not in CONE_MODELS:
            raise ValueError(f"{p}: cone_model={m.cone_model!r} — допустимо {', '.join(CONE_MODELS)}")
        if m.angles_deg and len(m.angles_deg) != int(t["count"]):
            raise ValueError(f"{p}: count={t['count']}, а углов в angles_deg {len(m.angles_deg)}")
        if m.rays < 1 or m.rays % 2 == 0:
            raise ValueError(f"{p}: rays={m.rays} — нужно нечётное ≥1 (центральный луч = ось датчика)")
        return m

    @property
    def half_fov_rad(self) -> float:
        return math.radians(self.fov_deg) / 2.0

    def ray_angles_rad(self) -> list[float]:
        """Углы лучей относительно оси датчика, от −fov/2 до +fov/2 (порядок как в скане gz)."""
        if self.rays == 1:
            return [0.0]
        h = self.half_fov_rad
        return [-h + 2.0 * h * k / (self.rays - 1) for k in range(self.rays)]


CONE_MODELS = ("min", "weighted_mean")


def cone_reduce(ranges, offsets_rad, model: str = "min"):
    """Лучи конуса одного датчика → одна дальность (TASK-205). ОДНА функция для стенда (узел кольца,
    рекордер), быстрой среды worm-env и layer_check — модели конуса не расходятся.

    ranges — дальности лучей по последней оси (…, rays); нет отражения — inf (nan считается inf).
    offsets_rad — углы лучей от оси датчика, (rays,).
    min           — ближайший луч;
    weighted_mean — Σ w·r / Σ w по лучам с отражением, w = cos(угол от оси) / r² (gap16 п.5).
    Ни один луч не отразился — inf. Возврат: массив формы ranges[..., 0] (или float для 1-D)."""
    r = np.asarray(ranges, float)
    r = np.where(np.isnan(r), np.inf, r)
    if model == "min":
        out = r.min(axis=-1)
    elif model == "weighted_mean":
        fin = np.isfinite(r) & (r > 0)
        rr = np.where(fin, r, 1.0)
        w = np.where(fin, np.cos(np.asarray(offsets_rad, float)) / (rr * rr), 0.0)
        sw = w.sum(axis=-1)
        out = np.where(sw > 0, (w * rr).sum(axis=-1) / np.where(sw > 0, sw, 1.0), np.inf)
    else:
        raise ValueError(f"cone_model={model!r} — допустимо {', '.join(CONE_MODELS)}")
    return float(out) if np.ndim(out) == 0 else out


def sensor_z_from_sdf(sdf_path) -> float | None:
    """Высота начала бокового луча над началом модели (поза датчика vl53l0x_0 в model.sdf), м."""
    import re
    txt = Path(sdf_path).read_text()
    m = re.search(r'<sensor[^>]*name="vl53l0x_0"[^>]*>.*?<pose>([^<]*)</pose>', txt, re.S)
    if m is None:
        return None
    return float(m.group(1).split()[2])


def beam_mount(model: "TofModel", ring_r: float, angles_deg, z_m: float | None) -> dict:
    """Установки боковых лучей для meta эпизода (S-S1): по ним без кода стенда восстанавливаются точки
    лучей. Оси — система дрона (x вперёд, y влево, z вверх), углы + против часовой."""
    return {
        "angles_deg": [float(a) for a in angles_deg],
        "ring_r_m": float(ring_r),                 # начало луча — на окружности этого радиуса
        "z_m": z_m,                                 # высота начала луча над началом модели (поза истины)
        "pitch_deg": 0.0,                           # луч в плоскости дрона: наклон установки 0 (явно)
        "fov_deg": model.fov_deg, "rays": model.rays,
        "ray_offsets_deg": [math.degrees(a) for a in model.ray_angles_rad()],
        "rays_vertical": 1,                         # вертикальный раскрыв конуса не моделируется
        # ниже этой высоты датчика (при наклоне 0) нижний край конуса на железе видит пол раньше стены;
        # стенд и среда этого не дают (ограничение, tof_model.yaml rays_vertical). + наклон — выше
        "floor_in_cone_below_m": round(model.range_max_m * math.sin(model.half_fov_rad), 3),
        "range_min_m": model.range_min_m, "range_max_m": model.range_max_m,
        "cone_model": model.cone_model,             # cone_reduce: min | weighted_mean
        # «нет отражения»: в колонках s1_tof*/s2_tof* — inf; в кольце tof* (/worm/tof) — range_max_m
        "no_return": {"s1_s2": "inf", "ring": "range_max_m"},
        # наклон на момент замера луча: строка записи — момент t, замер луча старше на возраст
        # отсчёта; крен/тангаж берутся линейной интерполяцией колонок roll_gt/pitch_gt (истина) или
        # roll_imu/pitch_imu (автопилот) на момент t − tof_age (кольцо) или t − s1_tof_age (С1)
        "tilt_at_beam": "interp(roll_*, pitch_*) at t - tof_age | t - s1_tof_age",
        "frame_note": "точка луча i: начало = поза + R(yaw,pitch,roll)·(r·cosθ, r·sinθ, z); "
                      "направление оси = R·(cosθ, sinθ, 0); точка = начало + дальность·направление",
    }
