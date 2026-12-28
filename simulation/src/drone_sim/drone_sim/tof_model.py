#!/usr/bin/env python3
"""tof_model.py — загрузка config/tof_model.yaml (единая модель ToF-датчика, WORM1 B1-9).

    from drone_sim.tof_model import TofModel
    m = TofModel.load()
    m.ray_angles_rad()      # углы лучей конуса относительно оси датчика
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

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
                angles_deg=tuple(float(a) for a in t.get("angles_deg", ())))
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
