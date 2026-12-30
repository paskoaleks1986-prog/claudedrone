"""Высота в трубах: дальномер вверх, барометр и оценка высоты с σ (TASK-223). Без ROS — один код на
быструю среду и стенд. Конфигурация — разделы up, baro, alt_est файла config/tof_model.yaml.

Состояние фильтра на каждую из N сред: высота дрона z, вертикальная скорость vz, смещение барометра b,
высота крышки H (заранее неизвестна). Измерения:
    нижний дальномер  d·cos(крен)·cos(тангаж) = z + mount_down − floor_top
    верхний дальномер d·cos(крен)·cos(тангаж) = H − z − mount_up
    барометр          m = z + b
Пока виден пол или крышка, b подправляется; когда не виден ни один — высота держится на барометре и σ растёт.
Замер, расходящийся с прогнозом больше чем на gate_sigma σ (выступ под лучом, наклонная стена), не берётся.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

I_Z, I_VZ, I_B, I_H = range(4)


@dataclass(frozen=True)
class AltConfig:
    mount_down: float
    floor_top: float
    down_sigma: float
    mount_up: float
    up_rate_hz: float
    up_min: float
    up_max: float
    up_sigma: float
    up_bias_max: float
    baro_rate_hz: float
    baro_sigma: float
    baro_drift: float          # случайное блуждание смещения, м за √с
    baro_offset_sigma: float   # смещение на старте после обнуления, м
    accel_sigma: float         # насколько вертикальная скорость может меняться, м/с² (√с)
    lid_prior: float
    lid_prior_sigma: float
    gate_sigma: float
    fresh_s: float             # источник «годен», если принят не позже чем столько с назад
    jump_max_m: float          # скачок замера больше этого не берётся, пока источник недавно принимался
    jump_hold_s: float         # «недавно» для скачка

    @classmethod
    def load(cls, path: str | Path) -> "AltConfig":
        d = yaml.safe_load(Path(path).read_text())
        dn, up, ba, est = d["down"], d["up"], d["baro"], d["alt_est"]
        return cls(float(dn["mount_z_m"]), float(dn["floor_top_m"]), float(dn["noise"]["sigma_m"]),
                   float(up["mount_z_m"]), float(up["rate_hz"]), float(up["range_min_m"]),
                   float(up["range_max_m"]), float(up["noise"]["sigma_m"]), float(up["noise"]["bias_max_m"]),
                   float(ba["rate_hz"]), float(ba["sigma_m"]), float(ba["drift_m_per_sqrt_s"]),
                   float(ba["offset_sigma_m"]), float(est["accel_sigma"]), float(est["lid_prior_m"]),
                   float(est["lid_prior_sigma_m"]), float(est["gate_sigma"]), float(est["fresh_s"]),
                   float(est["jump_max_m"]), float(est["jump_hold_s"]))


class Sensors:
    """Модель верхнего дальномера и барометра для быстрой среды (на стенде замеры даёт Gazebo / автопилот)."""

    def __init__(self, cfg: AltConfig, n: int, seed: int | None = None, noise: bool = True) -> None:
        self.c, self.n, self.noise = cfg, n, noise
        self.rng = np.random.default_rng(seed)
        self.up_bias, self.baro_bias = np.zeros(n), np.zeros(n)
        self._su, self._sb = np.full(n, np.inf), np.full(n, np.inf)

    def reset(self, mask: np.ndarray) -> None:
        k = int(mask.sum())
        on = 1.0 if self.noise else 0.0
        self.up_bias[mask] = on * self.rng.uniform(-self.c.up_bias_max, self.c.up_bias_max, k)
        self.baro_bias[mask] = on * self.rng.normal(0.0, self.c.baro_offset_sigma, k)
        self._su[mask], self._sb[mask] = np.inf, np.inf

    def sample(self, z: np.ndarray, roll: np.ndarray, pitch: np.ndarray, lid: np.ndarray, dt: float):
        """→ (up, up_due, baro, baro_due): up — дальность вверх (nan — нет отклика), baro — высота, м."""
        c, on = self.c, 1.0 if self.noise else 0.0
        self.baro_bias += on * c.baro_drift * np.sqrt(dt) * self.rng.standard_normal(self.n)
        self._su += dt
        self._sb += dt
        due_u, due_b = self._su >= 1.0 / c.up_rate_hz - 1e-9, self._sb >= 1.0 / c.baro_rate_hz - 1e-9
        self._su[due_u], self._sb[due_b] = 0.0, 0.0
        cos = np.maximum(np.cos(roll) * np.cos(pitch), 1e-3)
        with np.errstate(invalid="ignore"):
            d = (lid - z - c.mount_up) / cos
            d = d + on * (self.up_bias + c.up_sigma * self.rng.standard_normal(self.n))
            up = np.where(np.isfinite(d) & (d >= c.up_min) & (d <= c.up_max), d, np.nan)
        baro = z + self.baro_bias + on * c.baro_sigma * self.rng.standard_normal(self.n)
        return up, due_u, baro, due_b


class HeightEstimator:
    def __init__(self, cfg: AltConfig, n: int) -> None:
        self.c, self.n = cfg, n
        self.x, self.P = np.zeros((n, 4)), np.zeros((n, 4, 4))
        self.floor_age, self.lid_age = np.full(n, np.inf), np.full(n, np.inf)
        self.reset(np.ones(n, bool))

    def reset(self, mask: np.ndarray, z0: np.ndarray | float = 0.0) -> None:
        c = self.c
        self.x[mask] = 0.0
        self.x[mask, I_Z] = np.broadcast_to(z0, (self.n,))[mask]
        self.x[mask, I_H] = c.lid_prior
        self.P[mask] = np.diag([1.0, 0.25, c.baro_offset_sigma ** 2 + 1e-6, c.lid_prior_sigma ** 2])
        self.floor_age[mask], self.lid_age[mask] = np.inf, np.inf

    def predict(self, dt: float) -> None:
        F = np.eye(4)
        F[I_Z, I_VZ] = dt
        q = np.zeros((4, 4))
        a2 = self.c.accel_sigma ** 2
        q[I_Z, I_Z], q[I_VZ, I_VZ] = a2 * dt ** 3 / 3, a2 * dt
        q[I_Z, I_VZ] = q[I_VZ, I_Z] = a2 * dt ** 2 / 2
        q[I_B, I_B] = self.c.baro_drift ** 2 * dt
        self.x = self.x @ F.T
        self.P = F @ self.P @ F.T + q
        self.floor_age += dt
        self.lid_age += dt

    def _update(self, mask: np.ndarray, h: np.ndarray, value: np.ndarray, sigma: float,
                age: np.ndarray | None = None) -> np.ndarray:
        """Скалярное измерение value = h·x (+ шум sigma) для сред mask → какие приняты."""
        ok = mask & np.isfinite(value)
        ph = self.P @ h
        s = ph @ h + sigma ** 2
        r = np.where(ok, value, 0.0) - self.x @ h
        if age is not None:                      # дальномер: отсев выбросов (у барометра age нет)
            ok = ok & (r * r <= self.c.gate_sigma ** 2 * s)
            ok = ok & ((np.abs(r) <= self.c.jump_max_m) | (age > self.c.jump_hold_s))
        if ok.any():
            k = ph[ok] / s[ok, None]
            self.x[ok] += k * r[ok, None]
            self.P[ok] -= k[:, :, None] * ph[ok, None, :]
            self.P[ok] = (self.P[ok] + np.transpose(self.P[ok], (0, 2, 1))) / 2
        return ok

    def down(self, mask: np.ndarray, dist: np.ndarray, roll: np.ndarray, pitch: np.ndarray) -> None:
        c = self.c
        z = dist * np.cos(roll) * np.cos(pitch) - c.mount_down + c.floor_top
        ok = self._update(mask, np.array([1.0, 0, 0, 0]), z, c.down_sigma, self.floor_age)
        self.floor_age[ok] = 0.0

    def up(self, mask: np.ndarray, dist: np.ndarray, roll: np.ndarray, pitch: np.ndarray) -> None:
        c = self.c
        v = dist * np.cos(roll) * np.cos(pitch) + c.mount_up                 # = H − z
        ok = self._update(mask, np.array([-1.0, 0, 0, 1.0]), v, float(np.hypot(c.up_sigma, c.up_bias_max)), self.lid_age)
        self.lid_age[ok] = 0.0

    def baro(self, mask: np.ndarray, value: np.ndarray) -> None:
        self._update(mask, np.array([1.0, 0, 1.0, 0]), value, self.c.baro_sigma)

    # ── выход ──
    @property
    def z(self) -> np.ndarray:
        return self.x[:, I_Z]

    @property
    def vz(self) -> np.ndarray:
        return self.x[:, I_VZ]

    @property
    def sigma_z(self) -> np.ndarray:
        return np.sqrt(np.maximum(self.P[:, I_Z, I_Z], 0.0))

    def sources(self) -> np.ndarray:
        """(N, 2): виден пол, видна крышка (принят замер не позже fresh_s назад)."""
        return np.stack([self.floor_age <= self.c.fresh_s + 1e-9, self.lid_age <= self.c.fresh_s + 1e-9], axis=1)


def pressure_height(pa: float) -> float:
    """Барометрическая высота по давлению (стандартная атмосфера), м — нужна только разность."""
    return 44330.0 * (1.0 - (pa / 101325.0) ** 0.1903)


class StandAlt:
    """Обвязка фильтра для стенда (один дрон): замеры приходят по одному, со временем симуляции.
    Барометр обнуляется по первому замеру нижнего дальномера: до этого оценки нет."""

    def __init__(self, cfg: AltConfig) -> None:
        self.c, self.e = cfg, HeightEstimator(cfg, 1)
        self.roll = self.pitch = 0.0
        self.reset()

    def reset(self) -> None:
        self.ref = None          # барометрическая высота, отвечающая z = 0
        self.t = None
        self._pa = None
        self.e.reset(np.ones(1, bool))

    @property
    def ready(self) -> bool:
        return self.ref is not None

    def _advance(self, t: float) -> None:
        if self.t is not None and t > self.t:
            self.e.predict(t - self.t)
        self.t = t if self.t is None else max(self.t, t)

    def _one(self, fn, t: float, dist: float) -> None:
        self._advance(t)
        fn(np.ones(1, bool), np.array([dist if np.isfinite(dist) else np.nan]),
           np.array([self.roll]), np.array([self.pitch]))

    def pressure(self, t: float, pa: float) -> None:
        self._pa = pressure_height(pa)
        if self.ready:
            self._advance(t)
            self.e.baro(np.ones(1, bool), np.array([self._pa - self.ref]))

    def down(self, t: float, dist: float) -> None:
        if not self.ready:
            if self._pa is None or not np.isfinite(dist):
                return
            z0 = dist * np.cos(self.roll) * np.cos(self.pitch) - self.c.mount_down + self.c.floor_top
            self.e.reset(np.ones(1, bool), z0)
            self.ref, self.t = self._pa - z0, t
        self._one(self.e.down, t, dist)

    def up(self, t: float, dist: float) -> None:
        if self.ready:
            self._one(self.e.up, t, dist)

    def state(self) -> list[float]:
        """[z, vz, σz, виден пол, видна крышка]."""
        src = self.e.sources()[0]
        return [float(self.e.z[0]), float(self.e.vz[0]), float(self.e.sigma_z[0]), float(src[0]), float(src[1])]
