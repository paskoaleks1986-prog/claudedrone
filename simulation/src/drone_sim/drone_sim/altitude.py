"""Высота в трубах: дальномер вверх, барометр и оценка высоты с σ (TASK-223). Без ROS — один код на
быструю среду и стенд. Конфигурация — разделы up, baro, alt_est файла config/tof_model.yaml.

Состояние фильтра на каждую из N сред: высота дрона z, вертикальная скорость vz, смещение барометра b,
высота крышки H (заранее неизвестна). Измерения:
    нижний дальномер  d·cos(крен)·cos(тангаж) = z + mount_down − floor_top
    верхний дальномер d·cos(крен)·cos(тангаж) = H − z − mount_up
    барометр          m = z + b
Пока виден пол или крышка, b подправляется; когда не виден ни один — высота держится на барометре и σ растёт.
Замер, расходящийся с прогнозом больше чем на gate_sigma σ (выступ под лучом, наклонная стена), не берётся.

ПЕРЕПАД ПОЛА (ключ alt_est.floor_step_event, по умолчанию выключен; постановка M3, правка 31.12 12:00). z — высота
от МЕСТНОГО пола, общий ноль «от старта» не ведётся. Когда нижний дальномер скачком сменил показание, а прогноз
по акселерометру движения на эту величину не видел (floor_jump_n замеров подряд расходятся с прогнозом в одну
сторону больше floor_jump_min_m и согласны между собой), оценка отдаёт СОБЫТИЕ: Δ уровня пола со знаком (+ — пол
стал выше) и σ. На саму оценку событие не влияет. Плавный уклон и ступень меньше порога событием не становятся.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

I_Z, I_VZ, I_B, I_H = range(4)
G = 9.80665


def step_size(baro: np.ndarray, level: np.ndarray, noise: float, step_max: float) -> float:
    """Величина скачка барометра: расхождение m = барометр − дальномер прыгнуло ступенькой (не плавно
    уползло), а сам дальномер скачка не имел; иначе 0. Подъём и падение из m вычитаются, стенка,
    выскочившая под лучом, — это скачок дальномера."""
    n = len(baro)
    if n < 10:
        return 0.0
    m = baro - level
    t = np.arange(n)
    line = float(((m - np.polyval(np.polyfit(t, m, 1), t)) ** 2).sum())
    best, k = min((float(((m[:k] - m[:k].mean()) ** 2).sum() + ((m[k:] - m[k:].mean()) ** 2).sum()), k)
                  for k in range(3, n - 2))
    size = float(m[k:].mean() - m[:k].mean())
    ok = (best < 0.7 * line and 3.5 * noise < abs(size) < step_max
          and float(np.abs(np.diff(level)).max()) < 3.5 * noise)
    return size if ok else 0.0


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
    accel_sigma: float         # шум вертикального ускорения в прогнозе, м/с² (√с)
    no_imu_sigma: float        # без акселерометра: насколько вертикальная скорость может меняться
    impact_mps2: float         # ускорение больше — удар: интегралу не верить
    impact_vz_sigma: float     # …и разрешить скорости измениться на столько, м/с
    blind_bias_frozen: bool    # без дальномеров не поправлять смещение барометра и крышку
    max_tilt_rad: float        # наклон больше — дальномеры не про высоту
    step_max_m: float          # скачок барометра больше — не сбой
    hist: int                  # замеров расхождения, по которым ищется скачок
    lid_prior: float
    lid_prior_sigma: float
    gate_sigma: float
    fresh_s: float             # источник «годен», если принят не позже чем столько с назад
    jump_max_m: float          # скачок замера больше этого не берётся, пока источник недавно принимался
    jump_hold_s: float         # «недавно» для скачка
    agree_max_m: float         # дальномер и барометр разошлись больше этого — дальномер смотрит в стенку
    agree_fast_s: float        # сглаживание расхождения: быстрое
    agree_slow_s: float        # и опорное (уплывание барометра)
    floor_step_event: bool = False     # отдавать событие «перепад пола»
    floor_jump_min_m: float = 0.1      # скачок дальномера меньше — не ступень
    floor_jump_max_m: float = 1.0      # больше — не пол (луч ушёл в стену или с края)
    floor_jump_n: int = 4              # столько замеров подряд должны показать тот же скачок
    floor_jump_spread_m: float = 0.06  # …и разойтись между собой не больше этого
    floor_jump_quiet_s: float = 0.5    # после удара скачок не разбирается

    @classmethod
    def load(cls, path: str | Path) -> "AltConfig":
        d = yaml.safe_load(Path(path).read_text())
        dn, up, ba, est = d["down"], d["up"], d["baro"], d["alt_est"]
        keys = ("accel_sigma", "no_imu_sigma", "impact_mps2", "impact_vz_sigma", "gate_sigma", "fresh_s",
                "jump_max_m", "jump_hold_s", "agree_max_m", "agree_fast_s", "agree_slow_s", "step_max_m")
        return cls(mount_down=float(dn["mount_z_m"]), floor_top=float(dn["floor_top_m"]),
                   down_sigma=float(dn["noise"]["sigma_m"]), mount_up=float(up["mount_z_m"]),
                   up_rate_hz=float(up["rate_hz"]), up_min=float(up["range_min_m"]),
                   up_max=float(up["range_max_m"]), up_sigma=float(up["noise"]["sigma_m"]),
                   up_bias_max=float(up["noise"]["bias_max_m"]), baro_rate_hz=float(ba["rate_hz"]),
                   baro_sigma=float(ba["sigma_m"]), baro_drift=float(ba["drift_m_per_sqrt_s"]),
                   baro_offset_sigma=float(ba["offset_sigma_m"]), lid_prior=float(est["lid_prior_m"]),
                   lid_prior_sigma=float(est["lid_prior_sigma_m"]),
                   blind_bias_frozen=bool(est["blind_bias_frozen"]),
                   max_tilt_rad=float(np.radians(est["max_tilt_deg"])), hist=int(est["hist"]),
                   floor_step_event=bool(est.get("floor_step_event", 0)),
                   **{k: type(getattr(cls, k))(est[k]) for k in ("floor_jump_min_m", "floor_jump_max_m", "floor_jump_n",
                                                                "floor_jump_spread_m", "floor_jump_quiet_s")
                      if k in est},
                   **{k: float(est[k]) for k in keys})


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
        # согласие дальномеров с барометром, столбцы: пол, крышка. m = барометр ∓ показание дальномера
        # должно быть постоянным, пока луч смотрит в одну и ту же горизонтальную поверхность
        self._val, self._hist = np.full((n, 2), np.nan), np.zeros((n, 2, cfg.hist))
        self._lvl = np.zeros((n, 2, cfg.hist))
        self._since_onset = np.zeros((n, 2), int)
        self._seen = np.full((n, 2), np.inf)          # с от последнего отклика
        self._ref, self._fast = np.zeros((n, 2)), np.zeros((n, 2))
        self._cnt, self._ref_age = np.zeros((n, 2)), np.zeros((n, 2))
        self._baro_t = np.zeros(n)
        self.suspect = np.zeros((n, 2), bool)
        self.step, self.step_sigma = np.full(n, np.nan), np.full(n, np.nan)   # событие «перепад пола», пока не забрано
        self._jump = np.zeros((n, max(cfg.floor_jump_n, 1)))           # последние расхождения-кандидаты
        self._jump_n, self._hit_age = np.zeros(n, int), np.full(n, np.inf)
        self._latched = np.zeros(n, bool)                              # по этому скачку решение уже принято
        self.reset(np.ones(n, bool))

    def reset(self, mask: np.ndarray, z0: np.ndarray | float = 0.0) -> None:
        c = self.c
        self.x[mask] = 0.0
        self.x[mask, I_Z] = np.broadcast_to(z0, (self.n,))[mask]
        self.x[mask, I_H] = c.lid_prior
        self.P[mask] = np.diag([1.0, 0.25, c.baro_offset_sigma ** 2 + 1e-6, c.lid_prior_sigma ** 2])
        self.floor_age[mask], self.lid_age[mask] = np.inf, np.inf
        self._val[mask], self._seen[mask] = np.nan, np.inf
        self._cnt[mask], self._ref_age[mask], self.suspect[mask] = 0.0, 0.0, False
        self.step[mask], self.step_sigma[mask], self._jump_n[mask], self._hit_age[mask] = np.nan, np.nan, 0, np.inf
        self._latched[mask] = False

    def predict(self, dt: float, az: np.ndarray | None = None) -> None:
        """az (N,) — вертикальное ускорение в мировых осях без g, м/с²; nan или None — акселерометра нет."""
        F = np.eye(4)
        F[I_Z, I_VZ] = dt
        q = np.zeros((4, 4))
        q[I_B, I_B] = self.c.baro_drift ** 2 * dt
        a = np.full(self.n, np.nan) if az is None else np.asarray(az, float)
        hit = np.abs(a) > self.c.impact_mps2                     # удар: всплеск не интегрировать
        imu = np.isfinite(a) & ~hit
        a2 = np.where(imu, self.c.accel_sigma ** 2, self.c.no_imu_sigma ** 2)
        Q = np.tile(q, (self.n, 1, 1))
        Q[:, I_Z, I_Z], Q[:, I_VZ, I_VZ] = a2 * dt ** 3 / 3, a2 * dt
        Q[:, I_Z, I_VZ] = Q[:, I_VZ, I_Z] = a2 * dt ** 2 / 2
        Q[hit, I_VZ, I_VZ] += self.c.impact_vz_sigma ** 2
        self.x = self.x @ F.T
        u = np.where(imu, a, 0.0)
        self.x[:, I_Z] += u * dt ** 2 / 2
        self.x[:, I_VZ] += u * dt
        self.P = F @ self.P @ F.T + Q
        self.floor_age += dt
        self.lid_age += dt
        self._seen += dt
        self._ref_age += dt
        self._baro_t += dt
        self._hit_age = np.where(hit, 0.0, self._hit_age + dt)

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
            # без свежего дальномера смещение барометра и крышка не наблюдаемы — не поправлять их
            # (фильтр Шмидта): иначе всё, что фильтр не успел за высотой, навсегда остаётся в смещении
            blind = (self.floor_age[ok] > self.c.fresh_s) & (self.lid_age[ok] > self.c.fresh_s)
            if age is None and self.c.blind_bias_frozen:
                k[np.ix_(blind, [I_B, I_H])] = 0.0
            self.x[ok] += k * r[ok, None]
            a = np.eye(4) - k[:, :, None] * h[None, None, :]          # форма Джозефа: верна при любом k
            self.P[ok] = a @ self.P[ok] @ np.transpose(a, (0, 2, 1)) + sigma ** 2 * k[:, :, None] * k[:, None, :]
            self.P[ok] = (self.P[ok] + np.transpose(self.P[ok], (0, 2, 1))) / 2
        return ok

    def down(self, mask: np.ndarray, dist: np.ndarray, roll: np.ndarray, pitch: np.ndarray) -> None:
        c = self.c
        mask = mask & (np.maximum(np.abs(roll), np.abs(pitch)) < c.max_tilt_rad)     # на боку луч не про высоту
        z = dist * np.cos(roll) * np.cos(pitch) - c.mount_down + c.floor_top
        if c.floor_step_event:
            self._floor_jump(mask, z)
        self._note(0, mask, z)
        ok = self._update(mask & ~self.suspect[:, 0], np.array([1.0, 0, 0, 0]), z, c.down_sigma, self.floor_age)
        self.floor_age[ok] = 0.0
        self._latched[ok] = False            # фильтр снова принял дальномер (перешёл на новый пол) — ждём следующий скачок

    def _floor_jump(self, mask: np.ndarray, above_floor: np.ndarray) -> None:
        """Перепад пола: замеры подряд расходятся с прогнозом на одну и ту же величину → событие (step, step_sigma).
        Оценку не трогает: фильтр сам перейдёт на новый пол, как и раньше."""
        c = self.c
        ok = mask & np.isfinite(above_floor)
        r = np.where(ok, above_floor, 0.0) - self.x[:, I_Z]
        s = self.P[:, I_Z, I_Z] + c.down_sigma ** 2
        big = ok & (np.abs(r) > np.maximum(c.floor_jump_min_m, c.gate_sigma * np.sqrt(s)))
        self._jump_n[ok & ~big] = 0
        # источник недавно принимался (иначе расхождение — накопленная ошибка самой оценки), удара не было
        cand = big & ~self._latched & (self.floor_age <= c.jump_hold_s) & (self._hit_age > c.floor_jump_quiet_s)
        for i in np.flatnonzero(cand):
            k = self._jump_n[i]
            if k and np.sign(r[i]) != np.sign(self._jump[i, 0]):
                k = 0
            self._jump[i, min(k, c.floor_jump_n - 1)] = r[i]
            self._jump_n[i] = k = k + 1
            if k < c.floor_jump_n:
                continue
            got = self._jump[i, :c.floor_jump_n]
            self._jump_n[i] = 0
            if got.max() - got.min() > c.floor_jump_spread_m + 2 * np.sqrt(s[i]):
                continue                                         # замеры не согласны между собой — набирать заново
            self._latched[i] = True
            if abs(got.mean()) <= c.floor_jump_max_m:
                self.step[i] = -got.mean()                       # дальномер стал короче — пол стал выше
                self.step_sigma[i] = np.sqrt(s[i] + c.down_sigma ** 2 / c.floor_jump_n)

    def pop_floor_step(self) -> tuple[np.ndarray, np.ndarray]:
        """Событие «перепад пола» с прошлого вызова: (Δ, σ), nan — не было. Забирает."""
        out = self.step.copy(), self.step_sigma.copy()
        self.step[:], self.step_sigma[:] = np.nan, np.nan
        return out

    def up(self, mask: np.ndarray, dist: np.ndarray, roll: np.ndarray, pitch: np.ndarray) -> None:
        c = self.c
        mask = mask & (np.maximum(np.abs(roll), np.abs(pitch)) < c.max_tilt_rad)
        v = dist * np.cos(roll) * np.cos(pitch) + c.mount_up                 # = H − z
        lost = mask & (self._seen[:, 1] > c.jump_hold_s)         # крышка пропадала — опора заново
        self._cnt[lost, 1], self.suspect[lost, 1] = 0.0, False
        self._note(1, mask, -v)
        ok = self._update(mask & ~self.suspect[:, 1], np.array([-1.0, 0, 0, 1.0]), v,
                          float(np.hypot(c.up_sigma, c.up_bias_max)), self.lid_age)
        self.lid_age[ok] = 0.0

    def _note(self, j: int, mask: np.ndarray, level: np.ndarray) -> None:
        ok = mask & np.isfinite(level)
        self._val[ok, j], self._seen[ok, j] = level[ok], 0.0

    def _agree(self, mask: np.ndarray, value: np.ndarray) -> None:
        """Расхождение барометра с каждым дальномером: медленное накопление ловит стенку вместо пола
        (в наклонной трубе показание почти не меняется, а барометр показывает подъём)."""
        c = self.c
        dt = np.clip(self._baro_t, 1e-3, 1.0)
        self._baro_t[mask] = 0.0
        for j in (0, 1):
            ok = mask & (self._seen[:, j] <= c.fresh_s + 1e-9)
            if not ok.any():
                continue
            lvl = self._val[:, j]
            m = np.where(ok, value - np.where(ok, lvl, 0.0), 0.0)
            first = ok & (self._cnt[:, j] == 0)
            self._ref[first, j], self._fast[first, j] = m[first], m[first]
            self._hist[ok, j] = np.roll(self._hist[ok, j], -1, axis=1)
            self._hist[ok, j, -1] = value[ok]          # сам барометр: скачок дальномера сюда не попадает
            self._lvl[ok, j] = np.roll(self._lvl[ok, j], -1, axis=1)
            self._lvl[ok, j, -1] = lvl[ok]
            self._cnt[ok, j] += 1
            af = np.maximum(1 - np.exp(-dt / c.agree_fast_s), 1.0 / np.maximum(self._cnt[:, j], 1))
            self._fast[ok, j] += (af * (m - self._fast[:, j]))[ok]
            thr = c.agree_max_m + 2 * c.baro_drift * np.sqrt(self._ref_age[:, j])
            bad = (np.abs(self._fast[:, j] - self._ref[:, j]) > thr) & ok
            onset = bad & ~self.suspect[:, j]
            self._since_onset[onset, j] = 0
            self._since_onset[bad, j] += 1
            # скачок самого барометра — не вина дальномера: опора едет вместе с ним. Проверяется и ещё
            # секунду после начала расхождения, пока после скачка набирается достаточно замеров
            for i in np.flatnonzero(bad & (self._since_onset[:, j] <= c.hist // 2)):
                n = int(min(self._cnt[i, j], c.hist))
                size = step_size(self._hist[i, j, -n:], self._lvl[i, j, -n:], c.baro_sigma, c.step_max_m)
                if size:
                    self._ref[i, j] += size
                    self._fast[i, j] = self._ref[i, j]
                    self._hist[i, j] = value[i]
                    self._lvl[i, j] = lvl[i]
                    bad[i] = onset[i] = self.suspect[i, j] = False
                    if j == 0:
                        self.x[i, I_B] = self._ref[i, 0]
                        self.x[i, I_Z] = value[i] - self._ref[i, 0]
            self.suspect[ok, j] = bad[ok]
            if j == 0 and onset.any():
                # пока расхождение копилось, фильтр верил дальномеру и увёл смещение барометра —
                # вернуть опорное смещение и высоту по барометру
                self.x[onset, I_B] = self._ref[onset, 0]
                self.x[onset, I_Z] = value[onset] - self._ref[onset, 0]
                self.P[onset, I_Z, :] = self.P[onset, :, I_Z] = 0.0
                self.P[onset, I_B, :] = self.P[onset, :, I_B] = 0.0
                self.P[onset, I_Z, I_Z] = c.baro_sigma ** 2 + c.agree_max_m ** 2
                self.P[onset, I_B, I_B] = c.baro_offset_sigma ** 2
            good = ok & ~self.suspect[:, j]
            a_s = np.maximum(1 - np.exp(-dt / c.agree_slow_s), 1.0 / np.maximum(self._cnt[:, j], 1))
            self._ref[good, j] += (a_s * (m - self._ref[:, j]))[good]
            self._ref_age[good, j] = 0.0

    def baro(self, mask: np.ndarray, value: np.ndarray) -> None:
        self._agree(mask & np.isfinite(value), value)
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


def vertical_accel(q: tuple, f: tuple) -> float:
    """Вертикальное ускорение в мировых осях, м/с², из ориентации (w, x, y, z) и удельной силы в осях дрона."""
    w, x, y, z = q
    up = 2 * (x * z - w * y) * f[0] + 2 * (y * z + w * x) * f[1] + (1 - 2 * (x * x + y * y)) * f[2]
    return float(up) - G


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
        self.az, self._az_t = np.nan, -np.inf
        self.e.reset(np.ones(1, bool))

    @property
    def ready(self) -> bool:
        return self.ref is not None

    def _advance(self, t: float) -> None:
        if self.t is not None and t > self.t:
            az = self.az if t - self._az_t <= self.c.fresh_s else np.nan
            self.e.predict(t - self.t, np.array([az]))
        self.t = t if self.t is None else max(self.t, t)

    def accel(self, t: float, az: float) -> None:
        """Вертикальное ускорение (vertical_accel); действует до следующего замера."""
        if self.ready:
            self._advance(t)
            if abs(az) > self.c.impact_mps2:                   # всплеск учесть один раз
                self.e.predict(0.0, np.array([az]))
                az = np.nan
        self.az, self._az_t = az, t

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

    def floor_step(self) -> list[float]:
        """Событие «перепад пола» с прошлого вызова: [Δ, σ]; не было или ключ выключен — nan."""
        d, sg = self.e.pop_floor_step()
        return [float(d[0]), float(sg[0])]
