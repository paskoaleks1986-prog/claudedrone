#!/usr/bin/env python3
"""land_target.py — цель посадки от слоя картографа (серия P, P-S1, TASK-213). Модуль без ROS (numpy, yaml).

ОДИН код для стенда (worm_land_target_node, рекордер) и быстрой среды worm-env (грузит этот файл по пути,
как cone_reduce из tof_model.py) — формула ошибки, правила выдачи и итог посадки не расходятся.

Пилот точку посадки не помнит и не ищет: на время КОМАНДЫ ПОСАДКИ он получает готовую ошибку до цели
и сводит её к нулю. Интерфейс один для заменителя (истина симулятора) и будущего картографа:

    land_target = (ex, ey, epsi, valid)
      ex, ey — вектор ОТ ДРОНА К ТОЧКЕ ПОСАДКИ в осях корпуса, м (x вперёд, y влево);
      epsi   — wrap(курс посадки − курс дрона), рад (+ — довернуть против часовой);
      valid  — 1, если отсчёт есть; иначе 0 и остальные три числа — нули.

Правила выдачи (согласовано с rl-lab, hiha #1053–1055):
  * нет команды посадки на текущем шаге → строго (0, 0, 0, 0); очередь задержки при этом очищается,
    «хвоста» прошлой посадки нет;
  * команда появилась → первый отсчёт снимается сразу, к пилоту приходит через delay_s; до его прихода
    valid = 0 (так будет и у настоящего картографа);
  * отсчёты идут с частотой rate_hz, между ними держится последний пришедший (ошибка НА МОМЕНТ ЗАМЕРА,
    не пересчитывается под текущую позу);
  * точку посадки переписали → очередь очищается.

Источник — source: truth | carto. truth — истина симулятора с шумом (σ по месту на каждую ось и по курсу,
независимо на каждый отсчёт). carto — значения и σ отдаёт картограф: set_external(); здесь они только
проходят через те же правила: без команды посадки — нули, старше carto_timeout_s или valid = 0 — нули.
Своих шума и задержки заменитель к картографу НЕ добавляет.

σ по трём осям (м, м, рад) — ОТДЕЛЬНОЕ поле sigma, не часть land_target (там 4 числа, на них учится пилот;
TASK-218). Где цели нет (valid = 0), σ большая: sigma_unknown_m / sigma_unknown_deg (правило протокола
«пилот ↔ картограф»: valid = 0 и большая σ, а не уверенное неверное число). У truth σ — заданный шум
отсчёта; ошибку от задержки он не включает.
Числа по умолчанию — config/land_target.yaml, не в коде.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields
from pathlib import Path

import numpy as np
import yaml

_DEFAULT_YAML = Path(__file__).resolve().parents[3] / "config" / "land_target.yaml"
FIELDS = ("ex", "ey", "epsi", "valid")
SOURCES = ("truth", "carto")
POINTS = ("start", "random")


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def error_true(pos: np.ndarray, yaw: np.ndarray, point: np.ndarray) -> np.ndarray:
    """Истинная ошибка до точки посадки — ОДНА формула для среды, записи стенда и экзамена.
    pos (N, 2), yaw (N,), point (N, 3) x, y, курс → (N, 3) ex, ey, epsi (оси и знаки — см. шапку)."""
    dx, dy = point[:, 0] - pos[:, 0], point[:, 1] - pos[:, 1]
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([c * dx + s * dy, -s * dx + c * dy, wrap(point[:, 2] - yaw)], axis=1)


@dataclass(frozen=True)
class LandTargetConfig:
    source: str             # truth | carto
    sigma_m: float          # шум отсчёта по месту, на каждую ось, м (0 — чистая истина)
    sigma_deg: float        # шум отсчёта по курсу, °
    rate_hz: float          # частота отсчётов
    delay_s: float          # от замера до прихода к пилоту, с
    point: str              # точка посадки эпизода: start — поза старта | random — случайная рядом
    point_radius_m: float   # random: точка в круге этого радиуса от старта, в прямой видимости
    point_clearance_m: float  # random: не ближе к поверхности, м
    point_yaw_deg: float    # random: курс посадки = курс старта ± столько, °
    sigma_unknown_m: float    # σ по месту, когда цели нет (valid = 0)
    sigma_unknown_deg: float  # σ по курсу, когда цели нет, °
    carto_timeout_s: float    # carto: значение старше этого — valid = 0

    @classmethod
    def load(cls, over: dict | None = None, path: Path | None = None) -> "LandTargetConfig":
        """Числа из config/land_target.yaml стенда, поверх — словарь over (ключи те же)."""
        p = Path(path or _DEFAULT_YAML)
        base = dict(yaml.safe_load(p.read_text())["land_target"]) if p.is_file() else {}
        base.update({k: v for k, v in (over or {}).items() if k != "enabled"})
        names = [f.name for f in fields(cls)]
        miss = [k for k in names if k not in base]
        if miss:
            raise ValueError(f"land_target: нет ключей {miss} (файл {p}{'' if p.is_file() else ' не найден'})")
        extra = [k for k in base if k not in names]
        if extra:
            raise ValueError(f"land_target: неизвестные ключи {extra}")
        c = cls(**{k: (str(base[k]) if k in ("source", "point") else float(base[k])) for k in names})
        if c.source not in SOURCES:
            raise ValueError(f"land_target.source={c.source!r} — допустимо {', '.join(SOURCES)}")
        if c.point not in POINTS:
            raise ValueError(f"land_target.point={c.point!r} — допустимо {', '.join(POINTS)}")
        if c.rate_hz <= 0 or c.delay_s < 0 or c.sigma_m < 0 or c.sigma_deg < 0 or c.carto_timeout_s <= 0:
            raise ValueError("land_target: rate_hz > 0, delay_s ≥ 0, sigma ≥ 0, carto_timeout_s > 0")
        return c


class LandTarget:
    """Заменитель картографа для N сред (на стенде N = 1). update() зовётся с постоянным шагом sim_dt."""

    def __init__(self, n: int, cfg: LandTargetConfig, sim_dt: float, seed: int | None = None) -> None:
        self.n, self.cfg, self.sim_dt = n, cfg, sim_dt
        self.rng = np.random.default_rng(seed)
        self.period = 1.0 / cfg.rate_hz
        self.lag = int(round(cfg.delay_s / sim_dt))
        self._D = self.lag + 2
        self._ring = np.zeros((self._D, n, 4))            # отсчёт, удержанный на каждом шаге симуляции
        self._ri = 0
        self._held = np.zeros((n, 4))
        self._since = np.full(n, np.inf)                  # время с последнего отсчёта, с
        self._point = np.zeros((n, 3))                    # точка, по которой снята очередь
        self._arn = np.arange(n)
        self.point = np.zeros((n, 3))                     # точка посадки x, y, курс — можно переписать
        self.cmd = np.zeros(n, bool)                      # команда посадки — выставляет вызывающий
        self.value = np.zeros((n, 4))                     # то, что видит пилот
        self._unknown = np.array([cfg.sigma_unknown_m, cfg.sigma_unknown_m, np.radians(cfg.sigma_unknown_deg)])
        self.sigma = np.tile(self._unknown, (n, 1))       # σ по ex, ey, epsi — отдельное поле
        self._ext = np.zeros((n, 4))                      # carto: последнее, что отдал картограф
        self._ext_sigma = np.tile(self._unknown, (n, 1))
        self._ext_age = np.full(n, np.inf)

    def _clear(self, mask: np.ndarray) -> None:
        self._ring[:, mask] = 0.0
        self._held[mask] = 0.0
        self._since[mask] = np.inf
        self.value[mask] = 0.0
        self.sigma[mask] = self._unknown

    def set_external(self, value: np.ndarray, sigma: np.ndarray, mask: np.ndarray | None = None) -> None:
        """source: carto — картограф отдаёт value (N, 4) ex, ey, epsi, valid и sigma (N, 3) м, м, рад.
        mask — для каких сред это новый отсчёт (None — для всех). Не-числа в строке → valid = 0."""
        if self.cfg.source != "carto":
            raise ValueError("set_external: только при land_target.source=carto")
        m = np.ones(self.n, bool) if mask is None else np.asarray(mask, bool)
        v = np.asarray(value, float).reshape(self.n, 4)
        sg = np.asarray(sigma, float).reshape(self.n, 3)
        good = np.isfinite(v).all(axis=1) & np.isfinite(sg).all(axis=1) & (sg >= 0).all(axis=1)
        self._ext[m] = np.where(good[:, None], v, 0.0)[m]
        self._ext_sigma[m] = np.where(good[:, None], sg, self._unknown)[m]
        self._ext_age[m] = 0.0

    def reset(self, mask: np.ndarray, point: np.ndarray) -> None:
        """Новый эпизод: точка посадки point (N, 3) для сред mask, команда снята, очередь пуста."""
        self.point[mask] = point[mask]
        self._point[mask] = point[mask]
        self.cmd[mask] = False
        self._ext_age[mask] = np.inf                      # отсчёт картографа прошлого эпизода не годится
        self._clear(mask)

    def error_true(self, pos: np.ndarray, yaw: np.ndarray) -> np.ndarray:
        return error_true(pos, yaw, self.point)

    def update(self, pos: np.ndarray, yaw: np.ndarray, dt: float) -> None:
        """Шаг времени dt (шаг симуляции): отсчёты по расписанию, задержка, выдача."""
        cmd = np.asarray(self.cmd, bool)
        if self.cfg.source == "carto":
            valid = cmd & (self._ext_age <= self.cfg.carto_timeout_s + 1e-9) & (self._ext[:, 3] > 0.5)
            self.value = np.where(valid[:, None], np.c_[self._ext[:, :3], np.ones(self.n)], 0.0)
            self.sigma = np.where(valid[:, None], self._ext_sigma, self._unknown)
            self._ext_age += dt
            return
        moved = (self.point != self._point).any(axis=1)
        off = ~cmd | moved
        if off.any():
            self._clear(off)
            self._point[moved] = self.point[moved]
        self._since[cmd] += dt
        due = cmd & (self._since >= self.period - 1e-9)
        if due.any():
            c = self.cfg
            e = error_true(pos, yaw, self.point)
            if c.sigma_m > 0 or c.sigma_deg > 0:
                e = e + self.rng.normal(0.0, 1.0, e.shape) * np.array([c.sigma_m, c.sigma_m, np.radians(c.sigma_deg)])
                e[:, 2] = wrap(e[:, 2])
            self._held[due, :3], self._held[due, 3] = e[due], 1.0
            self._since[due] = np.where(np.isfinite(self._since[due]), self._since[due] - self.period, 0.0)
        if dt > 0.0:
            self._ri = (self._ri + 1) % self._D
        self._ring[self._ri] = self._held
        out = self._ring[(self._ri - self.lag) % self._D]
        self.value = np.where(cmd[:, None], out, 0.0)
        noise = np.array([self.cfg.sigma_m, self.cfg.sigma_m, np.radians(self.cfg.sigma_deg)])
        self.sigma = np.where(self.value[:, 3:4] > 0.5, noise, self._unknown)


def landing_result(cols: dict, touch_rows: list[int]) -> dict | None:
    """Итог посадки по записи эпизода — для meta.json. cols — колонки записи (x, y, yaw, vz_gt, land_cmd,
    land_px, land_py, land_pyaw); touch_rows — строки касания пола (worm_truth.episode_truth, floor_touches).
    Берётся ПЕРВОЕ касание при команде посадки: промах по месту и курсу в этот момент (истина, та же
    формула error_true) и вертикальная скорость касания. Команды посадки в записи не было — None."""
    def col(name):
        return np.asarray(cols.get(name, []), float)

    cmd = col("land_cmd")
    if not len(cmd) or not np.nansum(cmd > 0.5):
        return None
    out = {"cmd_rows": int(np.nansum(cmd > 0.5)), "cmd_first_row": int(np.flatnonzero(cmd > 0.5)[0]),
           "touched": False}
    rows = [i for i in touch_rows if i < len(cmd) and cmd[i] > 0.5]
    if not rows:
        return out
    i = rows[0]
    e = error_true(np.array([[col("x")[i], col("y")[i]]]), np.array([col("yaw")[i]]),
                   np.array([[col("land_px")[i], col("land_py")[i], col("land_pyaw")[i]]]))[0]
    vz = col("vz_gt")
    out.update(touched=True, touch_row=int(i), touch_ex_m=round(float(e[0]), 4), touch_ey_m=round(float(e[1]), 4),
               miss_m=round(float(np.hypot(e[0], e[1])), 4), miss_yaw_deg=round(float(np.degrees(e[2])), 2),
               touch_vz=round(float(vz[i - 1]), 3) if len(vz) > i and i > 0 and np.isfinite(vz[i - 1]) else None)
    return out


class LandAlign:
    """ПРОВЕРОЧНОЕ управление посадкой по цели (не пилот и не образец для него): сводит ошибку land_target
    к нулю наклоном и рысканием. Чистая логика без ROS — одна для скрипта серии стенда и проверки в среде.
    Вход — то, что видит пилот: (ex, ey, epsi, valid). Скорость сближения — сглаженная разность отсчётов
    (vel_tau 0.1 с: при 0.4 с контур на стенде качался ±0.3 м, промах 24–36 см против 4 см; TASK-220);
    постоянный снос (ошибка оценки наклона автопилота, ~0.1 м/с²) снимает накопитель.
    Выход — (roll, pitch, yaw_rate) в знаках worm_cmd_node: pitch + → ускорение вперёд, roll + → вправо,
    yaw_rate + → против часовой. Нет отсчёта (valid = 0) — нули."""

    G = 9.81

    def __init__(self, *, kp: float = 1.0, kd: float = 1.8, tilt_max: float = math.radians(5.0),
                 k_yaw: float = 1.0, yaw_rate_max: float = 0.6, vel_tau: float = 0.1,
                 ki: float = 0.5, i_max: float = 0.6) -> None:
        self.kp, self.kd, self.tilt_max, self.ki, self.i_max = kp, kd, tilt_max, ki, i_max
        self.k_yaw, self.yaw_rate_max, self.vel_tau = k_yaw, yaw_rate_max, vel_tau
        self.reset()

    def reset(self) -> None:
        self._e: tuple[float, float] | None = None
        self._t = 0.0
        self._d = [0.0, 0.0]
        self._i = [0.0, 0.0]

    def update(self, t: float, target) -> tuple[float, float, float]:
        ex, ey, epsi, valid = (float(v) for v in target[:4])
        if valid < 0.5:
            self.reset()
            return 0.0, 0.0, 0.0
        if self._e is None:
            self._e, self._t = (ex, ey), t
        elif (ex, ey) != self._e and t > self._t:              # новый отсчёт
            dt = t - self._t
            a = 1.0 - math.exp(-dt / self.vel_tau)
            # отсчёты в осях корпуса: при повороте вектор крутится — для малых скоростей рыскания пренебрегаем
            self._d = [self._d[i] + a * ((v - self._e[i]) / dt - self._d[i]) for i, v in enumerate((ex, ey))]
            self._i = [max(-self.i_max, min(self.i_max, self._i[i] + self.ki * v * dt)) for i, v in enumerate((ex, ey))]
            self._e, self._t = (ex, ey), t
        lim = lambda v, m: max(-m, min(m, v))                    # noqa: E731
        pitch = lim((self.kp * ex + self.kd * self._d[0] + self._i[0]) / self.G, self.tilt_max)
        roll = lim(-(self.kp * ey + self.kd * self._d[1] + self._i[1]) / self.G, self.tilt_max)
        return roll, pitch, lim(self.k_yaw * epsi, self.yaw_rate_max)
