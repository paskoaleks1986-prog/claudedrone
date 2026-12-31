"""Журнал состояний полёта (TASK-224, шаг 2) — один код на стенд и быструю среду.

Два источника одним автоматом: state_true — по истине (поза, скорость, зазор до стены), state_est — только по
бортовому (акселерометр, наклон против заданного, оценка высоты). Одна колонка-перечисление, без масок.
Приоритет: на боку > удар > падение > касание стены > на земле / взлёт / полёт / сел.
Правило «на боку» для борта — проверка аварии ArduPilot (наклон разошёлся с заданным и нет ускорения)."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

STATES = ("ground", "takeoff", "flight", "wall_contact", "impact", "fall", "on_side", "landed")
GROUND, TAKEOFF, FLIGHT, WALL, IMPACT, FALL, ON_SIDE, LANDED = range(len(STATES))
BAD = (IMPACT, FALL, ON_SIDE)          # расчётам высоты и увода в этих состояниях не верить


@dataclass(frozen=True)
class StateConfig:
    ground_z_m: float        # высота над полом не больше — стоит
    takeoff_z_m: float       # взлёт закончен выше этой высоты
    contact_gap_m: float     # зазор по кончикам винтов не больше — касание стены (только истина)
    impact_mps2: float       # модуль удельной силы больше — удар
    impact_hold_s: float
    fall_acc_mps2: float     # модуль удельной силы меньше — опоры нет
    fall_s: float            # …дольше — падение
    side_err_deg: float      # наклон разошёлся с заданным больше
    side_acc_mps2: float     # и ускорение (без g) меньше
    side_s: float            # …дольше — на боку (борт)
    side_tilt_deg: float     # наклон больше — на боку (истина сразу, борт — дольше side_tilt_s)
    side_tilt_s: float
    trust_after_s: float     # после удара, падения, «на боку» не верить ещё столько
    untrusted_sigma_m: float # σ высоты, пока не верим
    truth_dv_mps: float      # истина: скачок скорости за шаг записи больше — удар

    @classmethod
    def load(cls, path: str | Path) -> "StateConfig":
        d = yaml.safe_load(Path(path).read_text())["flight_state"]
        return cls(**{k: float(d[k]) for k in cls.__dataclass_fields__})


class FlightState:
    def __init__(self, cfg: StateConfig, n: int, truth: bool = False) -> None:
        self.c, self.n, self.truth = cfg, n, truth
        self.state = np.zeros(n, int)
        self._flew, self._up = np.zeros(n, bool), np.zeros(n, bool)   # отрывался; набрал высоту взлёта
        self._fall_t, self._side_t = np.zeros(n), np.zeros(n)
        self._tip_t = np.zeros(n)
        self._impact_left, self._distrust = np.zeros(n), np.zeros(n)

    def reset(self, mask: np.ndarray) -> None:
        self.state[mask] = GROUND
        self._flew[mask], self._up[mask] = False, False
        for a in (self._fall_t, self._side_t, self._tip_t, self._impact_left, self._distrust):
            a[mask] = 0.0

    def update(self, dt: float, z: np.ndarray, tilt: np.ndarray, tilt_err: np.ndarray, f_norm: np.ndarray,
               a_norm: np.ndarray, gap: np.ndarray | None = None) -> np.ndarray:
        """z — высота над полом, м; tilt — наклон, рад; tilt_err — расхождение с заданным, рад (истина:
        не нужно); f_norm — модуль удельной силы (g в покое, 0 в падении); a_norm — модуль ускорения без g;
        gap — зазор до стены по кончикам винтов (только истина). nan — данных нет."""
        c = self.c
        on_ground = z <= c.ground_z_m
        self._flew |= ~on_ground
        self._up |= z >= c.takeoff_z_m
        f = np.nan_to_num(f_norm, nan=9.81)
        self._impact_left = np.where(f > c.impact_mps2, c.impact_hold_s, np.maximum(self._impact_left - dt, 0.0))
        self._fall_t = np.where((f < c.fall_acc_mps2) & ~on_ground, self._fall_t + dt, 0.0)
        if self.truth:
            side = np.nan_to_num(tilt) > np.radians(c.side_tilt_deg)
        else:
            off = (np.nan_to_num(tilt_err) > np.radians(c.side_err_deg)) & (np.nan_to_num(a_norm) < c.side_acc_mps2)
            self._side_t = np.where(off, self._side_t + dt, 0.0)
            # уже признанный «на боку» остаётся им, пока наклон не вернулся
            side = (self._side_t >= c.side_s - 1e-9) | ((self.state == ON_SIDE) & off)
            # опрокидывание с работающими моторами: ускорение не мало, а наклон такой не задают никогда
            # (эталон 2026-12-31_fast_descent: крен 90°, 1.5 с падения — правило ArduPilot молчало)
            self._tip_t = np.where(np.nan_to_num(tilt) > np.radians(c.side_tilt_deg), self._tip_t + dt, 0.0)
            side |= self._tip_t >= c.side_tilt_s - 1e-9
        s = np.where(on_ground, np.where(self._flew, LANDED, GROUND), np.where(self._up, FLIGHT, TAKEOFF))
        if gap is not None:
            s = np.where(np.nan_to_num(gap, nan=np.inf) <= c.contact_gap_m, WALL, s)
        s = np.where(self._fall_t >= c.fall_s - 1e-9, FALL, s)
        s = np.where(self._impact_left > 0, IMPACT, s)
        self.state = np.where(side, ON_SIDE, s)
        bad = np.isin(self.state, BAD)
        self._distrust = np.where(bad, c.trust_after_s, np.maximum(self._distrust - dt, 0.0))
        return self.state

    @property
    def trusted(self) -> np.ndarray:
        return self._distrust <= 0.0


def specific_force(vel: np.ndarray, prev: np.ndarray, dt: float, cfg: StateConfig, dv_impact: float
                   ) -> tuple[np.ndarray, np.ndarray]:
    """Для ИСТИНЫ: из скоростей (N, 3) в мире → (модуль удельной силы, модуль ускорения). Скачок скорости
    больше dv_impact за шаг — удар (производная на шаге записи размазывает всплеск)."""
    dv = vel - prev
    a = dv / max(dt, 1e-6)
    f = np.linalg.norm(a + np.array([0.0, 0.0, 9.80665]), axis=-1)
    f = np.where(np.linalg.norm(dv, axis=-1) > dv_impact, cfg.impact_mps2 + 1.0, f)
    return f, np.linalg.norm(a, axis=-1)
