"""Тесты help_scripts/stand_passport.py (WORM1 B1-7): подгонка моделей на синтетике с
известным ответом, правила «не измерено», сравнение паспортов."""
from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

SIM = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location("stand_passport",
                                               SIM / "help_scripts" / "stand_passport.py")
sp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sp)

DT = 0.02


def _plant(u: np.ndarray, k: float, delay: float, tau: float, dt: float = DT) -> np.ndarray:
    """Эталон: K/(τs+1)·e^{-Ls}, точная дискретизация."""
    a = math.exp(-dt / tau)
    n = int(round(delay / dt))
    ud = np.r_[np.full(n, u[0]), u[:len(u) - n]]
    y = np.zeros(len(u))
    for i in range(1, len(u)):
        y[i] = a * y[i - 1] + (1 - a) * k * ud[i - 1]
    return y


def _excitation(n: int, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    u = np.zeros(n)
    i = 0
    while i < n:
        hold = int(rng.integers(20, 150))
        u[i:i + hold] = rng.uniform(-0.5, 0.5)
        i += hold
    return u


@pytest.mark.parametrize("k,delay,tau", [(1.0, 0.10, 0.50), (0.75, 0.36, 0.12), (1.1, 0.0, 0.25)])
def test_fopdt_recovers_known_plant(k: float, delay: float, tau: float) -> None:
    segs = []
    for seed in (1, 2, 3):
        u = _excitation(3000, seed)
        segs.append((u, _plant(u, k, delay, tau)))
    fo = sp.fit_fopdt(segs, DT)
    assert fo["K"] == pytest.approx(k, rel=0.02)
    assert fo["L"] == pytest.approx(delay, abs=DT)             # разрешение сетки
    assert fo["tau"] == pytest.approx(tau, rel=0.10)           # сетка τ геометрическая
    assert fo["r2"] > 0.99


def test_fopdt_survives_measurement_noise() -> None:
    rng = np.random.default_rng(0)
    u = _excitation(8000, 5)
    y = _plant(u, 0.9, 0.2, 0.3) + rng.normal(0, 0.03, len(u))
    fo = sp.fit_fopdt([(u, y)], DT)
    assert fo["K"] == pytest.approx(0.9, rel=0.05)
    assert fo["L"] + fo["tau"] == pytest.approx(0.5, abs=0.06)  # сумма устойчивее слагаемых


def test_fopdt_without_excitation_returns_none() -> None:
    assert sp.fit_fopdt([(np.zeros(500), np.random.default_rng(1).normal(0, 0.01, 500))], DT) is None


def test_sopdt_recovers_underdamped_plant() -> None:
    from scipy.signal import cont2discrete, lfilter
    w, z, k = 4.0, 0.4, 0.8
    bd, ad, _ = cont2discrete(([k * w * w], [1.0, 2 * z * w, w * w]), DT, method="zoh")
    u = _excitation(6000, 9)
    y = lfilter(bd.ravel(), ad, u)
    so = sp.fit_sopdt([(u, y)], DT)
    assert so["K"] == pytest.approx(k, rel=0.08)
    assert so["omega"] == pytest.approx(w, rel=0.25)           # шаг сетки ω ~18%
    assert so["zeta"] == pytest.approx(z, abs=0.11)


def test_entries_low_r2_is_not_measured_not_a_number() -> None:
    """Плохая подгонка числом в паспорт не идёт (правило задания)."""
    fo = {"K": 4.4, "L": 0.6, "tau": 0.02, "rms": 1.0, "r2": 0.21, "n": 100, "l_resolution": 0.05}
    e = sp.response_entries(fo, None, "x/x", "тест", "источник")
    assert e["fopdt"]["value"] is None and "r2=0.21" in e["fopdt"]["not_measured"]


def test_entries_below_log_resolution_gives_only_upper_bound() -> None:
    fo = {"K": 0.95, "L": 0.0, "tau": 0.02, "rms": 0.1, "r2": 0.9, "n": 100, "l_resolution": 0.05}
    e = sp.response_entries(fo, None, "x/x", "тест", "источник", resolution_s=0.1)
    assert e["fopdt"]["value"] is None
    assert e["lag_upper_bound"]["value"] == pytest.approx(0.1)


def test_every_number_has_unit_method_and_source() -> None:
    fo = {"K": 1.0, "L": 0.1, "tau": 0.5, "rms": 0.01, "r2": 0.99, "n": 100, "l_resolution": 0.02}
    e = sp.response_entries(fo, None, "(м/с)/(м/с)", "способ", "источник")
    for key, rec in sp.flatten(e).items():
        assert rec["value"] is not None and rec["unit"] and rec["method"] and rec["source"], key


def test_flying_segments_from_events() -> None:
    ev = [(10.0, "episode_reset", "0,0,0"), (30.0, "episode_ready", "1"),
          (50.0, "collision", "1"), (51.0, "collision", "1"), (52.0, "episode_reset", "0,0,0"),
          (60.0, "episode_ready", "0"),                          # провал reset — не полёт
          (80.0, "episode_ready", "1"), (80.5, "collision", "1"),  # короче 1 с — отброшен
          (100.0, "episode_ready", "1")]
    assert sp.flying_segments(ev, t_end=130.0) == [(30.0, 50.0), (100.0, 130.0)]


def test_stream_stats_rate_and_gap() -> None:
    t = np.r_[np.arange(0, 10, 0.05), np.arange(10.4, 20, 0.05)]   # 20 Гц с дырой 0.45 с
    s = sp.stream_stats(t, [(0.0, 20.0)], "tof", "src")
    assert s["rate"]["value"] == pytest.approx(20.0, rel=1e-3)
    assert s["period_max"]["value"] == pytest.approx(0.45, abs=0.01)


def test_diff_reports_changes_above_threshold(tmp_path, capsys) -> None:
    def write(name, tau, extra=None):
        d = {"chain": {"tau": sp.num(tau, "с", "m", "s"), "gain": sp.num(1.0, "—", "m", "s")}}
        if extra:
            d["chain"]["new"] = sp.num(extra, "с", "m", "s")
        (tmp_path / name).write_text(yaml.safe_dump(d, allow_unicode=True))
        return str(tmp_path / name)
    old, new = write("a.yaml", 0.50), write("b.yaml", 0.60, extra=3.0)
    assert sp.cmd_diff(old, new, 0.10) == 0
    out = capsys.readouterr().out
    assert "chain.tau: 0.5 → 0.6" in out and "+20%" in out
    assert "chain.gain" not in out                              # не изменилось
    assert "+ chain.new" in out
    assert sp.cmd_diff(old, new, 0.50) == 0
    assert "chain.tau" not in capsys.readouterr().out           # ниже порога 50%
