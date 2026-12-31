"""TASK-223: оценка высоты по нижнему и верхнему дальномерам и барометру."""
import dataclasses
from pathlib import Path

import numpy as np
import pytest

from drone_sim import altitude as A

CFG = A.AltConfig.load(Path(__file__).resolve().parents[3] / "config" / "tof_model.yaml")
N, DT = 32, 0.02


def fly(lid: float, z_to: float, *, climb: float = 0.5, noise: bool = True, seed: int = 1, spoil=None,
        back: bool = False, hover: float = 0.0):
    """Подъём с 1 м до z_to; → по шагам: истина, оценка, σ, источники."""
    s, e = A.Sensors(CFG, N, seed=seed, noise=noise), A.HeightEstimator(CFG, N)
    every = np.ones(N, bool)
    s.reset(every)
    e.reset(every, 1.0)
    rng = np.random.default_rng(seed + 1)
    zero, out, z = np.zeros(N), [], 1.0
    t_end = 3.0 + (z_to - 1.0) / climb + hover
    t_top = t_end
    if back:
        t_end += (z_to - 1.0) / climb + 2.0
    for k in range(int(t_end / DT)):
        z = min(z_to, 1.0 + max(0.0, k * DT - 2.0) * climb)
        if back and k * DT > t_top:
            z = max(1.0, z_to - (k * DT - t_top) * climb)
        zz = np.full(N, z)
        up, du, baro, db = s.sample(zz, zero, zero, np.full(N, lid), DT)
        d = z + CFG.mount_down - CFG.floor_top + (CFG.down_sigma * rng.standard_normal(N) if noise else 0.0)
        down = np.where(d <= 8.0, d, np.nan)
        if spoil is not None:
            down, up, baro = spoil(k * DT, down, up, baro)
        e.predict(DT)
        e.down(every, down, zero, zero)
        e.up(du, up, zero, zero)
        e.baro(db, baro)
        out.append((z, e.z.copy(), e.sigma_z.copy(), e.sources().copy()))
    return [np.array(v) for v in zip(*out)]


def test_tube_20m_blind_zone_grows_sigma_and_lid_brings_it_back() -> None:
    z, est, sig, src = fly(20.0, 18.0)
    blind = (z > 8.1) & (z < 11.8)
    assert not src[blind].any()                                           # не видно ни пола, ни крышки
    lid = z > 12.5
    assert src[lid, :, 1].mean() > 0.99 and not src[lid, :, 0].any()
    s = np.median(sig, axis=1)
    assert s[blind][-1] > 3 * np.median(s[(z > 3) & (z < 7)])             # σ растёт в слепой зоне
    # крышка держит изменения высоты: σ перестаёт расти. До прежней не падает — высота крышки неизвестна,
    # абсолютную высоту возвращает только пол (проверка ниже)
    assert s[-1] < 0.85 * s[blind][-1]
    err = np.abs(est - z[:, None])
    assert np.median(err[(z > 2) & (z < 7)]) < 0.02
    assert np.percentile(err[blind], 95) < 0.6 and np.median(err[-50:]) < 0.25


def test_tube_20m_floor_again_restores_height() -> None:
    z, est, sig, src = fly(20.0, 18.0, back=True)
    assert src[-50:, :, 0].all()
    assert np.median(sig[-1]) < 0.02 and np.percentile(np.abs(est - z[:, None])[-50:], 95) < 0.03


def test_tube_10m_always_sees_something() -> None:
    z, est, _, src = fly(10.0, 9.4)
    assert src[50:].any(axis=2).all()
    assert np.percentile(np.abs(est - z[:, None])[50:], 95) < 0.15


def test_no_lid_no_up_returns() -> None:
    _, _, _, src = fly(np.inf, 5.0)
    assert not src[:, :, 1].any() and src[50:, :, 0].mean() > 0.99


def test_spoiled_input_outliers_dropouts_and_baro_offset() -> None:
    rng = np.random.default_rng(7)

    def spoil(t, down, up, baro):
        down = np.where(rng.random(N) < 0.3, np.nan, down)                # пропуски
        if 4.0 < t < 4.5:
            down = down - 0.5                                             # выступ под лучом
        return down, up, baro + 1.0 * (t > 5.0)                           # барометр скакнул на 1 м
    z, est, _, _ = fly(np.inf, 3.0, spoil=spoil, hover=8.0)
    err = np.abs(est - z[:, None])
    t = np.arange(len(z)) * DT
    assert np.percentile(err[(t > 2) & (t < 5)], 99) < 0.15                # пропуски и выступ не сбивают
    # помеха под лучом и скачок барометра на 1 м подряд: почти все среды возвращаются за секунды; редкую
    # (1 из 32 при этих seed) скачок принимает за стенку и держится на барометре — известное ограничение
    assert int((err[-50:].max(axis=0) < 0.05).sum()) >= N - 2
    assert err[t > 5].max() < 1.2



def test_stand_wrapper_zeroes_baro_on_first_floor_reading() -> None:
    a = A.StandAlt(CFG)
    pa = 101000.0
    a.down(0.0, 1.0)                      # давления ещё нет — оценки нет
    assert not a.ready
    a.pressure(0.0, pa)
    for k in range(1, 200):
        t = k * 0.02
        a.down(t, 1.0 + CFG.mount_down - CFG.floor_top)
        a.pressure(t, pa)
    z, _, sig, floor, lid = a.state()
    assert a.ready and abs(z - 1.0) < 0.02 and sig < 0.05 and floor == 1.0 and lid == 0.0
    for k in range(200, 700):             # дальномеры молчат, давление упало на метр подъёма
        a.pressure(k * 0.02, pa - 12.0)
        a.down(k * 0.02, float("inf"))
    z, _, sig2, floor, _ = a.state()
    assert floor == 0.0 and sig2 > 3 * sig and 1.6 < z < 2.4
    a.reset()
    assert not a.ready


def test_wall_under_the_beam_in_tilted_tube_does_not_hold_height() -> None:
    """Наклонная труба: луч вниз упёрся в стенку и при подъёме показывает одно и то же."""
    def spoil(t, down, up, baro):
        return (np.minimum(down, 3.0) if t > 2.0 else down), up, baro      # стенка в 3 м под дроном
    z, est, sig, src = fly(np.inf, 7.0, spoil=spoil)
    assert np.percentile(np.abs(est - z[:, None])[-50:], 95) < 0.6          # держится на барометре
    assert not src[-50:, :, 0].any() and np.median(sig[-1]) > 0.05          # и знает, что пола не видит


def test_sudden_wall_under_the_beam_is_not_a_baro_step() -> None:
    """Дрон ушёл вбок над стенкой: дальномер скачком 6 → 2 м, барометр на месте (полёт на стенде 2026-12-30)."""
    def spoil(t, down, up, baro):
        return (np.minimum(down, 2.0) if t > 14.0 else down), up, baro
    z, est, _, src = fly(np.inf, 6.0, spoil=spoil, hover=10.0)
    t = np.arange(len(z)) * DT
    after = t > 13.0
    assert np.percentile(np.abs(est - z[:, None])[after], 99) < 0.4
    assert not src[t > 14.5, :, 0].any()


@pytest.mark.parametrize("after", ["const", "none", "noise"])
@pytest.mark.parametrize("frozen,imu,tol", [(True, True, 0.3), (False, True, 0.5), (True, False, 0.3)])
def test_fall_does_not_leave_height_wrong(after: str, frozen: bool, imu: bool, tol: float) -> None:
    """Падение с 6 м и удар (живые записи 30–31.12: оценка осталась на −2.8 и 1.0 м). Вниз после падения —
    постоянное число, «нет отклика» или шум; без поправки Шмидта держится на одном акселерометре."""
    c = dataclasses.replace(CFG, blind_bias_frozen=frozen)
    rng = np.random.default_rng(1)
    p = lambda h: 101325.0 * (1.0 - h / 44330.0) ** (1.0 / 0.1903)
    a, dt, t = A.StandAlt(c), 0.02, 0.0
    while t < 12.0:                                              # взлёт и висение на 6 м
        z = min(6.0, t)
        a.pressure(t, p(z))
        a.down(t, z + c.mount_down - c.floor_top)
        if imu:
            a.accel(t, 0.0)
        t += dt
    a.roll, t0, z, vz = np.pi / 2, t, 6.0, 0.0
    while t < t0 + 20.0:
        az = -A.G if z > 0.2 else (-vz / dt if vz < 0 else 0.0)  # свободное падение, затем удар
        vz = 0.0 if z <= 0.2 else vz - A.G * dt
        z = max(0.2, z + vz * dt)
        if imu:
            a.accel(t, az + rng.normal(0.0, 0.3))
        a.pressure(t, p(z + rng.normal(0.0, 0.05)))
        a.down(t, {"const": 0.48, "none": np.nan, "noise": rng.uniform(0.2, 4.0)}[after])
        t += dt
    assert abs(a.state()[0] - 0.2) < tol, a.state()



def _over_step(cfg, floor_at, z_at, t_end: float = 12.0, seed: int = 3):
    """Полёт над полом переменного уровня: floor_at(t), z_at(t) — высота над уровнем старта →
    (t, оценка z, события Δ, их σ); события — nan, где не было."""
    s, e = A.Sensors(cfg, N, seed=seed), A.HeightEstimator(cfg, N)
    every, zero = np.ones(N, bool), np.zeros(N)
    s.reset(every)
    e.reset(every, z_at(0.0))
    rng = np.random.default_rng(seed + 1)
    out = []
    for k in range(int(t_end / DT)):
        t = k * DT
        z = z_at(t)
        az = (z_at(t + DT) - 2 * z + z_at(t - DT)) / DT ** 2 + cfg.accel_sigma * rng.standard_normal(N)
        _, _, baro, db = s.sample(np.full(N, z), zero, zero, np.full(N, np.inf), DT)
        down = z - floor_at(t) + cfg.mount_down - cfg.floor_top + cfg.down_sigma * rng.standard_normal(N)
        e.predict(DT, az)
        e.down(every, down, zero, zero)
        e.baro(db, baro)
        out.append((t, e.z.copy(), *e.pop_floor_step()))
    return [np.array(v) for v in zip(*out)]


def test_floor_step_gives_one_event_each_way_and_leaves_height_alone() -> None:
    """Ступень пола 0.3 м под висящим дроном (постановка M3, правка 12:00): событие +0.3 на входе, −0.3 на сходе;
    сама оценка — от местного пола и с ключом та же, что без него."""
    assert not CFG.floor_step_event                                # по умолчанию выключено
    on = dataclasses.replace(CFG, floor_step_event=True)
    step = lambda t: 0.3 if 3.0 <= t < 8.0 else 0.0                # noqa: E731
    t, est, ev, sig = _over_step(on, step, lambda t: 1.0)
    for i in range(N):
        k = np.flatnonzero(np.isfinite(ev[:, i]))
        assert len(k) == 2, (i, t[k], ev[k, i])
        assert abs(ev[k[0], i] - 0.3) < 0.05 and abs(ev[k[1], i] + 0.3) < 0.05
        assert 0.0 < t[k[0]] - 3.0 <= 0.2 and 0.0 < t[k[1]] - 8.0 <= 0.2      # за 0.2 с после кромки
        assert 0.0 < sig[k[0], i] < 0.05
    assert np.abs(est[(t > 5.0) & (t < 8.0)] - 0.7).max() < 0.08   # высота — от местного пола
    t0, est0, ev0, _ = _over_step(CFG, step, lambda t: 1.0)
    assert np.isnan(ev0).all() and np.array_equal(est0, est)       # ключ на оценку не влияет


def test_floor_step_event_ignores_climb_small_step_slope_and_wall() -> None:
    on = dataclasses.replace(CFG, floor_step_event=True)
    climb = lambda t: 1.0 + 0.5 * float(np.clip(t - 3.0, 0.0, 4.0))            # noqa: E731  подъём 0.5 м/с
    assert np.isnan(_over_step(on, lambda t: 0.0, climb)[2]).all()
    assert np.isnan(_over_step(on, lambda t: 0.05 if t >= 3.0 else 0.0, lambda t: 1.0)[2]).all()   # 5 см — меньше порога
    slope = lambda t: 0.1 * float(np.clip(t - 3.0, 0.0, 3.0))                  # noqa: E731
    assert np.isnan(_over_step(on, slope, lambda t: 1.0)[2]).all()             # уклон 0.1 м/с — оговорка паспорта
    wall = lambda t: 2.5 if 3.0 <= t < 5.0 else 0.0                            # noqa: E731  луч ушёл в стену
    assert np.isnan(_over_step(on, wall, lambda t: 4.0)[2]).all()              # больше 1 м — не пол
