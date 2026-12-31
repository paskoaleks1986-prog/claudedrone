from pathlib import Path

import numpy as np
import pytest

from drone_sim import flight_state as F

CFG = F.StateConfig.load(Path(__file__).resolve().parents[3] / "config" / "tof_model.yaml")
G = 9.81


def run(fs, seq, dt=0.02):
    """seq: (секунды, z, tilt°, f_norm, a_norm, gap) → список состояний без повторов."""
    out = []
    for sec, z, tilt, f, a, gap in seq:
        for _ in range(int(round(sec / dt))):
            s = fs.update(dt, np.array([z]), np.radians([tilt]), np.radians([tilt]), np.array([f]),
                          np.array([a]), None if gap is None else np.array([gap]))
            name = F.STATES[s[0]]
            if not out or out[-1] != name:
                out.append(name)
    return out


def test_normal_flight() -> None:
    for truth in (False, True):
        fs = F.FlightState(CFG, 1, truth=truth)
        seq = [(1, 0.0, 0, G, 0, None), (1, 0.3, 0, G, 0, None), (2, 1.0, 5, G, 0.5, None), (1, 0.0, 0, G, 0, None)]
        assert run(fs, seq) == ["ground", "takeoff", "flight", "landed"] and fs.trusted[0]


def test_wall_hit_fall_and_lying_on_side() -> None:
    fs = F.FlightState(CFG, 1)
    states = run(fs, [(1, 1.0, 0, G, 0, None), (0.02, 1.0, 30, 60.0, 50, None), (0.6, 0.8, 50, 0.5, 9.3, None),
                      (0.02, 0.0, 85, 80.0, 70, None), (3, 0.0, 85, G, 0.1, None)])
    assert states == ["flight", "impact", "fall", "impact", "landed", "on_side"] or \
        states == ["flight", "impact", "flight", "fall", "impact", "landed", "on_side"], states
    assert not fs.trusted[0]


def test_hard_turn_is_not_on_side_and_trust_returns() -> None:
    fs = F.FlightState(CFG, 1)
    assert "on_side" not in run(fs, [(1, 1.0, 0, G, 0, None), (3, 1.0, 45, 14.0, 9.0, None)])   # разгон, не авария
    run(fs, [(0.02, 1.0, 0, 50.0, 40, None)])
    assert not fs.trusted[0]
    run(fs, [(1.5, 1.0, 0, G, 0, None)])
    assert fs.trusted[0]


def test_truth_sees_wall_contact() -> None:
    fs = F.FlightState(CFG, 1, truth=True)
    assert run(fs, [(1, 1.0, 0, G, 0, 0.5), (0.5, 1.0, 0, G, 0, 0.0)]) == ["flight", "wall_contact"]


def test_record_row_carries_states_and_height() -> None:
    from drone_sim import worm_recorder_node as R
    row = R.make_row(1.0, None, None, (0.0, 0.0, 0.0), None, 0.0, 1.0, None, n_tof=8, state_true=F.FALL,
                     alt=[1.5, -2.0, 0.3, 1.0, 0.0, F.IMPACT, 0.0], up_range=2.5)
    cols = dict(zip(R.fields(8), map(float, row)))
    assert len(row) == len(R.fields(8))
    assert (cols["state_true"], cols["state_est"], cols["alt_z"], cols["alt_valid"], cols["up_range"]) == \
        (F.FALL, F.IMPACT, 1.5, 0.0, 2.5)


def test_specific_force_from_truth_velocity() -> None:
    f, a = F.specific_force(np.array([[0.0, 0.0, -0.49]]), np.zeros((1, 3)), 0.05, CFG, CFG.truth_dv_mps)
    assert f[0] < CFG.fall_acc_mps2                                        # свободное падение
    f, _ = F.specific_force(np.zeros((1, 3)), np.array([[1.0, 0.0, 0.0]]), 0.05, CFG, CFG.truth_dv_mps)
    assert f[0] > CFG.impact_mps2                                          # остановка с 1 м/с за шаг


def test_layer_5_5_share_and_fall_delay() -> None:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "help_scripts"))
    import layer_check as L
    t = np.arange(100) * 0.05
    true = np.full(100, float(F.FLIGHT))
    true[50:] = F.FALL
    est = np.full(100, float(F.FLIGHT))
    est[54:] = F.FALL
    true[10:20] = F.WALL                                              # борт стену не видит — не ошибка
    r = L.TESTS["5.5"]({"t": t, "state_true": true, "state_est": est}, {}, {"rest": {"min_rows": 10}}, {"base": 0.1})
    assert r["value"] == 0.04 and "падение: +0.20 с" in r["cond"]
    assert L.TESTS["5.5"]({"t": t}, {}, {"rest": {"min_rows": 10}}, {"base": 0.1}) is None


def test_tipped_with_motors_running_is_on_side() -> None:
    """Эталон fast_descent: крен 90° в воздухе с тягой — ускорение не мало, а борт обязан увидеть."""
    m = F.FlightState(CFG, 1)
    one = lambda v: np.array([v])                                            # noqa: E731
    args = (one(2.0), one(1.57), one(1.57), one(10.0), one(9.0))
    for _ in range(5):
        s = m.update(0.05, *args)
    assert s[0] == F.FLIGHT                                                  # 0.25 с — ещё рано
    assert m.update(0.05, *args)[0] == F.ON_SIDE and not m.trusted[0]


def test_golden_records_if_present() -> None:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "help_scripts"))
    import layer_check as L
    index = Path("/data/drone_media/sim/worm_records/_golden/index.yaml")
    if not index.is_file():
        pytest.skip("эталонов на этой машине нет")
    assert L.golden(index) == []
