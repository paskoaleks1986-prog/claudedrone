"""Юнит-тесты tof_ring_node (WORM1 B1-6 п.3, 4, 7): клип, sentinel, шум с seed, stale, stamp."""
from __future__ import annotations

import math

import pytest
from sensor_msgs.msg import LaserScan

from conftest import PubStub
from drone_sim.tof_ring_node import (N_BEAMS, TofNoiseModel, TofRingNode, clip_measurement,
                                     ring_snapshot)

S = 1_000_000_000
TOF_MIN, RANGE_MAX, CLIP = 0.03, 2.0, 1.2


def _model(seed: int = 7, **kw) -> TofNoiseModel:
    base = dict(sigma_frac=0.03, sigma_floor_m=0.015, p_dropout=0.0, bias_max_m=0.0,
                tof_min=TOF_MIN, range_max=RANGE_MAX)
    base.update(kw)
    return TofNoiseModel(seed=seed, **base)


# ── клип и sentinel ───────────────────────────────────────────────────────
@pytest.mark.parametrize("raw,expected", [
    (0.5, 0.5), (0.001, TOF_MIN), (2.5, RANGE_MAX),
    (float("inf"), RANGE_MAX), (float("nan"), RANGE_MAX), (-float("inf"), RANGE_MAX),
])
def test_clip_measurement(raw: float, expected: float) -> None:
    assert clip_measurement(raw, TOF_MIN, RANGE_MAX) == expected


# ── шум ───────────────────────────────────────────────────────────────────
def test_noise_off_is_identity() -> None:
    m = _model(sigma_frac=0.0)
    assert not m.enabled
    assert m.apply(0.777) == 0.777


def test_noise_same_seed_same_sequence() -> None:
    a, b = _model(seed=42, p_dropout=0.1, bias_max_m=0.015), \
        _model(seed=42, p_dropout=0.1, bias_max_m=0.015)
    assert a.bias == b.bias
    assert [a.apply(0.8) for _ in range(200)] == [b.apply(0.8) for _ in range(200)]


def test_noise_different_seed_differs() -> None:
    a, b = _model(seed=1), _model(seed=2)
    assert [a.apply(0.8) for _ in range(20)] != [b.apply(0.8) for _ in range(20)]


def test_noise_sigma_matches_model() -> None:
    m = _model(seed=3)
    xs = [m.apply(1.0) for _ in range(20000)]               # σ = max(0.015, 0.03·1.0) = 0.03
    mean = sum(xs) / len(xs)
    std = math.sqrt(sum((x - mean) ** 2 for x in xs) / len(xs))
    assert mean == pytest.approx(1.0, abs=0.002)
    assert std == pytest.approx(0.03, rel=0.05)


def test_noise_dropout_gives_sentinel_at_expected_rate() -> None:
    m = _model(seed=5, sigma_frac=0.0, p_dropout=0.2)
    xs = [m.apply(0.5) for _ in range(20000)]
    assert sum(1 for x in xs if x == RANGE_MAX) / len(xs) == pytest.approx(0.2, abs=0.01)


def test_noise_stays_in_physical_range() -> None:
    m = _model(seed=9, sigma_frac=0.5)
    for d in (TOF_MIN, 0.05, 1.0, 1.99):
        for _ in range(2000):
            assert TOF_MIN <= m.apply(d) <= RANGE_MAX


def test_bias_resample_is_bounded_and_changes() -> None:
    m = _model(seed=11, bias_max_m=0.015)
    seen = set()
    for _ in range(50):
        m.resample_bias()
        assert abs(m.bias) <= 0.015
        seen.add(m.bias)
    assert len(seen) > 40


# ── устаревший канал ──────────────────────────────────────────────────────
def test_snapshot_fresh_channels_pass() -> None:
    vals = [0.5] * 6
    out, stale = ring_snapshot(vals, [10 * S] * 6, 10 * S + int(0.4 * S), int(0.5 * S), RANGE_MAX)
    assert out == vals and stale == [False] * 6


def test_snapshot_silent_channel_becomes_sentinel_with_flag() -> None:
    rx = [10 * S] * 6
    rx[2] = 10 * S - int(0.6 * S)
    out, stale = ring_snapshot([0.5] * 6, rx, 10 * S, int(0.5 * S), RANGE_MAX)
    assert out[2] == RANGE_MAX and stale[2]
    assert out[:2] + out[3:] == [0.5] * 5 and not any(stale[:2] + stale[3:])


def test_snapshot_never_seen_channel_is_stale() -> None:
    out, stale = ring_snapshot([RANGE_MAX] * 6, [None] * 6, 10 * S, int(0.5 * S), RANGE_MAX)
    assert stale == [True] * 6 and out == [RANGE_MAX] * 6


def test_snapshot_check_disabled_keeps_last_value() -> None:
    out, stale = ring_snapshot([0.5] * 6, [0] * 6, 100 * S, 0, RANGE_MAX)
    assert out == [0.5] * 6 and stale == [False] * 6


# ── узел ──────────────────────────────────────────────────────────────────
@pytest.fixture
def make_ring(make_node):
    def factory(**params):
        node = make_node(TofRingNode, **params)
        for attr in ("_pub", "_pub_raw", "_pub_stamped", "_pub_stale"):
            setattr(node, attr, PubStub())
        return node
    return factory


def _scan(d: float, stamp_ns: int) -> LaserScan:
    m = LaserScan()
    m.header.stamp.sec, m.header.stamp.nanosec = stamp_ns // S, stamp_ns % S
    m.ranges = [d]
    return m


def test_node_canon_clip_and_raw(make_ring) -> None:
    n = make_ring()
    for ch, d in enumerate([0.5, 1.5, float("inf"), 0.001, 1.2, 2.5]):
        n._scan_cb(_scan(d, 5 * S), ch)
    n._publish()
    assert list(n._pub_raw.last.data) == pytest.approx([0.5, 1.5, RANGE_MAX, TOF_MIN, 1.2, RANGE_MAX])
    assert list(n._pub.last.data) == pytest.approx([0.5, CLIP, CLIP, TOF_MIN, 1.2, CLIP])
    assert list(n._pub_stale.last.data) == [0] * N_BEAMS


def test_node_noise_applied_once_per_measurement(make_ring) -> None:
    """п.4: одно измерение (10 Гц) → одно значение на всех публикациях (20 Гц)."""
    n = make_ring(noise_sigma_frac=0.05, seed=123)
    for ch in range(N_BEAMS):
        n._scan_cb(_scan(1.0, 5 * S), ch)
    n._publish()
    first = list(n._pub_raw.last.data)
    n._publish()
    n._publish()
    assert list(n._pub_raw.last.data) == first                # шум НЕ перегенерируется
    assert any(abs(v - 1.0) > 1e-6 for v in first)            # шум при этом есть
    for ch in range(N_BEAMS):
        n._scan_cb(_scan(1.0, 5 * S + S // 10), ch)           # новое измерение → новый шум
    n._publish()
    assert list(n._pub_raw.last.data) != first


def test_node_seed_makes_run_reproducible(make_ring) -> None:
    outs = []
    for _ in range(2):
        n = make_ring(noise_sigma_frac=0.05, p_dropout=0.1, seed=77)
        seq = []
        for k in range(30):
            for ch in range(N_BEAMS):
                n._scan_cb(_scan(0.9, 5 * S + k * S // 10), ch)
            n._publish()
            seq.append(list(n._pub_raw.last.data))
        outs.append(seq)
    assert outs[0] == outs[1]


def test_node_stamped_topic_carries_measurement_time(make_ring) -> None:
    """п.3: header.stamp = время ИЗМЕРЕНИЯ (stamp скана), не время публикации."""
    n = make_ring()
    t0 = 1234 * S + 500
    for ch in range(N_BEAMS):
        n._scan_cb(_scan(0.6, t0 + ch * 1_000_000), ch)       # каналы со сдвигом 1 мс
    n._publish()
    m = n._pub_stamped.last
    assert m.header.stamp.sec * S + m.header.stamp.nanosec == t0     # самый старый канал
    assert list(m.intensities) == pytest.approx([ch * 1e-3 for ch in range(N_BEAMS)], abs=1e-6)
    assert list(m.ranges) == pytest.approx([0.6] * N_BEAMS)
    assert m.angle_increment == pytest.approx(math.radians(60.0))
    assert m.range_max == pytest.approx(RANGE_MAX)


def test_node_stale_channel_sentinel_flag_and_recovery(make_ring) -> None:
    n = make_ring()                                            # 5 периодов @10Гц = 0.5с
    for ch in range(N_BEAMS):
        n._scan_cb(_scan(0.4, 5 * S), ch)
    n._rx_ns[3] = n._now_ns() - int(0.6 * S)                   # ch3 молчит 0.6с
    n._publish()
    assert list(n._pub_stale.last.data) == [0, 0, 0, 1, 0, 0]
    assert n._pub_raw.last.data[3] == pytest.approx(RANGE_MAX)
    assert n._pub.last.data[3] == pytest.approx(CLIP)          # канон: sentinel clip
    assert n._pub_stamped.last.intensities[3] == -1.0
    n._scan_cb(_scan(0.4, 6 * S), 3)                           # скан вернулся
    n._publish()
    assert list(n._pub_stale.last.data) == [0] * N_BEAMS
    assert n._pub_raw.last.data[3] == pytest.approx(0.4)
