"""Юнит-тесты vel_setpoint_mux (WORM1 B1-6 п.1, 2, 3, 7): клип, таймауты, gate, stamp."""
from __future__ import annotations

import math

import pytest
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64

from conftest import PubStub
from drone_sim.vel_setpoint_mux import (TYPE_MASK, VelSetpointMux, clip_speed,
                                        compute_setpoint, is_stale)

S = 1_000_000_000
BASE = dict(cmd_vx=0.3, cmd_vy=-0.1, cmd_timeout_ns=int(0.2 * S), odom_timeout_ns=int(0.5 * S),
            z=1.0, hold_alt=1.0, alt_kp=1.0, vz_max=0.5,
            yaw_cmd=None, yaw_odom=0.0, yaw_kp=2.0, yaw_rate_max=1.0)


# ── клип ──────────────────────────────────────────────────────────────────
def test_clip_keeps_slow_command() -> None:
    assert clip_speed(0.3, 0.2, 0.6) == (0.3, 0.2)


def test_clip_limits_speed_and_keeps_direction() -> None:
    vx, vy = clip_speed(3.0, 4.0, 0.6)
    assert math.hypot(vx, vy) == pytest.approx(0.6)
    assert vy / vx == pytest.approx(4.0 / 3.0)


# ── таймауты (чистая логика) ──────────────────────────────────────────────
def test_is_stale() -> None:
    assert is_stale(10 * S, None, S)
    assert not is_stale(10 * S, 10 * S - S, S)           # ровно timeout — ещё свеж
    assert is_stale(10 * S, 10 * S - S - 1, S)


def test_fresh_cmd_and_odom_pass_command() -> None:
    sp = compute_setpoint(now_ns=10 * S, last_cmd_ns=10 * S - int(0.05 * S),
                          last_odom_ns=10 * S - int(0.1 * S), **BASE)
    assert (sp["vx"], sp["vy"]) == (0.3, -0.1)
    assert not sp["cmd_stale"] and not sp["odom_stale"]


def test_cmd_timeout_zeroes_lateral_but_keeps_alt_hold() -> None:
    kw = dict(BASE, z=0.7)                                 # ниже hold на 0.3 → vz=+0.3
    sp = compute_setpoint(now_ns=10 * S, last_cmd_ns=10 * S - int(0.21 * S),
                          last_odom_ns=10 * S, **kw)
    assert sp["cmd_stale"] and (sp["vx"], sp["vy"]) == (0.0, 0.0)
    assert sp["vz"] == pytest.approx(0.3)


def test_no_cmd_yet_means_no_lateral() -> None:
    sp = compute_setpoint(now_ns=10 * S, last_cmd_ns=None, last_odom_ns=10 * S, **BASE)
    assert sp["cmd_stale"] and (sp["vx"], sp["vy"]) == (0.0, 0.0)


def test_odom_timeout_zeroes_everything() -> None:
    """п.1: odom замолчала → vz/yaw_rate НЕ считаются по старым z/yaw: всё ноль."""
    kw = dict(BASE, z=0.2, yaw_cmd=1.0)                    # большие ошибки по z и yaw
    sp = compute_setpoint(now_ns=10 * S, last_cmd_ns=10 * S,          # команда свежая!
                          last_odom_ns=10 * S - int(0.51 * S), **kw)
    assert sp["odom_stale"]
    assert (sp["vx"], sp["vy"], sp["vz"], sp["yaw_rate"]) == (0.0, 0.0, 0.0, 0.0)


def test_odom_within_timeout_holds_alt_and_yaw() -> None:
    kw = dict(BASE, z=0.2, yaw_cmd=1.0)
    sp = compute_setpoint(now_ns=10 * S, last_cmd_ns=10 * S,
                          last_odom_ns=10 * S - int(0.49 * S), **kw)
    assert not sp["odom_stale"]
    assert sp["vz"] == pytest.approx(0.5)                  # клип vz_max
    assert sp["yaw_rate"] == pytest.approx(1.0)            # клип yaw_rate_max


def test_yaw_error_wraps_shortest_way() -> None:
    kw = dict(BASE, yaw_cmd=math.pi - 0.05, yaw_odom=-math.pi + 0.05, yaw_kp=1.0)
    sp = compute_setpoint(now_ns=S, last_cmd_ns=S, last_odom_ns=S, **kw)
    assert sp["yaw_rate"] == pytest.approx(-0.1)           # через ±π, а не +6.18


# ── узел: gate, stamp, предупреждения ─────────────────────────────────────
@pytest.fixture
def mux(ros):
    node = VelSetpointMux()
    node._pub = PubStub()
    yield node
    node.destroy_node()


def _odom(z: float = 1.0) -> Odometry:
    m = Odometry()
    m.pose.pose.position.z = z
    m.pose.pose.orientation.w = 1.0
    return m


def _cmd(vx: float, vy: float) -> Twist:
    m = Twist()
    m.linear.x, m.linear.y = vx, vy
    return m


def test_node_silent_until_first_odom(mux) -> None:
    mux._vel_cb(_cmd(0.2, 0.0))
    mux._publish()
    assert mux._pub.msgs == []


def test_node_publishes_stamped_velocity_setpoint(mux) -> None:
    mux._odom_cb(_odom(1.0))
    mux._vel_cb(_cmd(0.2, 0.1))
    mux._publish()
    m = mux._pub.last
    assert m.type_mask == TYPE_MASK
    assert (m.velocity.x, m.velocity.y) == pytest.approx((0.2, 0.1))
    stamp_ns = m.header.stamp.sec * S + m.header.stamp.nanosec
    assert stamp_ns > 0                                    # п.3: header.stamp заполнен
    assert abs(mux.get_clock().now().nanoseconds - stamp_ns) < S


def test_node_clips_command_to_v_max(mux) -> None:
    mux._odom_cb(_odom())
    mux._vel_cb(_cmd(5.0, 0.0))
    mux._publish()
    assert mux._pub.last.velocity.x == pytest.approx(mux.v_max)


def test_node_gate_closed_is_silent_and_reopen_resets_cmd(mux) -> None:
    mux._odom_cb(_odom())
    mux._vel_cb(_cmd(0.2, 0.0))
    mux._gate_cb(Bool(data=False))
    mux._publish()
    assert mux._pub.msgs == []                             # gate закрыт → тишина
    mux._gate_cb(Bool(data=True))
    mux._publish()
    assert mux._pub.msgs == []                             # ждёт odom-latch новой высоты
    mux._odom_cb(_odom(1.2))
    mux._publish()
    m = mux._pub.last
    assert (m.velocity.x, m.velocity.y) == (0.0, 0.0)      # старая команда сброшена
    assert mux.hold_alt == pytest.approx(1.2)


def test_node_odom_timeout_publishes_zeros_and_warns_once(mux) -> None:
    mux._odom_cb(_odom(1.0))
    mux._yaw_cb(Float64(data=1.0))
    mux._vel_cb(_cmd(0.2, 0.0))
    mux.hold_alt = 2.0                                     # ошибка по высоте есть
    mux._last_odom_ns = mux._now_ns() - int(0.6 * S)       # odom молчит 0.6с
    mux._publish()
    mux._publish()
    m = mux._pub.last
    assert (m.velocity.x, m.velocity.y, m.velocity.z, m.yaw_rate) == (0.0, 0.0, 0.0, 0.0)
    assert mux._odom_failsafe_active
    mux._odom_cb(_odom(1.0))                               # odom вернулась
    mux._vel_cb(_cmd(0.2, 0.0))
    mux._publish()
    assert not mux._odom_failsafe_active
    assert mux._pub.last.velocity.z == pytest.approx(0.5)  # alt-hold снова работает
