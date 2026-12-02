"""Юнит-тесты wall_gt_node (WORM1 B1-6 п.3, 5, 7): отрезок, окружность, источник позы,
перевод скорости body→world на ЗАПИСИ стенда, метка времени измерения."""
from __future__ import annotations

import csv
import math
from pathlib import Path

import pytest
from nav_msgs.msg import Odometry

from conftest import PubStub
from drone_sim.wall_gt_node import (PoseDifferentiator, WallGtNode, body_to_world,
                                    compute_wall_gt)

S = 1_000_000_000
DATA = Path(__file__).parent / "data"
SEG = {"type": "segment", "p1": [0.0, 0.0], "p2": [8.0, 0.0]}
CIRC = {"type": "circle", "center": [0.0, 0.0], "radius": 3.0, "inside": True}
X, Y, YAW, VX, VY, D_PERP, TX, TY, NX, NY, VALID, MIN_OBS = range(12)


# ── отрезок ───────────────────────────────────────────────────────────────
def test_segment_perpendicular_distance_tangent_normal() -> None:
    d = compute_wall_gt(3.0, 0.5, 0.1, 0.2, 0.0, [SEG], [SEG], 1.2)
    assert d[D_PERP] == pytest.approx(0.5)
    assert (d[TX], d[TY]) == pytest.approx((1.0, 0.0))        # касательная p1→p2
    assert (d[NX], d[NY]) == pytest.approx((0.0, 1.0))        # нормаль стена→дрон
    assert d[VALID] == 1.0 and d[MIN_OBS] == pytest.approx(0.5)
    assert d[:5] == pytest.approx([3.0, 0.5, 0.1, 0.2, 0.0])


def test_segment_other_side_flips_normal() -> None:
    d = compute_wall_gt(3.0, -0.7, 0.0, 0.0, 0.0, [SEG], [SEG], 1.2)
    assert d[D_PERP] == pytest.approx(0.7)
    assert (d[NX], d[NY]) == pytest.approx((0.0, -1.0))


def test_segment_beyond_end_measures_to_endpoint() -> None:
    d = compute_wall_gt(9.0, 1.0, 0.0, 0.0, 0.0, [SEG], [SEG], 1.2)
    assert d[D_PERP] == pytest.approx(math.sqrt(2.0))
    assert d[VALID] == 0.0                                    # дальше r_usable


def test_validity_boundary_is_r_usable() -> None:
    assert compute_wall_gt(1.0, 1.2, 0, 0, 0, [SEG], [SEG], 1.2)[VALID] == 1.0
    assert compute_wall_gt(1.0, 1.21, 0, 0, 0, [SEG], [SEG], 1.2)[VALID] == 0.0


def test_nearest_followable_wall_wins_and_min_obstacle_uses_all() -> None:
    far = {"type": "segment", "p1": [0.0, 5.0], "p2": [8.0, 5.0]}
    pillar = {"type": "circle", "center": [3.0, 0.9], "radius": 0.1, "inside": False}
    d = compute_wall_gt(3.0, 0.5, 0, 0, 0, [far, SEG], [far, SEG, pillar], 1.2)
    assert d[D_PERP] == pytest.approx(0.5)                    # ближайшая followable
    assert d[MIN_OBS] == pytest.approx(0.3)                   # столб ближе стены


# ── окружность ────────────────────────────────────────────────────────────
def test_circle_inside_distance_tangent_normal() -> None:
    d = compute_wall_gt(2.0, 0.0, 0, 0, 0, [CIRC], [CIRC], 1.2)
    assert d[D_PERP] == pytest.approx(1.0)                    # R − r
    assert (d[TX], d[TY]) == pytest.approx((0.0, 1.0))        # rot90 радиали (CCW)
    assert (d[NX], d[NY]) == pytest.approx((-1.0, 0.0))       # от стены к дрону = к центру


def test_circle_tangent_is_unit_and_perpendicular_to_normal() -> None:
    for ang in (0.3, 1.7, 2.9, 4.4, 5.9):
        px, py = 2.2 * math.cos(ang), 2.2 * math.sin(ang)
        d = compute_wall_gt(px, py, 0, 0, 0, [CIRC], [CIRC], 1.2)
        assert d[D_PERP] == pytest.approx(0.8)
        assert math.hypot(d[TX], d[TY]) == pytest.approx(1.0)
        assert d[TX] * d[NX] + d[TY] * d[NY] == pytest.approx(0.0, abs=1e-9)


def test_circle_center_is_degenerate_but_finite() -> None:
    d = compute_wall_gt(0.0, 0.0, 0, 0, 0, [CIRC], [CIRC], 1.2)
    assert d[D_PERP] == pytest.approx(3.0) and all(math.isfinite(v) for v in d)


# ── скорость body→world ───────────────────────────────────────────────────
def test_body_to_world_axes() -> None:
    assert body_to_world(1.0, 0.0, 0.0) == pytest.approx((1.0, 0.0))
    assert body_to_world(1.0, 0.0, math.pi / 2) == pytest.approx((0.0, 1.0))    # нос на +y
    assert body_to_world(0.0, 1.0, math.pi / 2) == pytest.approx((-1.0, 0.0))   # влево от носа


def test_body_to_world_on_recording() -> None:
    """Закрывает «?» в коде (ревью находка 6): на ЗАПИСИ MAVROS odom twist — в кадре ТЕЛА.

    Истина = производная позы (мир). Повёрнутый twist с ней совпадает, сырой — нет.
    Берём только отсчёты, где дрон движется и нос заметно отвёрнут от оси x
    (иначе тело и мир неразличимы).
    """
    rows = [[float(v) for v in r] for r in csv.reader(
        l for l in (DATA / "odom_twist_smoke_d_20260520.csv").read_text().splitlines()
        if not l.startswith("#"))]
    err_rot, err_raw, n = 0.0, 0.0, 0
    for i in range(1, len(rows) - 1):
        (t0, x0, y0, *_), (t1, x1, y1, *_) = rows[i - 1], rows[i + 1]
        _, _, _, yaw, vbx, vby = rows[i]
        dt = t1 - t0
        if not 1e-3 < dt < 0.8 or math.hypot(vbx, vby) < 0.12 or abs(math.sin(yaw)) < 0.4:
            continue
        vx_true, vy_true = (x1 - x0) / dt, (y1 - y0) / dt
        wx, wy = body_to_world(vbx, vby, yaw)
        err_rot += (wx - vx_true) ** 2 + (wy - vy_true) ** 2
        err_raw += (vbx - vx_true) ** 2 + (vby - vy_true) ** 2
        n += 1
    rms_rot, rms_raw = math.sqrt(err_rot / n), math.sqrt(err_raw / n)
    assert n >= 40
    assert rms_rot < 0.05                                     # замер: 0.028 м/с
    assert rms_raw > 4 * rms_rot                              # замер: 0.205 м/с


# ── производная истинной позы (gz) ────────────────────────────────────────
def test_differentiator_constant_velocity() -> None:
    d = PoseDifferentiator(min_dt_s=0.04)
    v = (0.0, 0.0)
    for k in range(50):
        t = k * 0.01
        v = d.update(t, 0.3 * t, -0.1 * t)
    assert v == pytest.approx((0.3, -0.1))


def test_differentiator_resets_on_time_jump_back_and_gap() -> None:
    d = PoseDifferentiator(min_dt_s=0.04, max_dt_s=0.5)
    d.update(10.0, 0.0, 0.0)
    assert d.update(10.1, 0.1, 0.0) == pytest.approx((1.0, 0.0))
    assert d.update(0.5, 5.0, 5.0) == (0.0, 0.0)              # sim перезапущен: не −∞
    d.update(0.6, 5.1, 5.0)
    assert d.update(5.0, 9.0, 9.0) == (0.0, 0.0)              # разрыв: телепорт ≠ скорость


# ── узел: источник позы ───────────────────────────────────────────────────
@pytest.fixture
def arena(tmp_path) -> str:
    p = tmp_path / "t.arena.yaml"
    p.write_text("followable:\n  - {type: segment, p1: [0, 0], p2: [8, 0]}\nr_usable: 1.2\n")
    return str(p)


def _stub(node: WallGtNode) -> WallGtNode:
    node._pub, node._pub_stamped = PubStub(), PubStub()
    return node


def test_node_default_source_is_odom_and_labelled(make_node, arena) -> None:
    n = _stub(make_node(WallGtNode, arena=arena))
    assert n.pose_source == "odom"
    m = Odometry()
    m.pose.pose.position.x, m.pose.pose.position.y = 2.0, 0.5
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
    m.twist.twist.linear.x = 0.2                              # вперёд по носу (нос на +y)
    n._odom_cb(m)
    n._publish()
    d = n._pub.last.data
    assert (d[X], d[Y], d[D_PERP]) == pytest.approx((2.0, 0.5, 0.5))
    assert (d[VX], d[VY]) == pytest.approx((0.0, 0.2), abs=1e-6)
    st = n._pub_stamped.last
    assert st.name == "wall_gt:odom" and st.header.frame_id == "map"
    assert list(st.data) == pytest.approx(list(d))
    assert st.header.stamp.sec * S + st.header.stamp.nanosec > 0


def test_node_rejects_unknown_source(make_node, arena) -> None:
    with pytest.raises(SystemExit):
        make_node(WallGtNode, arena=arena, pose_source="ekf")


def _pose_v(stamp_ns: int, poses: dict[str, tuple[float, float, float]]):
    from gz.msgs10.pose_v_pb2 import Pose_V
    msg = Pose_V()
    msg.header.stamp.sec, msg.header.stamp.nsec = stamp_ns // S, stamp_ns % S
    for name, (x, y, yaw) in poses.items():
        p = msg.pose.add()
        p.name = name
        p.position.x, p.position.y, p.position.z = x, y, 1.0
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return msg


def test_node_gz_source_uses_named_model_true_pose_and_sim_stamp(make_node, arena) -> None:
    """п.5: источник «поза Gazebo» — берётся модель ПО ИМЕНИ, метка = sim-time измерения."""
    pytest.importorskip("gz.transport13")
    n = _stub(make_node(WallGtNode, arena=arena, pose_source="gz", world="pytest_world"))
    assert n.pose_source == "gz" and n._gz_topic == "/world/pytest_world/dynamic_pose/info"
    t0 = 500 * S
    for k in range(11):                                        # 0.25 м/с вдоль x, 100 Гц
        n._gz_cb(_pose_v(t0 + k * S // 100, {
            "ground_plane": (0.0, 0.0, 0.0),
            "wall_0": (4.0, 0.0, 0.0),
            "iris_claudedrone": (1.0 + 0.25 * k / 100, 0.4, 0.3),
        }))
    n._publish()
    d = n._pub.last.data
    assert (d[X], d[Y], d[YAW]) == pytest.approx((1.025, 0.4, 0.3), abs=1e-5)
    assert (d[VX], d[VY]) == pytest.approx((0.25, 0.0), abs=1e-4)
    assert d[D_PERP] == pytest.approx(0.4, abs=1e-6)
    st = n._pub_stamped.last
    assert st.name == "wall_gt:gz" and st.header.frame_id == "world"
    assert st.header.stamp.sec * S + st.header.stamp.nanosec == t0 + 10 * S // 100


def test_node_gz_source_ignores_message_without_model(make_node, arena) -> None:
    pytest.importorskip("gz.transport13")
    n = _stub(make_node(WallGtNode, arena=arena, pose_source="gz", world="pytest_world"))
    n._gz_cb(_pose_v(S, {"ground_plane": (0.0, 0.0, 0.0)}))
    n._publish()
    assert n._pub.msgs == []


def test_node_silent_when_pose_lost_no_republish(make_node, arena) -> None:
    n = _stub(make_node(WallGtNode, arena=arena))
    m = Odometry()
    m.pose.pose.orientation.w = 1.0
    n._odom_cb(m)
    n._publish()
    assert len(n._pub.msgs) == 1
    n._rx_ns = n._now_ns() - 2 * S                             # поза молчит 2с (> 1с)
    n._publish()
    assert len(n._pub.msgs) == 1 and n._pose_lost              # старую позу НЕ республикуем
