"""Истина конца эпизода стенда: касания стен и пола по записи и геометрии мира (TASK-175)."""
from pathlib import Path

import numpy as np

from drone_sim import worm_truth as wt

SQUARE = np.array([[-1.5, -1.5, 1.5, -1.5], [1.5, -1.5, 1.5, 1.5], [1.5, 1.5, -1.5, 1.5], [-1.5, 1.5, -1.5, -1.5]])
NONE = np.zeros((0, 3))


def _flight(xs, zs, vz=None, tilt=None) -> dict:
    n = len(zs)
    return {"x": list(xs), "y": [0.0] * n, "z": list(zs), "yaw": [0.0] * n,
            "roll_gt": list(tilt) if tilt is not None else [0.0] * n, "pitch_gt": [0.0] * n,
            "vx_gt": [0.0] * n, "vy_gt": [0.0] * n, "vz_gt": list(vz) if vz is not None else [0.0] * n}


def test_clearance_to_walls_and_column() -> None:
    d = wt.wall_clearance(np.array([[0.0, 0.0], [1.2, 0.0]]), SQUARE, np.array([[0.0, 0.6, 0.1]]))
    assert abs(d[0] - 0.5) < 1e-9 and abs(d[1] - 0.3) < 1e-9
    assert np.isinf(wt.wall_clearance(np.array([[0.0, 0.0]]), np.zeros((0, 4)), NONE)[0])


def test_soft_landing_is_not_a_hit_and_no_wall_contact() -> None:
    z = [0.22, 0.6, 1.0, 1.0, 0.6, 0.3, 0.22, 0.22]
    vz = [0.0, 0.5, 0.3, 0.0, -0.4, -0.3, -0.3, 0.0]
    t = wt.episode_truth(_flight([0.0] * 8, z, vz), 0.319, 0.22, SQUARE, NONE)
    assert t["was_airborne"] and t["on_floor_at_end"] and not t["floor_hit"]
    assert len(t["floor_touches"]) == 1 and t["wall_contact"] is False
    assert abs(t["wall_clear_min_m"] - 1.5) < 1e-6 and t["end"]["z"] == 0.22 and t["z_max"] == 1.0


def test_hard_landing_and_tilted_landing_are_hits() -> None:
    z = [0.22, 1.0, 0.5, 0.22, 0.22]
    fast = wt.episode_truth(_flight([0.0] * 5, z, [0.0, 0.0, -1.2, -1.2, 0.0]), 0.319, 0.22)
    assert fast["floor_hit"] and fast["wall_contact"] is None          # геометрии нет — «не знаю»
    tilted = wt.episode_truth(_flight([0.0] * 5, z, [0.0, 0.0, -0.2, -0.2, 0.0],
                                      tilt=[0.0, 0.0, 0.3, 0.3, 0.0]), 0.319, 0.22)
    assert tilted["floor_hit"]


def test_wall_contact_row_is_the_first_touch() -> None:
    xs = [0.0, 0.6, 1.0, 1.19, 1.3, 1.3]
    t = wt.episode_truth(_flight(xs, [1.0] * 6), 0.319, 0.22, SQUARE, NONE)
    assert t["wall_contact"] and t["wall_contact_row"] == 3 and not t["on_floor_at_end"]
    assert t["floor_touches"] == [] and t["end"]["x"] == 1.3


def test_truth_from_csv_and_geometry_lookup(tmp_path: Path) -> None:
    f = tmp_path / "ep_001.csv"
    f.write_text("t,x,y,z,yaw,roll_gt,pitch_gt,vx_gt,vy_gt,vz_gt\n"
                 "0,0,0,0.22,0,0,0,0,0,0\n0.05,0,0,0.8,0,0,0,0,0,0.5\n0.1,0,0,nan,0,0,0,0,0,0\n")
    t = wt.truth_from_csv(f, 0.319, 0.22, SQUARE, NONE)
    assert t["rows"] == 2 and t["end"]["z"] == 0.8 and not t["on_floor_at_end"]
    world = tmp_path / "worm" / "w1"
    world.mkdir(parents=True)
    (world / "w1.geometry.yaml").write_text(
        "segments:\n- [0, 0, 1, 0]\ncircles:\n- {center: [0.5, 0.5], radius: 0.1}\n")
    g = wt.find_geometry("w1", roots=[tmp_path])
    segs, circ = wt.load_surfaces(g)
    assert segs.shape == (1, 4) and circ.shape == (1, 3)
    assert wt.find_geometry("нет_такого", roots=[tmp_path]) is None and wt.find_geometry("") is None


def test_floor_step_landing_on_upper_level() -> None:
    step = {"height_m": 0.3, "polygon": [[1.0, -2.0], [3.0, -2.0], [3.0, 2.0], [1.0, 2.0]]}
    assert list(wt.floor_offset([0.0, 2.0, 0.99, 1.01], [0.0, 0.0, 0.0, 1.9], step)) == [0.0, 0.3, 0.0, 0.3]
    assert list(wt.floor_offset([2.0], [0.0], None)) == [0.0]
    xs, z = [0.0, 0.0, 1.0, 2.0, 2.0, 2.0], [0.22, 1.0, 1.0, 1.0, 0.7, 0.52]
    flat = wt.episode_truth(_flight(xs, z), 0.319, 0.22)
    up = wt.episode_truth(_flight(xs, z), 0.319, 0.22, floor_step=step)
    assert not flat["on_floor_at_end"] and not flat["floor_touches"]        # без ступени 0.52 м — ещё в воздухе
    assert up["on_floor_at_end"] and up["end_on_step"] and len(up["floor_touches"]) == 1 and up["floor_step_m"] == 0.3
