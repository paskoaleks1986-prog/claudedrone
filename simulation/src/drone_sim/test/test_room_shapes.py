"""Комнаты разной формы в квадрате 3×3 м (K-2, TASK-167): контуры, точки старта, файлы мира."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

SIM = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(SIM / "help_scripts"))
import room_shapes as rs      # noqa: E402
import worldgen               # noqa: E402

SEEDS = (1, 9001)        # два seed на семейство: отбор точек считает лучи на всех курсах, это долго


def test_sixteen_families_none_left_out_of_lists() -> None:
    assert len(rs.FAMILIES) == 16 == len(set(rs.FAMILIES))
    assert set(rs.NO_TRAIN) <= set(rs.FAMILIES) and set(rs.VERTICAL_ONLY) <= set(rs.FAMILIES)
    assert set(rs.NO_TRAIN) == {"pentagon", "star6", "circle16"}         # концепт: семейства 6, 11, 16


@pytest.mark.parametrize("family", rs.FAMILIES)
def test_room_fits_the_square_and_has_valid_starts(family: str) -> None:
    for seed in SEEDS:
        r = rs.shape_room(family, seed)
        poly = r["poly"]
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        assert max(max(xs) - min(xs), max(ys) - min(ys)) == pytest.approx(rs.SIZE, abs=1e-3)
        assert max(abs(v) for v in xs + ys) <= rs.SIZE / 2 + 1e-3        # центр квадрата в (0, 0)
        assert rs._area(poly) > 1.5                                      # против часовой, не вырождена
        segs, cols = rs._segments(poly), np.asarray(r["columns"], float).reshape(-1, 3)
        assert 3 <= len(r["starts"]) <= 5
        pts = np.array([[s["x"], s["y"]] for s in r["starts"]])
        assert rs._inside(pts, poly).all()
        assert (rs.clearance(pts, segs, cols) >= rs.START_CLEAR - 1e-3).all()
        assert (rs.min_beams(pts, segs, cols) >= rs.MIN_BEAMS).all()
        s_yaw, s_pos = rs.fix_bound(pts, segs, cols)
        if family not in rs.VERTICAL_ONLY:                               # третье условие отбора
            assert (s_yaw <= rs.FIX_YAW_DEG).all() and (s_pos <= rs.FIX_POS_M).all()
            assert all(s["fix_yaw_deg"] <= rs.FIX_YAW_DEG for s in r["starts"])
        d = [math.dist(a, b) for i, a in enumerate(pts) for b in pts[i + 1:]]
        assert min(d) >= 0.34                                            # точки не слипаются


def test_same_seed_same_room_other_seed_other_room() -> None:
    a, b, c = rs.shape_room("trapezoid", 5), rs.shape_room("trapezoid", 5), rs.shape_room("trapezoid", 6)
    assert a == b and a["poly"] != c["poly"]


def test_no_rectangular_rooms() -> None:
    for family in ("rhombus", "trapezoid", "wave_wall", "arc_wall", "columns", "l_shape"):
        for seed in SEEDS:
            poly = rs.shape_room(family, seed)["poly"]
            n = len(poly)
            right = 0
            for i in range(n):
                v1 = np.subtract(poly[i - 1], poly[i]); v2 = np.subtract(poly[(i + 1) % n], poly[i])
                cosang = float(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)))
                right += abs(cosang) < math.cos(math.radians(88.0))
            assert not (n == 4 and right == 4), f"{family} seed={seed}: прямоугольник"


def test_curved_walls_are_polylines_with_short_facets() -> None:
    for family in ("wave_wall", "arc_wall"):
        for seed in SEEDS:
            r = rs.shape_room(family, seed)
            poly = r["poly"]
            lens = sorted(math.dist(poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
            facets = [v for v in lens if v < 0.5]
            assert len(facets) >= 4 and 0.12 <= facets[0] and facets[-1] <= 0.5
    r = rs.shape_room("circle16", 1)
    assert len(r["poly"]) == 16
    cols = rs.shape_room("columns", 1)["columns"]
    assert len(cols) >= 3 and all(0.05 <= c[2] <= 0.10 for c in cols)


def test_start_rule_rejects_open_centre_and_wall_hugging() -> None:
    """Правило отбора на простом случае: квадрат 3×3. В центре до стен 1.5 м > обрезки 1.2 м —
    лучей меньше четырёх; вплотную к стене — нет отступа."""
    poly = [(-1.5, -1.5), (1.5, -1.5), (1.5, 1.5), (-1.5, 1.5)]
    segs, none = rs._segments(poly), np.zeros((0, 3))
    assert rs.min_beams(np.array([[0.0, 0.0]]), segs, none)[0] < rs.MIN_BEAMS
    assert rs.min_beams(np.array([[0.9, 0.9]]), segs, none)[0] >= rs.MIN_BEAMS      # у угла
    assert rs.clearance(np.array([[1.3, 0.0]]), segs, none)[0] == pytest.approx(0.2)
    starts = rs.pick_starts(poly, [])
    assert starts and all(math.hypot(s["x"], s["y"]) > 0.3 for s in starts)       # центр не взят


def test_worldgen_writes_shape_world_with_starts(tmp_path) -> None:
    d = worldgen.write_world({"kind": "shape", "seed": 9001, "params": {"family": "star5"}}, tmp_path)
    assert d.name == "shape_star5_s9001"
    geom = yaml.safe_load((d / f"{d.name}.geometry.yaml").read_text())
    assert geom["kind"] == "shape" and geom["closed"] is True
    assert len(geom["segments"]) == 10 and geom["shape"]["family"] == "star5"
    assert geom["world_pose"] == {"yaw": 0.0, "dx": 0.0, "dy": 0.0}      # комната в центре мира
    assert 3 <= len(geom["starts"]) <= 5 and geom["starts_rule"]["beam_clip_m"] == 1.2
    assert geom["spawn"][:2] == [geom["starts"][0]["x"], geom["starts"][0]["y"]]
    sdf = (d / f"{d.name}.sdf").read_text()
    assert sdf.count('<model name="wall_') == 10
    cols = worldgen.write_world({"kind": "shape", "seed": 9001, "params": {"family": "columns"}}, tmp_path)
    assert (cols / f"{cols.name}.sdf").read_text().count('<model name="column_') == \
        len(yaml.safe_load((cols / f"{cols.name}.geometry.yaml").read_text())["circles"]) >= 3
    with pytest.raises(ValueError):
        worldgen.generate({"kind": "shape", "seed": 1, "params": {"family": "square"}})


def test_shape_set_puts_rooms_on_a_grid_in_one_world(tmp_path) -> None:
    rooms = [("tri_acute", 1000), ("star5", 1000), ("columns", 1000), ("l_shape", 1000), ("hexagon", 1000)]
    d = worldgen.write_shape_set("set5", rooms, tmp_path, pitch=5.0, cols=4)
    g = yaml.safe_load((d / "set5.geometry.yaml").read_text())
    assert g["kind"] == "shape_set" and [r["family"] for r in g["rooms"]] == [f for f, _ in rooms]
    assert [r["centre"] for r in g["rooms"]] == [[0.0, 0.0], [5.0, 0.0], [10.0, 0.0], [15.0, 0.0], [0.0, 5.0]]
    segs = np.array(g["segments"])
    for r in g["rooms"]:
        a, b = r["segments"]
        own = segs[a:b].reshape(-1, 2)
        cx, cy = r["centre"]
        assert np.abs(own - [cx, cy]).max() <= rs.SIZE / 2 + 1e-3            # стены комнаты — в её квадрате
        single = rs.shape_room(r["family"], r["seed"])
        for s, s0 in zip(r["starts"], single["starts"]):                     # точки старта переехали вместе
            assert (s["x"], s["y"]) == pytest.approx((s0["x"] + cx, s0["y"] + cy), abs=1e-3)
    assert g["rooms"][-1]["segments"][1] == len(g["segments"])
    assert sum(r["circles"][1] - r["circles"][0] for r in g["rooms"]) == len(g["circles"]) >= 3
    sdf = (d / "set5.sdf").read_text()
    assert sdf.count('<model name="wall_') == len(g["segments"])
    assert g["spawn"][:2] == [g["rooms"][0]["starts"][0]["x"], g["rooms"][0]["starts"][0]["y"]]
    with pytest.raises(ValueError):
        worldgen.write_shape_set("tight", rooms, tmp_path, pitch=4.0)


def test_exam_and_training_worlds_in_repo_match_the_generator() -> None:
    """Миры в репозитории — ровно то, что даёт генератор сейчас (иначе стенд и среда разойдутся)."""
    worlds = SIM / "src" / "drone_sim" / "worlds" / "worm"
    for family in rs.FAMILIES:
        name = f"shape_{family}_s9001"
        geom = yaml.safe_load((worlds / name / f"{name}.geometry.yaml").read_text())
        _, world = worldgen.generate({"kind": "shape", "seed": 9001, "params": {"family": family}})
        assert geom["starts"] == world["shape"]["starts"]
        assert (worlds / name / f"{name}.sdf").read_text() == world["sdf"]
    exam = yaml.safe_load((worlds / "rooms16_exam_s9001" / "rooms16_exam_s9001.geometry.yaml").read_text())
    assert [r["family"] for r in exam["rooms"]] == list(rs.FAMILIES)
    for seed in (1000, 1001):
        tr = yaml.safe_load((worlds / f"rooms13_train_s{seed}" / f"rooms13_train_s{seed}.geometry.yaml").read_text())
        assert len(tr["rooms"]) == 13 and all(r["train"] for r in tr["rooms"])
        assert not {r["family"] for r in tr["rooms"]} & set(rs.NO_TRAIN)


def test_fix_bound_sees_what_a_snapshot_cannot_tell() -> None:
    """Круг: слепок одинаков на любом курсе — курс по нему не определить; у угла квадрата — можно."""
    circle = [(1.5 * math.cos(2 * math.pi * i / 64), 1.5 * math.sin(2 * math.pi * i / 64)) for i in range(64)]
    none = np.zeros((0, 3))
    s_yaw, _ = rs.fix_bound(np.array([[0.6, 0.0]]), rs._segments(circle), none)
    assert s_yaw[0] > 5.0
    square = [(-1.5, -1.5), (1.5, -1.5), (1.5, 1.5), (-1.5, 1.5)]
    s_yaw, s_pos = rs.fix_bound(np.array([[0.8, 0.7]]), rs._segments(square), none)
    assert s_yaw[0] < rs.FIX_YAW_DEG and s_pos[0] < rs.FIX_POS_M
    assert rs.SYMMETRY_DEG["hexagon"] == 60.0 and rs.shape_room("trapezoid", 1)["symmetry_deg"] is None


def _box_edges(boxes) -> np.ndarray:
    import worldgen
    out = []
    for cx, cy, ln, yaw in boxes:
        u = np.array([math.cos(yaw), math.sin(yaw)]) * ln / 2
        v = np.array([-math.sin(yaw), math.cos(yaw)]) * worldgen.WALL_HALF
        c = [np.array([cx, cy]) + a * u + b * v for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        out += [(*c[i], *c[(i + 1) % 4]) for i in range(4)]
    return np.array(out).reshape(-1, 4)


@pytest.mark.parametrize("family", rs.FAMILIES)
def test_wall_boxes_show_the_same_walls_as_geometry(family: str) -> None:
    """Коробки стен мира Gazebo и отрезки геометрии — одни и те же стены для любого луча из
    любой точки старта: ни выступа в комнату у вогнутого угла (сверка на стенде 2026-12-28:
    стенд видел стену ближе на 7.5 см в звезде и Г-образной комнате), ни щели."""
    import worldgen
    none = np.zeros((0, 3))
    th = np.radians(np.arange(0.0, 360.0, 0.5))
    d = np.stack([np.cos(th), np.sin(th)], axis=1)
    for seed in (9001, 1000, 1001, 3):
        room = rs.shape_room(family, seed)
        segs = rs._segments(room["poly"])
        edges = _box_edges(worldgen._room_boxes(worldgen._polygon_faces(room["poly"])))
        for s in room["starts"]:
            o = np.repeat([[s["x"], s["y"]]], len(th), axis=0)
            geo, box = rs.ray_dist(o, d, segs, none), rs.ray_dist(o, d, edges, none)
            assert np.isfinite(box).all(), (family, seed, "луч ушёл сквозь стену")
            assert np.abs(box - geo).max() < 0.005, (family, seed, float(np.abs(box - geo).max()))


def test_sensor_numbers_come_from_stand_config() -> None:
    """Числа датчика в отборе точек — из tof_model.yaml и drone_geometry.yaml, не копии."""
    import yaml
    cfg = Path(rs.__file__).resolve().parents[1] / "config"
    tof = yaml.safe_load((cfg / "tof_model.yaml").read_text())["tof"]
    assert rs.N_BEAMS == tof["count"] == len(tof["angles_deg"])
    assert (rs.CONE_DEG, rs.CONE_RAYS, rs.FIX_FRAMES) == (tof["fov_deg"], tof["rays"], round(tof["rate_hz"]))
    assert (rs.SIGMA_FRAC, rs.SIGMA_FLOOR) == (tof["noise"]["sigma_frac"], tof["noise"]["sigma_floor_m"])
    assert rs.RING_R == yaml.safe_load((cfg / "drone_geometry.yaml").read_text())["geometry"]["sensor_ring_r"]
