"""TASK-218: миры-трубы — сечения по списку Aleks, размеры, совпадение стен Gazebo с поверхностями."""
import math
import re
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "help_scripts"))
import worldgen as wg                                                    # noqa: E402


def _rays(segs: np.ndarray, org, n: int = 720) -> np.ndarray:
    a = np.linspace(0, 2 * math.pi, n, endpoint=False) + 0.0013
    d = np.stack([np.cos(a), np.sin(a)], 1)[:, None, :]
    p, e = segs[None, :, :2], segs[None, :, 2:] - segs[None, :, :2]
    w = p - np.asarray(org)[None, None, :]
    den = d[..., 0] * e[..., 1] - d[..., 1] * e[..., 0]
    den = np.where(np.abs(den) < 1e-12, np.nan, den)
    t = (w[..., 0] * e[..., 1] - w[..., 1] * e[..., 0]) / den
    u = (w[..., 0] * d[..., 1] - w[..., 1] * d[..., 0]) / den
    return np.where((t > 0) & (u >= 0) & (u <= 1), t, np.inf).min(axis=1)


def _box_faces(sdf: str) -> np.ndarray:
    out = []
    for m in re.finditer(r'<model name="wall_\d+">.*?<pose>([-\d.]+) ([-\d.]+) [-\d.]+ 0 0 ([-\d.]+)</pose>'
                         r'.*?<size>([\d.]+) ([\d.]+) [\d.]+</size>', sdf, re.S):
        cx, cy, yaw, lx, ly = (float(v) for v in m.groups())
        c, s = math.cos(yaw), math.sin(yaw)
        q = [(cx + c * i * lx / 2 - s * j * ly / 2, cy + s * i * lx / 2 + c * j * ly / 2)
             for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        out += [[*q[k], *q[(k + 1) % 4]] for k in range(4)]
    return np.array(out)


@pytest.mark.parametrize("section", wg.TUBE_SECTIONS)
@pytest.mark.parametrize("size", [1.2, 1.5, 2.2, 3.0])
def test_gazebo_walls_match_surfaces(section: str, size: float) -> None:
    if section == "two_ledges" and size / 2 - wg.LEDGE_OUT < wg.TUBE_CLEAR:
        with pytest.raises(ValueError):
            wg.generate({"kind": "tube", "seed": 3, "params": {"section": section, "size": size}})
        return
    for gw in (wg.GROOVE_WIDTHS if "groove" in section or "ledge" in section else (0.2,)):
        spec, w = wg.generate({"kind": "tube", "seed": 3, "params": {
            "section": section, "size": size, "groove_w": gw, "bend": 0.1, "world_yaw": 0.0, "world_dx": 0.0,
            "world_dy": 0.0}})
        g = wg.geometry_doc(w, spec)
        segs = np.array(g["segments"])
        assert g["wall_height"] == 7.5 and g["closed"] and not g["circles"]
        org = g["spawn"][:2]
        d, box = _rays(segs, org), _rays(_box_faces(w["sdf"]), org)
        assert np.isfinite(d).all()                                  # контур замкнут
        assert d.min() >= (wg.SPAWN_CLEAR - 0.005 if size >= 2.0 else wg.DRONE_R + 0.005)    # в узких — впритык
        bad = np.abs(d - box) > 0.01
        assert bad.mean() <= 0.01, (section, size, gw, int(bad.sum()), float(np.abs(d - box).max()))
        assert "7.5000</size>" in w["sdf"] and '<model name="lid">' in w["sdf"]


def test_section_sizes_from_the_request() -> None:
    def radii(section, **kw):
        return np.hypot(*np.array(wg.tube_polygon(section, 2.0, **kw)).T)
    assert radii("round").min() == pytest.approx(1.0, abs=4e-3) and radii("round").max() < 1.001
    for gw in wg.GROOVE_WIDTHS:
        p = np.array(wg.tube_polygon("groove", 2.0, groove_w=gw))
        far = p[p[:, 0] > 1.2]
        assert len(far) == 2 and np.ptp(far[:, 1]) == pytest.approx(gw, abs=1e-3)      # ширина желоба
        assert far[:, 0].mean() == pytest.approx(math.sqrt(1 - (gw / 2) ** 2) + 0.5, abs=1e-3)   # глубина 50 см
    two = np.array(wg.tube_polygon("two_grooves", 2.0))
    assert (two[:, 0] > 1.2).sum() == 2 and (two[:, 0] < -1.2).sum() == 2
    led = np.array(wg.tube_polygon("ledge", 2.0))
    tip = led[(np.abs(led[:, 0]) <= 0.101) & (led[:, 1] > 0)]
    assert len(tip) >= 2 and tip[:, 1].min() == pytest.approx(math.sqrt(1 - 0.01) - 0.25, abs=1e-3)
    for seed in range(20):                                                   # неправильный пятиугольник
        p = np.array(wg.tube_polygon("pentagon_irregular", 2.0, seed=seed))
        sides = np.linalg.norm(p - np.roll(p, -1, 0), axis=1)
        assert len(p) == 5 and np.ptp(sides) > 0.05


def test_limits() -> None:
    for bad in ({"size": 1.1}, {"section": "square_bent", "bend": 0.4, "size": 1.2}, {"height": 25.0}, {"section": "oval"}, {"section": "square_bent", "bend": 0.7, "size": 2.0}):
        with pytest.raises(ValueError):
            wg.generate({"kind": "tube", "seed": 1, "params": bad})


def test_semicircle_and_bent_squares() -> None:
    one = np.array(wg.tube_polygon("square_one_round", 2.0))
    two = np.array(wg.tube_polygon("square_two_round", 2.0))
    assert one[:, 0].max() == pytest.approx(2.0) and one[:, 0].min() == pytest.approx(-1.0)
    assert two[:, 0].max() == pytest.approx(2.0) and two[:, 0].min() == pytest.approx(-2.0)
    for bend in wg.BEND_DEPTHS:
        p = np.array(wg.tube_polygon("square_bent", 2.0, bend=bend))
        assert len(p) == 8 and np.hypot(*p.T).min() == pytest.approx(1.0 - bend)


def test_grooves_and_ledge_are_tinted_only_there() -> None:
    for section, walls in (("groove", 3), ("two_grooves", 6), ("ledge", 0), ("two_ledges", 0), ("round", 0)):
        _, w = wg.generate({"kind": "tube", "seed": 1, "params": {"section": section, "size": 2.0}})
        assert sum(b[4] != (0.78, 0.78, 0.82) for b in w["boxes"]) == walls, section


@pytest.mark.parametrize("width", wg.GROOVE_WIDTHS)
def test_ledges_width_count_and_solid_body(width: float) -> None:
    for section, n in (("ledge", 1), ("two_ledges", 2)):
        p = np.array(wg.tube_polygon(section, 2.0, groove_w=width))
        tips = p[np.hypot(*p.T) < 0.9]
        assert len(tips) == 2 * n and np.ptp(tips[:, 0]) == pytest.approx(width, abs=1e-3)
        _, w = wg.generate({"kind": "tube", "seed": 1, "params": {"section": section, "size": 2.0,
                                                                    "groove_w": width}})
        assert len(w["solids"]) == n and w["sdf"].count('<model name="wall_9') == n


@pytest.mark.parametrize("params", [{"section": "pentagon", "tilt_deg": 10.0, "height": 20.0, "world_yaw": 0.7},
                                    {"section": "square", "size": 3.0, "taper_top": 0.0, "height": 20.0},
                                    {"section": "round", "tilt_deg": 5.0, "taper_top": 0.5, "height": 10.0}])
def test_tilted_and_tapered_walls_match_section_function(params: dict) -> None:
    """Внутренняя грань каждой наклонной коробки Gazebo лежит на сечении(z) из geometry.yaml."""
    spec, w = wg.generate({"kind": "tube", "seed": 3, "params": {"world_dx": 0.0, "world_dy": 0.0,
                                                                 "world_yaw": 0.0, **params}})
    g = wg.geometry_doc(w, spec)
    t, h = g["tube"], g["wall_height"]
    c, d = np.array(t["center"]), np.array(t["axis_per_m"])
    boxes = re.findall(r'<model name="wall_\d+">.*?<pose>([^<]+)</pose>.*?<size>([^<]+)</size>', w["sdf"], re.S)
    assert len(boxes) == len(g["segments"])
    for (pose, size), (x1, y1, x2, y2) in zip(boxes, g["segments"]):
        x, y, z, r, p, yw = map(float, pose.split())
        rz = np.array([[math.cos(yw), -math.sin(yw), 0], [math.sin(yw), math.cos(yw), 0], [0, 0, 1]])
        ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        n = (rz @ ry @ rx)[:, 1]                               # нормаль коробки
        thick = float(size.split()[1])
        mid = np.array([(x1 + x2) / 2, (y1 + y2) / 2])
        for zz in (0.0, h / 2, h * 0.9):
            s = 1 + (t["taper_top"] - 1) * zz / h
            pt = np.array([*(c + d * zz + s * (mid - c)), zz])      # середина грани на высоте zz
            assert abs(abs(n @ (pt - [x, y, z])) - thick / 2) < 2e-3
    x0, y0, x1, y1 = g["bounds"]
    top = c + d * h
    assert x0 < top[0] < x1 and y0 < top[1] < y1


def test_tilt_refused_for_concave_section() -> None:
    with pytest.raises(ValueError):
        wg.generate({"kind": "tube", "seed": 1, "params": {"section": "groove", "tilt_deg": 10.0}})


def test_narrow_tubes_are_marked_not_flyable() -> None:
    for params, fly in (({"section": "two_ledges", "size": 1.2, "groove_w": 0.3}, False),
                        ({"section": "round", "size": 1.2}, True), ({"section": "two_ledges", "size": 2.0}, True)):
        spec, w = wg.generate({"kind": "tube", "seed": 1, "params": params})
        g = wg.geometry_doc(w, spec)
        assert g["flyable"] is fly and (g["margin_m"] >= 0.03) is fly
