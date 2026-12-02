"""Тесты help_scripts/worldgen.py (WORM1 B1-8): детерминизм по seed, регрессия шести арен V5
бит-в-бит, замкнутость помещений, проходимость, непересечение наборов train/eval."""
from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

SIM = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(SIM / "help_scripts"))
_spec = importlib.util.spec_from_file_location("worldgen", SIM / "help_scripts" / "worldgen.py")
wg = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(wg)

V5 = SIM / "src" / "drone_sim" / "worlds" / "v5_krot"
SETS = SIM / "src" / "drone_sim" / "worlds" / "sets"
SEEDS = range(1000, 1012)


def _files(d: Path) -> dict[str, bytes]:
    return {p.name: p.read_bytes() for p in sorted(d.iterdir())}


# ── детерминизм ───────────────────────────────────────────────────────────
@pytest.mark.parametrize("kind", ["hall", "room", "corridor", "corner", "sine", "zigzag"])
def test_same_seed_gives_identical_files(kind: str, tmp_path) -> None:
    a = wg.write_world({"kind": kind, "seed": 17}, tmp_path / "a")
    b = wg.write_world({"kind": kind, "seed": 17}, tmp_path / "b")
    fa, fb = _files(a), _files(b)
    assert set(fa) == {f"{kind}_s17.{e}" for e in
                       ("spec.yaml", "sdf", "arena.yaml", "occupancy.npz", "geometry.yaml")}
    assert fa == fb                                           # все пять файлов байт-в-байт


@pytest.mark.parametrize("kind", ["hall", "room", "corridor", "corner"])
def test_different_seeds_give_different_worlds(kind: str) -> None:
    docs = {yaml.safe_dump(wg.geometry_doc(*reversed(wg.generate({"kind": kind, "seed": s}))),
                           sort_keys=True) for s in range(1000, 1010)}
    assert len(docs) >= 9


def test_fixed_param_is_respected_and_does_not_shift_others() -> None:
    free, _ = wg.generate({"kind": "hall", "seed": 5})
    fixed, _ = wg.generate({"kind": "hall", "seed": 5, "params": {"w": 7.5}})
    assert fixed["params"]["w"] == 7.5
    assert fixed["params"]["h"] == free["params"]["h"]        # остальные по seed те же
    assert fixed["params"]["columns"] in range(0, 7)


def test_missing_params_without_seed_is_an_error() -> None:
    with pytest.raises(ValueError):
        wg.resolve_spec({"kind": "hall"})
    with pytest.raises(ValueError):
        wg.resolve_spec({"kind": "castle", "seed": 1})


def test_no_randomness_outside_explicit_generator() -> None:
    """Задание: никакого random без явного генератора."""
    src = (SIM / "help_scripts" / "worldgen.py").read_text()
    code = "\n".join(l.split("#")[0] for l in src.split('"""')[2].splitlines())
    assert "import random" not in code and "np.random.seed" not in code
    assert "np.random.rand" not in code and "np.random.uniform" not in code


# ── регрессия шести арен V5 ───────────────────────────────────────────────
@pytest.mark.parametrize("spec", wg.LEGACY_SPECS, ids=[s["name"] for s in wg.LEGACY_SPECS])
def test_v5_arena_reproduced_bit_for_bit(spec: dict, tmp_path) -> None:
    name = spec["name"]
    d = wg.write_world(dict(spec), tmp_path)
    ref = V5 / name
    assert (d / f"{name}.arena.yaml").read_bytes() == (ref / f"{name}.arena.yaml").read_bytes()
    assert (d / f"{name}.sdf").read_bytes() == (ref / f"{name}.sdf").read_bytes()
    new, old = np.load(d / f"{name}.occupancy.npz"), np.load(ref / f"{name}.occupancy.npz")
    assert set(new.files) == set(old.files)
    for key in old.files:
        assert new[key].dtype == old[key].dtype and np.array_equal(new[key], old[key]), key


def test_all_six_v5_arenas_are_covered() -> None:
    assert {s["name"] for s in wg.LEGACY_SPECS} == {p.name for p in V5.iterdir() if p.is_dir()}


# ── замкнутость и проходимость ────────────────────────────────────────────
def _grid(world):
    occ = world["occ"]
    return occ["occupancy"], (occ["origin"][0], occ["origin"][1])


def _cell(xy, origin):
    return int((xy[1] - origin[1]) / wg.RES), int((xy[0] - origin[0]) / wg.RES)


@pytest.mark.parametrize("kind", wg.CLOSED_KINDS)
def test_closed_rooms_do_not_leak(kind: str) -> None:
    """Заливка от спавна по свободным клеткам НЕ доходит до края карты."""
    for seed in SEEDS:
        _, w = wg.generate({"kind": kind, "seed": seed})
        grid, origin = _grid(w)
        assert w["closed"]
        d = wg._bfs(grid == 0, _cell(w["arena"]["spawn"], origin))
        reached = d >= 0
        assert reached.any(), (kind, seed)
        border = np.zeros_like(reached)
        border[0, :] = border[-1, :] = border[:, 0] = border[:, -1] = True
        assert not (reached & border).any(), f"{kind} seed={seed}: помещение не замкнуто"


@pytest.mark.parametrize("kind", ["room", "hall", "corridor", "corner"])
def test_spawn_is_free_and_goal_is_reachable(kind: str) -> None:
    """Спавн и цель не в стене (зазор ≥ опасного радиуса дрона), путь для дрона существует."""
    for seed in SEEDS:
        _, w = wg.generate({"kind": kind, "seed": seed})
        grid, origin = _grid(w)
        a = w["arena"]
        passable = wg._free_mask(grid, wg.DRONE_R)
        s, g = _cell(a["spawn"], origin), _cell((a["finish"]["x"], a["finish"]["y"]), origin)
        assert passable[s], f"{kind} seed={seed}: спавн в стене/впритык"
        assert passable[g], f"{kind} seed={seed}: цель в стене/впритык"
        assert wg._bfs(passable, s)[g] > 0, f"{kind} seed={seed}: до цели нет пути"
        assert math.hypot(a["spawn"][0] - a["finish"]["x"], a["spawn"][1] - a["finish"]["y"]) > 1.5


def test_spawn_clear_of_every_surface_exactly() -> None:
    """Та же проверка по ТОЧНОЙ геометрии (отрезки/окружности), не по растру."""
    for kind in ("room", "hall", "corridor", "corner"):
        for seed in SEEDS:
            spec, w = wg.generate({"kind": kind, "seed": seed})
            g = wg.geometry_doc(w, spec)
            px, py = g["spawn"][:2]
            dmin = float("inf")
            for x1, y1, x2, y2 in g["segments"]:
                t = max(0.0, min(1.0, ((px - x1) * (x2 - x1) + (py - y1) * (y2 - y1))
                                 / ((x2 - x1) ** 2 + (y2 - y1) ** 2)))
                dmin = min(dmin, math.hypot(px - x1 - t * (x2 - x1), py - y1 - t * (y2 - y1)))
            for c in g["circles"]:
                dmin = min(dmin, abs(math.hypot(px - c["center"][0], py - c["center"][1]) - c["radius"]))
            assert dmin >= wg.DRONE_R + 0.1, f"{kind} seed={seed}: до поверхности {dmin:.2f} м"


def test_room_has_requested_doors_and_hall_columns() -> None:
    spec, w = wg.generate({"kind": "room", "seed": 3, "params": {"w": 7.0, "h": 7.0, "doors": 2}})
    assert len(spec["params"]["door_spans"]) == 2
    assert all(b - a == pytest.approx(wg.DOOR_W) for a, b in spec["params"]["door_spans"])
    spec, w = wg.generate({"kind": "hall", "seed": 3, "params": {"w": 9.0, "h": 9.0, "columns": 4}})
    g = wg.geometry_doc(w, spec)
    assert len(g["circles"]) == 4 and all(not c["inside"] for c in g["circles"])
    assert len(g["segments"]) == 4                              # четыре внутренние грани


def test_geometry_file_is_single_source_for_fast_env(tmp_path) -> None:
    d = wg.write_world({"kind": "hall", "seed": 17}, tmp_path)
    g = yaml.safe_load((d / "hall_s17.geometry.yaml").read_text())
    a = yaml.safe_load((d / "hall_s17.arena.yaml").read_text())
    assert g["format"] == wg.FORMAT and g["closed"] is True and g["seed"] == 17
    assert g["spawn"] == a["spawn"] and g["finish"] == a["finish"]
    segs = [[*o["p1"], *o["p2"]] for o in a["obstacles"] if o["type"] == "segment"]
    assert g["segments"] == segs                                # та же геометрия, что у wall_gt
    occ = np.load(d / "hall_s17.occupancy.npz")
    assert g["bounds"][:2] == [float(v) for v in occ["origin"]]


# ── наборы ────────────────────────────────────────────────────────────────
def test_eval_seeds_never_in_train() -> None:
    train, ev = wg.load_set(SETS / "train.yaml"), wg.load_set(SETS / "eval.yaml")
    ts = {s["seed"] for s in train if s.get("seed") is not None}
    es = {s["seed"] for s in ev if s.get("seed") is not None}
    assert ts and es and not (ts & es)
    lo, hi = yaml.safe_load((SETS / "train.yaml").read_text())["seed_range"]
    assert all(lo <= s < hi for s in ts)
    lo, hi = yaml.safe_load((SETS / "eval.yaml").read_text())["seed_range"]
    assert all(lo <= s < hi for s in es)
    names = lambda specs: {wg.resolve_spec(s)["name"] for s in specs}   # noqa: E731
    assert not (names(train) & names(ev))                       # и по имени мира тоже


def test_eval_has_kinds_absent_from_train() -> None:
    train, ev = wg.load_set(SETS / "train.yaml"), wg.load_set(SETS / "eval.yaml")
    new = {s["kind"] for s in ev if s.get("group") == "new_kinds"}
    assert new and not (new & {s["kind"] for s in train})


def test_every_world_of_both_sets_generates() -> None:
    for name in ("train.yaml", "eval.yaml"):
        for s in wg.load_set(SETS / name):
            wg.generate(s)
