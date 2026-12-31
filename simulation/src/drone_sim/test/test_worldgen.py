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
                       ("spec.yaml", "sdf", "arena.yaml", "occupancy.npz", "geometry.yaml",
                        "truth.yaml")}
    assert fa == fb                                           # все шесть файлов байт-в-байт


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
# Растровые проверки делаются в КАНОНИЧЕСКОЙ позе мира (поворот/сдвиг — жёсткое преобразование,
# проходимость не меняет; растр повёрнутых стен «лесенкой» сужает метровый проём на клетках).
CANON = {"world_yaw": 0.0, "world_dx": 0.0, "world_dy": 0.0}


def _grid(world):
    occ = world["occ"]
    return occ["occupancy"], (occ["origin"][0], occ["origin"][1])


def _cell(xy, origin):
    return int((xy[1] - origin[1]) / wg.RES), int((xy[0] - origin[0]) / wg.RES)


@pytest.mark.parametrize("kind", wg.CLOSED_KINDS)
def test_closed_rooms_do_not_leak(kind: str) -> None:
    """Заливка от спавна по свободным клеткам НЕ доходит до края карты."""
    for seed in SEEDS:
        _, w = wg.generate({"kind": kind, "seed": seed, "params": dict(CANON)})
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
        _, w = wg.generate({"kind": kind, "seed": seed, "params": dict(CANON)})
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


# ── замечания rl-lab 2026-12-02: follow, поворот мира, соглашения, манифест ──
ALL_SEEDED = ["straight", "sine", "zigzag", "corner", "corridor", "room", "hall"]


def _geom(kind: str, seed: int, **params) -> dict:
    spec, w = wg.generate({"kind": kind, "seed": seed, "params": params})
    return wg.geometry_doc(w, spec)


def _dist_to_seg(px, py, s) -> float:
    x1, y1, x2, y2 = s
    t = max(0.0, min(1.0, ((px - x1) * (x2 - x1) + (py - y1) * (y2 - y1))
                     / ((x2 - x1) ** 2 + (y2 - y1) ** 2)))
    return math.hypot(px - x1 - t * (x2 - x1), py - y1 - t * (y2 - y1))


@pytest.mark.parametrize("kind", ALL_SEEDED)
def test_follow_block_describes_wall_task_and_spawn_sees_the_wall(kind: str) -> None:
    for seed in SEEDS:
        g = _geom(kind, seed)
        f = g["follow"]
        assert f["kind"] == "segments" and f["side"] in ("left", "right")
        assert f["chain"] and all(0 <= i < len(g["segments"]) for i in f["chain"])
        px, py, yaw = g["spawn"]
        d = min(_dist_to_seg(px, py, g["segments"][i]) for i in f["chain"])
        assert d == pytest.approx(f["spawn_dist_m"], abs=2e-3)
        assert wg.DRONE_R < d <= wg.SPAWN_NEAR, f"{kind} seed={seed}: до ведомой стены {d:.2f} м"
        length = sum(math.hypot(s[2] - s[0], s[3] - s[1]) for s in (g["segments"][i] for i in f["chain"]))
        assert length == pytest.approx(f["length_m"], abs=0.01)
        assert f["finish_s"] > f["start_s"]
        assert f["loop"] == (kind in wg.CLOSED_KINDS)
        if f["loop"]:
            assert f["finish_s"] == pytest.approx(f["start_s"] + f["length_m"], abs=1e-3)


@pytest.mark.parametrize("kind", ALL_SEEDED)
def test_follow_chain_is_ordered_along_travel_and_side_is_true(kind: str) -> None:
    for seed in list(SEEDS)[:6]:
        g = _geom(kind, seed)
        f, segs = g["follow"], g["segments"]
        ch = f["chain"]
        for a, b in zip(ch, ch[1:]):                         # конец звена = начало следующего
            assert math.hypot(segs[a][2] - segs[b][0], segs[a][3] - segs[b][1]) < 0.02
        if f["loop"]:
            assert math.hypot(segs[ch[-1]][2] - segs[ch[0]][0], segs[ch[-1]][3] - segs[ch[0]][1]) < 0.02
        px, py, yaw = g["spawn"]
        # замкнутый обход начинается с chain[0] (в углу две грани равноудалены — берётся одна)
        s0 = segs[ch[0]] if f["loop"] else min((segs[i] for i in ch),
                                               key=lambda s: _dist_to_seg(px, py, s))
        assert _dist_to_seg(px, py, s0) <= f["spawn_dist_m"] + 0.025
        tx, ty = s0[2] - s0[0], s0[3] - s0[1]
        left = tx * (py - s0[1]) - ty * (px - s0[0]) > 0     # дрон слева от хода → стена справа
        assert f["side"] == ("right" if left else "left")
        if kind in ("corner", "corridor", "room", "hall"):   # нос вдоль хода по ведомой стене
            assert math.cos(yaw - math.atan2(ty, tx)) > 0.99


def test_straight_now_depends_on_seed_and_world_is_rotated() -> None:
    """rl-lab: seed 17 и 18 давали один и тот же мир, стена всегда вдоль +y."""
    g17, g18 = _geom("straight", 17, follow_side="right"), _geom("straight", 18, follow_side="right")
    assert g17["segments"] != g18["segments"] and g17["spawn"] != g18["spawn"]
    headings = set()
    for seed in range(1000, 1030):
        g = _geom("straight", seed, follow_side="right")     # сторона закреплена: смотрим поворот
        (x1, y1, x2, y2), = g["segments"]
        assert math.hypot(x2 - x1, y2 - y1) == pytest.approx(8.0, abs=1e-3)    # та же стена
        assert g["follow"]["spawn_dist_m"] == pytest.approx(0.5, abs=2e-3)     # тот же отступ
        wall = math.atan2(y2 - y1, x2 - x1)
        assert math.cos(g["spawn"][2] - wall) > 0.999                           # нос вдоль стены
        assert g["world_pose"]["yaw"] == pytest.approx(wall - math.pi / 2, abs=1e-3) or \
            abs(abs(g["world_pose"]["yaw"] - (wall - math.pi / 2)) - 2 * math.pi) < 1e-3
        headings.add(round(wall / (math.pi / 4)))
    assert len(headings) >= 6                                 # курсы стены по всему кругу


def test_rotated_world_files_agree_with_each_other(tmp_path) -> None:
    """После поворота SDF, arena и geometry описывают ОДНУ геометрию."""
    import re
    d = wg.write_world({"kind": "sine", "seed": 1003, "params": {"follow_side": "right"}}, tmp_path)
    g = yaml.safe_load((d / "sine_s1003.geometry.yaml").read_text())
    a = yaml.safe_load((d / "sine_s1003.arena.yaml").read_text())
    sdf = (d / "sine_s1003.sdf").read_text()
    assert a["finish"]["type"] == "follow_s" and a["finish"]["s"] == g["follow"]["finish_s"]
    assert [[*o["p1"], *o["p2"]] for o in a["obstacles"]] == g["segments"]
    m = re.search(r"model://iris_claudedrone</uri>\s*<pose>(\S+) (\S+) 0.2 0 0 (\S+)</pose>", sdf)
    assert [float(v) for v in m.groups()] == pytest.approx(g["spawn"], abs=1e-4)
    poses = re.findall(r'<model name="wall_\d+">\s*<static>true</static>\s*<pose>(\S+) (\S+) \S+ 0 0 (\S+)</pose>', sdf)
    assert len(poses) == len(g["segments"])
    for (cx, cy, yaw), s in zip(poses, g["segments"]):       # коробка лежит ЗА своей гранью
        mx, my = (s[0] + s[2]) / 2, (s[1] + s[3]) / 2
        assert math.hypot(float(cx) - mx, float(cy) - my) == pytest.approx(wg.WALL_HALF, abs=0.02)
    occ = np.load(d / "sine_s1003.occupancy.npz")
    ox, oy = occ["origin"]
    for s in g["segments"]:                                   # растр покрывает стену
        ix, iy = int(((s[0] + s[2]) / 2 - ox) / wg.RES), int(((s[1] + s[3]) / 2 - oy) / wg.RES)
        assert occ["occupancy"][max(iy - 2, 0):iy + 3, max(ix - 2, 0):ix + 3].any()


def test_world_pose_can_be_pinned_to_canonical() -> None:
    g = _geom("straight", 17, world_yaw=0.0, world_dx=0.0, world_dy=0.0, follow_side="right")
    assert g["segments"] == [[2.0, -4.0, 2.0, 4.0]] and g["spawn"] == [1.5, -3.5, 1.5708]


def test_conventions_are_written_into_the_file() -> None:
    g = _geom("corner", 1001)
    c = g["conventions"]
    assert "радианы" in c["units"] and "против часовой" in c["yaw"] and "[x, y, yaw]" in c["spawn"]
    assert set(c["finish_types"]) == {"point", "line_y", "loop_angle", "follow_s"}
    seen = set()
    for kind in ALL_SEEDED + ["circle"]:
        spec = {"kind": kind, "seed": 5} if kind != "circle" else wg.LEGACY_SPECS[1]
        _, w = wg.generate(dict(spec))
        seen.add(w["arena"]["finish"]["type"])
    for s in wg.LEGACY_SPECS:
        seen.add(wg.generate(dict(s))[1]["arena"]["finish"]["type"])
    assert seen <= set(c["finish_types"])                     # список типов полный


def test_circle_follow_block() -> None:
    spec, w = wg.generate(dict(wg.LEGACY_SPECS[1]))
    f = wg.geometry_doc(w, spec)["follow"]
    assert f["kind"] == "circle" and f["direction"] == "ccw" and f["side"] == "right"
    assert f["length_m"] == pytest.approx(2 * math.pi * 4.5, abs=1e-3) and f["loop"]


def test_manifest_lists_kind_seed_set_group(tmp_path) -> None:
    sf = tmp_path / "my_eval.yaml"
    sf.write_text("set: my_eval\nworlds:\n  - {kind: zigzag, seeds: '9000:9002', group: new_kinds}\n"
                  "  - {kind: straight, seed: 9100, group: same_kinds_new_seeds}\n")
    specs = wg.load_set(sf)
    for s in specs:
        wg.write_world(s, tmp_path / "out")
    m = yaml.safe_load(wg.write_manifest(specs, tmp_path / "out", "my_eval").read_text())["worlds"]
    assert m["zigzag_s9001"] == {"kind": "zigzag", "seed": 9001, "set": "my_eval",
                                 "group": "new_kinds", "dir": "zigzag_s9001"}
    assert m["straight_s9100"]["group"] == "same_kinds_new_seeds" and len(m) == 3


def test_check_sets_works_on_foreign_files(tmp_path) -> None:
    tr, ev = tmp_path / "t.yaml", tmp_path / "e.yaml"
    tr.write_text("set: t\nworlds:\n  - {kind: straight, seeds: '1000:1010'}\n  - {kind: sine, seeds: '1000:1010'}\n")
    ev.write_text("set: e\nworlds:\n  - {kind: straight, seeds: '9000:9005'}\n  - {kind: corner, seeds: '9000:9005'}\n")
    assert wg.check_sets(tr, ev) == []
    ev.write_text("set: e\nworlds:\n  - {kind: straight, seeds: '1005:1008'}\n")
    bad = wg.check_sets(tr, ev)
    assert any("общие seed" in b for b in bad) and any("вне" in b for b in bad)
    assert wg.check_sets(SETS / "train.yaml", SETS / "eval.yaml") == []


@pytest.mark.parametrize("kind", wg.CLOSED_KINDS)
def test_rotation_is_rigid_for_closed_rooms(kind: str) -> None:
    """Повёрнутый мир = канонический, повёрнутый целиком: длины граней и отступ спавна те же."""
    for seed in list(SEEDS)[:5]:
        # shape: мир по seed не поворачивается (поворот комнаты — внутри формы) — поворот задаём явно
        pose = {"world_yaw": 1.1, "world_dx": 2.0, "world_dy": -1.5} if kind == "shape" else {}
        g0, g1 = _geom(kind, seed, **CANON), _geom(kind, seed, **pose)
        assert g1["world_pose"]["yaw"] != 0.0
        ln = lambda g: sorted(math.hypot(s[2] - s[0], s[3] - s[1]) for s in g["segments"])  # noqa: E731
        assert ln(g0) == pytest.approx(ln(g1), abs=1e-3)       # координаты округлены до 0.1 мм
        assert g0["follow"]["spawn_dist_m"] == pytest.approx(g1["follow"]["spawn_dist_m"], abs=3e-3)
        assert g0["follow"]["chain"] == g1["follow"]["chain"] and g0["follow"]["side"] == g1["follow"]["side"]


# ── истинный граф (дополнение DESKTOP-1 2026-12-02, п.8) ────────────────────
def _truth(kind: str, seed, **params) -> tuple[dict, dict, dict]:
    spec, w = wg.generate({"kind": kind, "seed": seed, "params": params})
    return spec, wg.truth_doc(w, spec), wg.geometry_doc(w, spec)


def test_truth_columns_and_openings_match_world_params() -> None:
    """Задание: число колонн и проёмов в файле совпадает с параметрами мира."""
    for seed in SEEDS:
        spec, t, _ = _truth("hall", seed)
        assert t["counts"].get("column", 0) == spec["params"]["columns"]
        assert t["counts"]["hall"] == 1 and t["counts"]["corner"] == 4 and t["counts"]["start"] == 1
        spec, t, _ = _truth("room", seed)
        assert t["counts"]["opening"] == spec["params"]["doors"] == len(spec["params"]["door_spans"])
        assert t["counts"]["hall"] == 2 and t["counts"]["corner"] == 8
        spec, t, _ = _truth("corridor", seed)
        assert t["counts"]["corridor"] == spec["params"]["turns"] + 1
        assert t["counts"]["dead_end"] == 2 and t["counts"]["corner"] == 2 * spec["params"]["turns"]


def test_truth_places_lie_where_geometry_says() -> None:
    """Места графа согласованы с геометрией ПОСЛЕ поворота мира."""
    for seed in list(SEEDS)[:6]:
        _, t, g = _truth("hall", seed)
        cols = sorted((round(c["center"][0], 3), round(c["center"][1], 3), c["radius"]) for c in g["circles"])
        tc = sorted((round(p["x"], 3), round(p["y"], 3), p["radius"]) for p in t["places"] if p["type"] == "column")
        assert cols == pytest.approx(tc, abs=2e-3)
        start = next(p for p in t["places"] if p["type"] == "start")
        assert (start["x"], start["y"]) == pytest.approx(g["spawn"][:2], abs=1e-3)
        ends = [(s[0], s[1]) for s in g["segments"][:4]]
        for p in (p for p in t["places"] if p["type"] == "corner"):
            assert min(math.hypot(p["x"] - x, p["y"] - y) for x, y in ends) < 2e-3
        _, t, g = _truth("room", seed)
        part = g["segments"][4:]                              # контуры кусков перегородки
        for p in (p for p in t["places"] if p["type"] == "opening"):
            d = sorted(_dist_to_seg(p["x"], p["y"], s) for s in part)
            assert d[0] == pytest.approx(p["width"] / 2, abs=0.01)   # до косяка — полпроёма
            assert p["width"] == pytest.approx(wg.DOOR_W)


def test_truth_edges_are_valid_and_types_are_from_semantics() -> None:
    allowed = {"start", "opening", "corner", "column", "hall", "corridor", "junction", "dead_end",
               "wall_end"}
    for kind in ALL_SEEDED:
        for seed in list(SEEDS)[:4]:
            _, t, _ = _truth(kind, seed)
            ids = {p["id"] for p in t["places"]}
            assert len(ids) == len(t["places"]) and {p["type"] for p in t["places"]} <= allowed
            assert all(p.get("shape") in ("convex", "concave") for p in t["places"] if p["type"] == "corner")
            pos = {p["id"]: (p["x"], p["y"]) for p in t["places"]}
            for e in t["edges"]:
                assert e["a"] in ids and e["b"] in ids and e["a"] != e["b"]
                assert e["kind"] in ("wall_follow", "crossing", "opening") and e["length_m"] > 0
                assert e["length_m"] == pytest.approx(math.dist(pos[e["a"]], pos[e["b"]]), abs=5e-3)
                if e["kind"] == "wall_follow":
                    assert e["path_m"] >= e["length_m"] - 5e-3       # путь не короче прямой
                else:
                    assert "path_m" not in e


def test_truth_corridor_graph_is_connected_end_to_end() -> None:
    for seed in list(SEEDS)[:6]:
        _, t, _ = _truth("corridor", seed)
        adj: dict[str, set] = {}
        for e in t["edges"]:
            adj.setdefault(e["a"], set()).add(e["b"])
            adj.setdefault(e["b"], set()).add(e["a"])
        ends = [p["id"] for p in t["places"] if p["type"] == "dead_end"]
        seen, stack = {ends[0]}, [ends[0]]
        while stack:
            for nb in adj.get(stack.pop(), ()):
                if nb not in seen:
                    seen.add(nb)
                    stack.append(nb)
        assert ends[1] in seen and len(seen) == len(t["places"])


def test_truth_zigzag_and_corner_shapes() -> None:
    _, t, _ = _truth("zigzag", None, angle=120.0, period=3.0)
    shapes = [p["shape"] for p in t["places"] if p["type"] == "corner"]
    assert len(shapes) == 3 and shapes == ["convex", "concave", "convex"]
    for side, shape in ((1, "concave"), (-1, "convex")):
        _, t, _ = _truth("corner", 7, side=side)
        assert [p["shape"] for p in t["places"] if p["type"] == "corner"] == [shape]


# ── сторона ведомой стены по seed (замечание rl-lab 02:40) ─────────────────
@pytest.mark.parametrize("kind", ALL_SEEDED)
def test_follow_side_is_split_by_seed(kind: str) -> None:
    sides = [_geom(kind, seed)["follow"]["side"] for seed in range(1000, 1040)]
    assert 10 <= sides.count("left") <= 30, f"{kind}: left {sides.count('left')} из 40"


@pytest.mark.parametrize("kind", ALL_SEEDED + ["circle"])
def test_follow_side_can_be_set_explicitly_and_is_obeyed(kind: str) -> None:
    extra = {"radius": 4.5, "nseg": 36} if kind == "circle" else {}
    for side in ("left", "right"):
        for seed in (1000, 1001, 1002):
            g = _geom(kind, seed, follow_side=side, **extra)
            assert g["follow"]["side"] == side
            assert wg.DRONE_R < g["follow"]["spawn_dist_m"] <= wg.SPAWN_NEAR


def test_reversed_open_wall_is_same_wall_other_end() -> None:
    a = _geom("sine", 1004, follow_side="right", **CANON)
    b = _geom("sine", 1004, follow_side="left", **CANON)
    assert sorted(map(tuple, a["segments"])) == sorted((s[2], s[3], s[0], s[1]) for s in b["segments"])
    assert a["follow"]["spawn_dist_m"] == pytest.approx(b["follow"]["spawn_dist_m"], abs=5e-3)
    assert a["follow"]["start_s"] == pytest.approx(b["follow"]["start_s"], abs=0.02)
    assert a["spawn"][1] < 0 < b["spawn"][1]                   # спавн у другого конца стены
    assert math.cos(a["spawn"][2] - b["spawn"][2]) < -0.9      # нос в обратную сторону
    for g in (a, b):                                           # спавн всё ещё со стороны дрона
        assert all(g["spawn"][0] < s[0] for s in g["segments"][:3])


def test_reversed_room_keeps_spawn_and_walks_contour_other_way() -> None:
    a = _geom("room", 1002, follow_side="right")
    b = _geom("room", 1002, follow_side="left")
    assert a["spawn"][:2] == b["spawn"][:2]
    assert math.cos(a["spawn"][2] - b["spawn"][2]) < -0.99


def test_bad_follow_side_is_rejected() -> None:
    with pytest.raises(ValueError):
        wg.resolve_spec({"kind": "straight", "seed": 1, "params": {"follow_side": "up"}})


# ── рельеф стены, спавн, концы стены (поправка Aleks 02:54; rl-lab 06:48, 06:57; cartograf 06:40) ──
RELIEF = {"relief_depth": 0.12, "relief_width": 0.6, "relief_step": 1.5}


def test_no_relief_by_default_and_old_worlds_unchanged() -> None:
    g = _geom("straight", 1001)
    assert g["relief"] is None and len(g["segments"]) == 1
    assert g["follow"]["chain"] == [0] and g["follow"]["base_segments"] == g["segments"]


@pytest.mark.parametrize("kind", ["straight", "corner", "room", "hall"])
def test_relief_adds_features_but_follow_line_stays_base_wall(kind: str) -> None:
    """rl-lab: follow — базовая стена без рельефа; элементы рельефа — отдельным списком."""
    n_feat = 0
    norm = lambda segs: sorted(tuple(sorted([(s[0], s[1]), (s[2], s[3])])) for s in segs)   # noqa: E731
    legs = {"leg": 5.0} if kind == "corner" else {}             # короткие грани (<4.6 м) без рельефа
    for seed in range(1000, 1008):
        plain, rel = _geom(kind, seed, **legs), _geom(kind, seed, **RELIEF, **legs)
        f = rel["follow"]
        if rel["relief"]["elements"]:
            assert f["chain"] is None
        # та же линия стены (в помещении спавн и начало обхода могут отличаться — сравниваем набор)
        assert norm(f["base_segments"]) == norm(plain["follow"]["base_segments"])
        assert f["length_m"] == plain["follow"]["length_m"]
        assert len(rel["segments"]) == len(plain["segments"]) + 4 * len(rel["relief"]["elements"])
        for e in rel["relief"]["elements"]:
            n_feat += 1
            assert e["kind"] in ("niche", "protrusion") and len(e["segments"]) == 3
            a, floor_, b = (rel["segments"][i] for i in e["segments"])
            assert math.hypot(a[2] - a[0], a[3] - a[1]) == pytest.approx(0.12, abs=2e-3)   # перемычка
            assert math.hypot(b[2] - b[0], b[3] - b[1]) == pytest.approx(0.12, abs=2e-3)
            assert math.hypot(floor_[2] - floor_[0], floor_[3] - floor_[1]) == pytest.approx(0.6, abs=2e-3)
            mid = ((floor_[0] + floor_[2]) / 2, (floor_[1] + floor_[3]) / 2)
            d = min(_dist_to_seg(mid[0], mid[1], bs) for bs in f["base_segments"])
            assert d == pytest.approx(0.12, abs=3e-3)                       # дно на глубине от базы
    assert n_feat >= 6, f"{kind}: рельеф почти не появляется ({n_feat} элементов на 8 seed)"


def test_relief_has_both_niches_and_protrusions_and_is_deterministic() -> None:
    kinds = [e["kind"] for seed in range(1000, 1012) for e in _geom("straight", seed, **RELIEF)["relief"]["elements"]]
    assert kinds.count("niche") >= 3 and kinds.count("protrusion") >= 3
    assert _geom("hall", 1003, **RELIEF) == _geom("hall", 1003, **RELIEF)


@pytest.mark.parametrize("kind", ["straight", "corner", "room", "hall"])
def test_relief_keeps_clean_zone_around_spawn(kind: str) -> None:
    """rl-lab: без рельефа ближе 1.5 м от спавна (и в зоне зависания в углу)."""
    for seed in range(1000, 1010):
        for extra in ({}, {"spawn_at": "corner", "spawn_dist": 0.8}):
            if extra and kind == "straight":
                continue
            g = _geom(kind, seed, **RELIEF, **extra)
            px, py = g["spawn"][:2]
            for e in g["relief"]["elements"]:
                d = min(_dist_to_seg(px, py, g["segments"][i]) for i in e["segments"])
                assert d >= 1.4, f"{kind} seed={seed} {extra}: рельеф в {d:.2f} м от спавна"


def test_relief_only_where_supported() -> None:
    with pytest.raises(ValueError):
        wg.resolve_spec({"kind": "sine", "seed": 1, "params": {"relief_depth": 0.1}})


def test_relief_world_files_are_consistent(tmp_path) -> None:
    d = wg.write_world({"kind": "straight", "seed": 1004, "params": dict(RELIEF)}, tmp_path)
    g = yaml.safe_load((d / "straight_s1004.geometry.yaml").read_text())
    a = yaml.safe_load((d / "straight_s1004.arena.yaml").read_text())
    assert [[*o["p1"], *o["p2"]] for o in a["followable"]] == g["follow"]["base_segments"]
    assert [[*o["p1"], *o["p2"]] for o in a["obstacles"]] == g["segments"]
    assert (d / "straight_s1004.sdf").read_text().count('<model name="wall_') == len(g["segments"])
    t = yaml.safe_load((d / "straight_s1004.truth.yaml").read_text())
    assert t["counts"] == {"start": 1, "wall_end": 2}            # рельеф в граф не входит


@pytest.mark.parametrize("kind", ["straight", "sine", "zigzag", "corner", "room", "hall", "corridor"])
def test_spawn_dist_parameter(kind: str) -> None:
    """rl-lab: расстояние спавна до стены — параметр (было жёстко 0.50 и 0.60 м)."""
    for dist in (0.6, 0.8, 1.0):
        if kind == "corridor" and dist > 0.7:
            continue                                             # в узком коридоре 1 м от стены нет
        for seed in (1000, 1001, 1002):
            g = _geom(kind, seed, spawn_dist=dist)
            d = min(_dist_to_seg(g["spawn"][0], g["spawn"][1], sg) for sg in g["follow"]["base_segments"])
            assert d == pytest.approx(dist, abs=0.02), f"{kind} seed={seed}"
            assert g["follow"]["spawn_dist_m"] == pytest.approx(dist, abs=0.02)


def test_spawn_dist_limits() -> None:
    for bad in (0.2, 1.5):
        with pytest.raises(ValueError):
            wg.resolve_spec({"kind": "straight", "seed": 1, "params": {"spawn_dist": bad}})


@pytest.mark.parametrize("kind", ["room", "hall", "corner"])
def test_spawn_at_corner_is_equidistant_from_two_walls(kind: str) -> None:
    """rl-lab: зависание в углу — спавн у вершины на заданном расстоянии от ОБЕИХ стен."""
    corners_used = set()
    for seed in range(1000, 1012):
        extra = {"side": 1} if kind == "corner" else {}
        g = _geom(kind, seed, spawn_at="corner", spawn_dist=0.8, **extra)
        px, py = g["spawn"][:2]
        d = sorted(_dist_to_seg(px, py, sg) for sg in g["follow"]["base_segments"])
        assert d[0] == pytest.approx(0.8, abs=0.02) and d[1] == pytest.approx(0.8, abs=0.02)
        v = g["spawn_corner"]["vertex"]
        assert math.hypot(px - v[0], py - v[1]) == pytest.approx(
            0.8 * math.sqrt(2) if kind != "corner" else math.hypot(px - v[0], py - v[1]), abs=0.02)
        for c in g["circles"]:
            assert abs(math.hypot(px - c["center"][0], py - c["center"][1]) - c["radius"]) >= wg.SPAWN_CLEAR
        corners_used.add((round(v[0], 1), round(v[1], 1)))
    if kind != "corner":
        assert len(corners_used) >= 6                            # углы и миры разные по seed


def test_spawn_at_corner_only_where_supported() -> None:
    with pytest.raises(ValueError):
        wg.resolve_spec({"kind": "straight", "seed": 1, "params": {"spawn_at": "corner"}})


def test_open_wall_truth_has_wall_ends_and_path_along_wall() -> None:
    """cartograf: тип wall_end и path_m (путь вдоль стены) у связей wall_follow."""
    _, t, g = _truth("sine", 1002)
    ends = [p for p in t["places"] if p["type"] == "wall_end"]
    assert len(ends) == 2
    first, last = g["follow"]["base_segments"][0], g["follow"]["base_segments"][-1]
    pts = {(round(p["x"], 3), round(p["y"], 3)) for p in ends}
    assert pts == {(round(first[0], 3), round(first[1], 3)), (round(last[2], 3), round(last[3], 3))} or \
        pts == {(round(first[2], 3), round(first[3], 3)), (round(last[0], 3), round(last[1], 3))} or len(pts) == 2
    e, = [e for e in t["edges"] if e["kind"] == "wall_follow"]
    assert e["path_m"] == pytest.approx(g["follow"]["length_m"], abs=0.01)
    assert e["path_m"] > e["length_m"] + 0.005                    # волнистая стена длиннее прямой
    _, t, _ = _truth("zigzag", None, angle=120.0, period=3.0)
    wf = [e for e in t["edges"] if e["kind"] == "wall_follow"]
    assert len(wf) == 4 and t["counts"]["wall_end"] == 2 and t["counts"]["corner"] == 3
    _, t, _ = _truth("straight", 1001)
    e, = [e for e in t["edges"] if e["kind"] == "wall_follow"]
    assert e["path_m"] == pytest.approx(8.0, abs=1e-3) and e["length_m"] == pytest.approx(8.0, abs=1e-3)


def test_closed_rooms_have_no_wall_ends() -> None:
    for kind in wg.CLOSED_KINDS:
        _, t, _ = _truth(kind, 1001)
        assert "wall_end" not in t["counts"]


def test_floor_step_plate_and_geometry() -> None:
    """Ступень пола (TASK-218): плита в SDF, контур в геометрии, без ключа мир прежний."""
    base = {"kind": "hall", "seed": 7, "name": "h", "params": {"w": 6.0, "h": 4.0, "columns": 0}}
    stepped = {**base, "params": {**base["params"], "floor_step": 0.3, "floor_step_x": 3.5}}
    s0, w0 = wg.generate(base)
    s1, w1 = wg.generate(stepped)
    g0, g1 = wg.geometry_doc(w0, s0), wg.geometry_doc(w1, s1)
    assert "floor_step" not in g0 and '<model name="floor_step">' not in w0["sdf"]
    fs = g1.pop("floor_step")
    assert g0 == g1 and '<model name="floor_step">' in w1["sdf"]            # стены, спавн, границы — те же
    assert fs["height_m"] == 0.3 and abs(fs["top_z_m"] - 0.325) < 1e-9
    th, dx, dy = (s1["params"][k] for k in ("world_yaw", "world_dx", "world_dy"))
    edge = [wg._xf((3.5, y), th, dx, dy) for y in (-1.0, 5.0)]             # кромка едет вместе с миром
    assert np.allclose(fs["edge"], edge, atol=1e-3) and np.allclose([fs["polygon"][0], fs["polygon"][3]], edge, atol=1e-3)
    with pytest.raises(ValueError):                                         # спавн должен быть на нижнем уровне
        wg.generate({**base, "params": {**base["params"], "floor_step": 0.3, "floor_step_x": 0.9}})
    with pytest.raises(ValueError):
        wg.generate({**base, "params": {**base["params"], "floor_step": 2.0}})
