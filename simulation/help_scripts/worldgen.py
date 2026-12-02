#!/usr/bin/env python3
"""worldgen.py — генератор миров из ОДНОГО описания: kind + params + seed (WORM1 B1-8, TASK-121).

Одно описание мира (YAML) детерминированно даёт ВСЕ файлы — один источник правды для
Gazebo и для быстрой учебной среды:
    <name>.spec.yaml       разрешённое описание (kind, seed, все параметры числами)
    <name>.sdf             мир Gazebo (без <gui>, спавн iris_claudedrone)
    <name>.arena.yaml      дескриптор для wall_gt_node (followable/obstacles/spawn/finish)
    <name>.occupancy.npz   растр препятствий (0.1 м/клетку)
    <name>.geometry.yaml   геометрия для учебной среды: отрезки и окружности ПОВЕРХНОСТЕЙ

Описание:
    kind: hall            # вид мира
    seed: 17              # для случайных параметров; один seed = один и тот же мир
    params: {w: 8.0}      # необязательно: заданное фиксируется, остальное — по seed
    name: my_hall         # необязательно (иначе <kind>_s<seed>)

Виды: straight, circle, sine(A, T), zigzag(angle, period), serrated, corner(angle) — стена;
      corridor(width, length, turns), room(w, h, doors), hall(w, h, columns) — ЗАМКНУТЫЕ помещения.

    worldgen.py --spec <file.yaml> [--out <dir>]
    worldgen.py --kind hall --seed 17 --out <dir>
    worldgen.py --kind room --seeds 1000:1100 --out <dir>      # пакетно, [1000, 1100)
    worldgen.py --set worlds/sets/train.yaml --out <dir>       # весь набор
    worldgen.py --legacy --out <dir>                           # шесть арен V5 (регрессия)

Случайность — ТОЛЬКО из numpy Generator(seed) (никакого модуля random / глобального состояния).
Шесть арен V5 воспроизводятся бит-в-бит (arena.yaml и occupancy) — LEGACY_SPECS + тест.
gen_worlds_v5.py не удалён: общие шаблоны SDF и растеризация берутся из него.
"""
from __future__ import annotations

import argparse
import io
import math
import sys
import zipfile
from collections import deque
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parent))
import gen_worlds_v5 as legacy        # noqa: E402  шаблоны SDF, растеризация, polyline-арены

SIM_ROOT = Path(__file__).resolve().parent.parent
WALL_T, WALL_HALF, WALL_H, RES = legacy.WALL_T, legacy.WALL_HALF, legacy.WALL_H, legacy.RES
DRONE_R = 0.32          # опасный радиус дрона (prop_tip, drone_geometry.yaml), м
SPAWN_CLEAR = 0.6       # мин. зазор центра от препятствий для спавна и цели, м
DOOR_W = 1.0            # ширина дверного проёма, м
FORMAT = "worldgen_v1"

# диапазоны случайных параметров (по seed). (lo, hi) — равномерно; int-диапазон включительно.
RANGES = {
    "sine": {"A": (0.2, 0.6), "T": (4.0, 9.0)},
    "zigzag": {"angle": (100.0, 150.0), "period": (2.0, 4.0)},
    "corner": {"angle": (60.0, 150.0), "leg": (3.0, 5.0)},
    "corridor": {"width": (1.4, 2.2), "length": (3.0, 6.0), "turns": (1, 3)},
    "room": {"w": (4.0, 8.0), "h": (4.0, 8.0), "doors": (1, 2)},
    "hall": {"w": (6.0, 10.0), "h": (6.0, 10.0), "columns": (2, 6)},
}
DEFAULTS = {
    "straight": {"wall_x": 2.0, "y0": -4.0, "y1": 4.0},
    "circle": {"radius": 4.5, "nseg": 36},
    "sine": {"wall_x": 2.0, "half_len": 4.0, "nseg": 48},
    "zigzag": {"wall_x": 2.0, "half_len": 2.5},
    "serrated": {"amp": 0.12, "period": 0.5},
    "corner": {"side": None},
    "corridor": {}, "room": {}, "hall": {"column_r": None},
}
KINDS = tuple(DEFAULTS)
CLOSED_KINDS = ("corridor", "room", "hall")

# шесть арен V5: канонические описания (регрессия бит-в-бит)
LEGACY_SPECS = [
    {"kind": "straight", "name": "v5_p0_straight", "params": {"wall_x": 2.0, "y0": -4.0, "y1": 4.0}},
    {"kind": "circle", "name": "v5_p2_circle_r45", "params": {"radius": 4.5, "nseg": 36}},
    {"kind": "sine", "name": "v5_p3_sine_l0", "params": {"A": 0.3, "T": 8.0}},
    {"kind": "sine", "name": "v5_p3_sine_l1", "params": {"A": 0.5, "T": 5.0}},
    {"kind": "zigzag", "name": "v5_p4_zigzag_120", "params": {"angle": 120.0, "period": 3.0}},
    {"kind": "serrated", "name": "p5_serrated", "params": {"amp": 0.12, "period": 0.5}},
]


# ══════════════════════════ описание → параметры ═══════════════════════
def resolve_spec(spec: dict) -> dict:
    """Описание → полное: все параметры числами. Недостающие — по seed из RANGES (в порядке
    ключей RANGES, каждый параметр тянет своё число — фиксация одного не сдвигает остальные)."""
    kind = spec.get("kind")
    if kind not in KINDS:
        raise ValueError(f"неизвестный kind={kind!r}; допустимо {KINDS}")
    seed = spec.get("seed")
    given = dict(spec.get("params") or {})
    params = dict(DEFAULTS[kind])
    ranges = RANGES.get(kind, {})
    missing = [k for k in ranges if k not in given]
    if missing and seed is None:
        raise ValueError(f"kind={kind}: не заданы {missing} и нет seed — нечем выбрать")
    rng = np.random.default_rng(seed) if seed is not None else None
    for key, (lo, hi) in ranges.items():
        if isinstance(lo, int):
            v = int(rng.integers(lo, hi + 1)) if rng is not None else None
        else:
            v = round(float(rng.uniform(lo, hi)), 3) if rng is not None else None
        if key not in given:
            params[key] = v
    params.update(given)
    name = spec.get("name") or (f"{kind}_s{seed}" if seed is not None else kind)
    return {"format": FORMAT, "name": name, "kind": kind, "seed": seed, "params": params}


def _layout_rng(spec: dict) -> np.random.Generator:
    """Генератор для РАСКЛАДКИ (двери, колонны, повороты) — отдельный поток от параметров."""
    return np.random.default_rng([0 if spec["seed"] is None else int(spec["seed"]), 1])


# ══════════════════════════ стены-полилинии (как V5) ═══════════════════
def _from_legacy(built, spec: dict) -> dict:
    name, sdf, arena, occ = built
    surfaces = [dict(o) for o in arena["obstacles"]]
    return {"name": name, "sdf": sdf, "arena": arena, "occ": occ, "surfaces": surfaces,
            "closed": arena["finish"]["type"] == "loop_angle"}


def build_straight(spec: dict) -> dict:
    p = spec["params"]
    name, face_x, y0, y1 = spec["name"], float(p["wall_x"]), float(p["y0"]), float(p["y1"])
    length = y1 - y0
    wall_cx = face_x + WALL_T / 2
    half_x, half_y = 4.0, length / 2 + 1.0
    sdf = legacy._HEADER.format(name=name)
    sdf += legacy._FLOOR.format(cx=0, cy=0, sx=2 * half_x, sy=2 * half_y)
    sdf += legacy._wall_box("wall_main", wall_cx, (y0 + y1) / 2, length, math.pi / 2,
                            color=(0.85, 0.12, 0.12))
    spawn = dict(sx=face_x - 0.50, sy=y0 + 0.5, syaw=math.pi / 2)
    sdf += legacy._FOOTER.format(**spawn)
    seg = {"type": "segment", "p1": [face_x, y0], "p2": [face_x, y1]}
    arena = {
        "name": name, "stage": "P0",
        "spawn": [round(spawn["sx"], 3), round(spawn["sy"], 3), round(spawn["syaw"], 4)],
        "spawn_note": "зазор центра от стены 0.50 = d*(0.40)+ring(0.10), старт у начала стены, нос +Y",
        "finish": {"type": "line_y", "y": y1 - 0.5, "desc": "прошёл длину стены"},
        "followable": [dict(seg)], "obstacles": [dict(seg)], "r_usable": 1.2,
        "note": "geometry = ПОВЕРХНОСТЬ = env-линия rl-lab x=2.0 БИТ-В-БИТ",
    }
    grid, nx, ny = legacy._rasterize([(wall_cx, y0, wall_cx, y1)], half_x, half_y)
    occ = dict(occupancy=grid, resolution=RES, origin=[-half_x, -half_y], shape=[ny, nx],
               cy="south_iy0")
    return _from_legacy((name, sdf, arena, occ), spec)


def build_circle(spec: dict) -> dict:
    p = spec["params"]
    name, face_r, nseg = spec["name"], float(p["radius"]), int(p["nseg"])
    R = face_r + WALL_T / 2
    sdf = legacy._HEADER.format(name=name)
    sdf += legacy._FLOOR.format(cx=0, cy=0, sx=2 * R + 1.5, sy=2 * R + 1.5)
    seg_len = 2 * R * math.tan(math.pi / nseg) + WALL_T
    for k in range(nseg):
        a = 2 * math.pi * k / nseg
        sdf += legacy._wall_box(f"wall_{k:02d}", R * math.cos(a), R * math.sin(a), seg_len,
                                a + math.pi / 2)
    spawn = dict(sx=face_r - 0.50, sy=0.0, syaw=math.pi / 2)
    sdf += legacy._FOOTER.format(**spawn)
    circ = {"type": "circle", "center": [0.0, 0.0], "radius": face_r, "inside": True}
    arena = {
        "name": name, "stage": "P2",
        "spawn": [round(spawn["sx"], 3), round(spawn["sy"], 3), round(spawn["syaw"], 4)],
        "spawn_note": "зазор центра от стены 0.50 = d*(0.40)+ring(0.10), у стены, нос по касательной +Y",
        "finish": {"type": "loop_angle", "budget_rad": 2 * math.pi,
                   "desc": "обошёл периметр (накопл. угол 2π) = пересёк финиш-линию"},
        "followable": [dict(circ)], "obstacles": [dict(circ)], "r_usable": 1.2,
        "note": "geometry = ПОВЕРХНОСТЬ = env Circle R=4.5 БИТ-В-БИТ",
    }
    segs = []
    for k in range(nseg):
        a0, a1 = 2 * math.pi * k / nseg, 2 * math.pi * (k + 1) / nseg
        segs.append((R * math.cos(a0), R * math.sin(a0), R * math.cos(a1), R * math.sin(a1)))
    half = R + 0.75
    grid, nx, ny = legacy._rasterize(segs, half, half)
    occ = dict(occupancy=grid, resolution=RES, origin=[-half, -half], shape=[ny, nx],
               cy="south_iy0")
    return _from_legacy((name, sdf, arena, occ), spec)


def build_sine(spec: dict) -> dict:
    p = spec["params"]
    A, T, L, N, x0 = float(p["A"]), float(p["T"]), float(p["half_len"]), int(p["nseg"]), float(p["wall_x"])
    ys = [-L + 2 * L * k / N for k in range(N + 1)]
    surf = [(x0 + A * math.sin(2 * math.pi * y / T), y) for y in ys]
    return _from_legacy(legacy._poly_arena(spec["name"], "P3", surf, y_spawn=-L + 0.5,
                                           finish_y=L - 0.5, color=(0.30, 0.55, 0.85)), spec)


def build_zigzag(spec: dict) -> dict:
    p = spec["params"]
    T, L, x0 = float(p["period"]), float(p["half_len"]), float(p["wall_x"])
    theta = math.radians((180.0 - float(p["angle"])) / 2.0)      # грань от вертикали
    A = math.tan(theta) * T / 4.0
    n_vert = int(2 * L / (T / 2)) + 2
    verts = [(x0 + (A if k % 2 == 0 else -A), -L + k * (T / 2)) for k in range(n_vert)]
    surf = []
    for i in range(len(verts) - 1):
        (ax, ay), (bx, by) = verts[i], verts[i + 1]
        for k in range(8):
            t = k / 8
            surf.append((ax + t * (bx - ax), ay + t * (by - ay)))
    surf.append(verts[-1])
    return _from_legacy(legacy._poly_arena(spec["name"], "P4", surf, y_spawn=-L + T / 4.0,
                                           finish_y=L - 0.5, color=(0.85, 0.45, 0.12)), spec)


def build_serrated(spec: dict) -> dict:
    amp, per = float(spec["params"]["amp"]), float(spec["params"]["period"])
    ys = [-4.0 + 8.0 * k / 320 for k in range(321)]
    surf = [(2.0 - amp * (1 - abs((((y + 4.0) / per) % 1.0) * 2 - 1)), y) for y in ys]
    return _from_legacy(legacy._poly_arena(spec["name"], "P5", surf, y_spawn=-3.5,
                                           color=(0.55, 0.35, 0.55)), spec)


# ══════════════════════════ общая сборка новых видов ═══════════════════
_COLUMN = """    <model name="{name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry>
          <material><ambient>0.55 0.55 0.6 1</ambient><diffuse>0.55 0.55 0.6 1</diffuse></material></visual>
      </link>
    </model>
"""


def _seg(a, b) -> dict:
    return {"type": "segment", "p1": [round(float(a[0]), 4), round(float(a[1]), 4)],
            "p2": [round(float(b[0]), 4), round(float(b[1]), 4)]}


def _box_from_face(a, b, outward) -> tuple[float, float, float, float]:
    """Грань a→b (поверхность, которую видит дрон) → (cx, cy, length, yaw) коробки стены,
    сдвинутой на полутолщину в сторону outward (от дрона). Длина +WALL_T — углы без щелей."""
    mx, my = (a[0] + b[0]) / 2 + outward[0] * WALL_HALF, (a[1] + b[1]) / 2 + outward[1] * WALL_HALF
    return mx, my, math.hypot(b[0] - a[0], b[1] - a[1]) + WALL_T, math.atan2(b[1] - a[1], b[0] - a[0])


def _polygon_faces(poly: list[tuple[float, float]]):
    """Замкнутый многоугольник (внутренние грани помещения) → [(a, b, outward_normal)]."""
    area = sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1]
               for i in range(len(poly))) / 2.0
    sign = 1.0 if area > 0 else -1.0            # CCW: наружу = правая нормаль
    out = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        tx, ty = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        out.append((a, b, (sign * ty, -sign * tx)))
    return out


def _raster(boxes, circles, bounds):
    """Растр: коробки стен (по осевой линии, утолщение как в V5) + ЗАЛИТЫЕ круги колонн."""
    x0, y0, x1, y1 = bounds
    half_x, half_y = (x1 - x0) / 2, (y1 - y0) / 2
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    segs = []
    for (bx, by, length, yaw) in boxes:
        dx, dy = math.cos(yaw) * (length - WALL_T) / 2, math.sin(yaw) * (length - WALL_T) / 2
        segs.append((bx - dx - cx, by - dy - cy, bx + dx - cx, by + dy - cy))
    grid, nx, ny = legacy._rasterize(segs, half_x, half_y)
    for (ccx, ccy, r) in circles:
        ys, xs = np.mgrid[0:ny, 0:nx]
        wx, wy = x0 + (xs + 0.5) * RES, y0 + (ys + 0.5) * RES
        grid[np.hypot(wx - ccx, wy - ccy) <= r + RES / 2] = 1
    return grid, nx, ny


def _free_mask(grid: np.ndarray, clearance: float) -> np.ndarray:
    """Клетки, где центр дрона стоит с зазором clearance от препятствий."""
    k = int(math.ceil(clearance / RES))
    occ = grid.astype(bool)
    out = occ.copy()
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            if dx * dx + dy * dy > k * k:
                continue
            sh = np.zeros_like(occ)
            ys0, ys1 = max(0, dy), min(occ.shape[0], occ.shape[0] + dy)
            xs0, xs1 = max(0, dx), min(occ.shape[1], occ.shape[1] + dx)
            sh[ys0:ys1, xs0:xs1] = occ[ys0 - dy:ys1 - dy, xs0 - dx:xs1 - dx]
            out |= sh
    return ~out


def _bfs(free: np.ndarray, start: tuple[int, int]) -> np.ndarray:
    """Расстояния (в клетках, 4-связность) от start по свободным клеткам; −1 = недостижимо."""
    dist = np.full(free.shape, -1, dtype=np.int32)
    if not free[start]:
        return dist
    dist[start] = 0
    q = deque([start])
    while q:
        y, x = q.popleft()
        for ny_, nx_ in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
            if 0 <= ny_ < free.shape[0] and 0 <= nx_ < free.shape[1] and free[ny_, nx_] \
                    and dist[ny_, nx_] < 0:
                dist[ny_, nx_] = dist[y, x] + 1
                q.append((ny_, nx_))
    return dist


def _cell(xy, bounds) -> tuple[int, int]:
    return int((xy[1] - bounds[1]) / RES), int((xy[0] - bounds[0]) / RES)


def _world(cell, bounds) -> tuple[float, float]:
    return (round(bounds[0] + (cell[1] + 0.5) * RES, 3), round(bounds[1] + (cell[0] + 0.5) * RES, 3))


def _pick_spawn_goal(grid, bounds, inside_pt, rng) -> tuple[tuple, tuple, float]:
    """Спавн и цель: свободные (зазор SPAWN_CLEAR), связаны путём для дрона (зазор DRONE_R),
    цель — самая дальняя по пути из 12 случайных кандидатов спавна берём лучшую пару."""
    safe = _free_mask(grid, SPAWN_CLEAR)
    passable = _free_mask(grid, DRONE_R)
    reach = _bfs(passable, _cell(inside_pt, bounds)) >= 0      # только ВНУТРИ помещения
    cand = np.argwhere(safe & reach)
    if len(cand) < 2:
        raise ValueError("нет свободного места для спавна и цели (помещение слишком тесное)")
    best = None
    for idx in rng.choice(len(cand), size=min(12, len(cand)), replace=False):
        s = tuple(int(v) for v in cand[idx])
        d = _bfs(passable, s)
        d_goal = np.where(safe & (d >= 0), d, -1)
        g = np.unravel_index(int(np.argmax(d_goal)), d_goal.shape)
        if best is None or d_goal[g] > best[2]:
            best = (s, (int(g[0]), int(g[1])), int(d_goal[g]))
    s, g, steps = best
    if steps <= 0:
        raise ValueError("спавн и цель не связаны проходимым путём")
    return _world(s, bounds), _world(g, bounds), round(steps * RES, 2)


def _assemble(spec: dict, *, stage: str, faces, partitions=(), columns=(), bounds,
              inside_pt, closed: bool, spawn=None, goal=None, note: str = "") -> dict:
    """faces: [(a, b, outward)] — видимые грани стен; partitions: [(a, b)] — тонкие перегородки
    (видны с двух сторон); columns: [(cx, cy, r)]. → все файлы мира."""
    name = spec["name"]
    boxes = [_box_from_face(a, b, n) for a, b, n in faces]
    surfaces = [_seg(a, b) for a, b, _ in faces]
    for a, b in partitions:
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        tx, ty = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        nx_, ny_ = -ty * WALL_HALF, tx * WALL_HALF
        boxes.append(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, L, math.atan2(ty, tx)))
        c = [(a[0] + nx_, a[1] + ny_), (b[0] + nx_, b[1] + ny_),
             (b[0] - nx_, b[1] - ny_), (a[0] - nx_, a[1] - ny_)]
        surfaces += [_seg(c[i], c[(i + 1) % 4]) for i in range(4)]     # контур перегородки
    for cx, cy, r in columns:
        surfaces.append({"type": "circle", "center": [round(cx, 4), round(cy, 4)],
                         "radius": round(r, 4), "inside": False})
    grid, nx, ny = _raster(boxes, columns, bounds)
    rng = _layout_rng(spec)
    rng.random(64)                                   # отдельный участок потока для спавна
    path_len = None
    if spawn is None or goal is None:
        s, g, path_len = _pick_spawn_goal(grid, bounds, inside_pt, rng)
        spawn = spawn or s
        goal = goal or g
    yaw = round(math.atan2(goal[1] - spawn[1], goal[0] - spawn[0]), 4)

    sdf = legacy._HEADER.format(name=name)
    sdf += legacy._FLOOR.format(cx=round((bounds[0] + bounds[2]) / 2, 4),
                                cy=round((bounds[1] + bounds[3]) / 2, 4),
                                sx=round(bounds[2] - bounds[0], 4), sy=round(bounds[3] - bounds[1], 4))
    for i, (bx, by, length, byaw) in enumerate(boxes):
        sdf += legacy._wall_box(f"wall_{i:03d}", bx, by, length, byaw)
    for i, (cx, cy, r) in enumerate(columns):
        sdf += _COLUMN.format(name=f"column_{i:02d}", cx=cx, cy=cy, cz=WALL_H / 2, r=r, h=WALL_H)
    sdf += legacy._FOOTER.format(sx=spawn[0], sy=spawn[1], syaw=yaw)

    arena = {
        "name": name, "stage": stage,
        "spawn": [spawn[0], spawn[1], yaw],
        "spawn_note": f"зазор центра от препятствий ≥ {SPAWN_CLEAR} м, нос на цель",
        "finish": {"type": "point", "x": goal[0], "y": goal[1], "radius": 0.5,
                   "desc": "долетел до точки цели"},
        "followable": surfaces, "obstacles": surfaces, "r_usable": 1.2,
        "note": note or f"worldgen {spec['kind']} seed={spec['seed']}; geometry = видимые ПОВЕРХНОСТИ",
    }
    if path_len is not None:
        arena["path_len_m"] = path_len
    occ = dict(occupancy=grid, resolution=RES, origin=[round(bounds[0], 4), round(bounds[1], 4)],
               shape=[ny, nx], cy="south_iy0")
    return {"name": name, "sdf": sdf, "arena": arena, "occ": occ, "surfaces": surfaces,
            "closed": closed}


def _bounds(points, margin: float = 1.0):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    snap = lambda v, up: (math.ceil(v / RES) if up else math.floor(v / RES)) * RES   # noqa: E731
    return (round(snap(min(xs) - margin, False), 4), round(snap(min(ys) - margin, False), 4),
            round(snap(max(xs) + margin, True), 4), round(snap(max(ys) + margin, True), 4))


# ══════════════════════════ новые виды ═════════════════════════════════
def build_corner(spec: dict) -> dict:
    """Угол: стена вдоль +Y, в вершине поворот; angle — внутренний угол между гранями со
    стороны дрона (90 = прямой внутренний угол, 150 = пологий; side=−1 → угол наружу)."""
    p = spec["params"]
    rng = _layout_rng(spec)
    side = p.get("side")
    if side is None:
        side = int(rng.choice([-1, 1]))             # +1 поворот К дрону (вогнутый), −1 ОТ дрона
    ang, leg = math.radians(float(p["angle"])), float(p["leg"])
    v0, v1 = (2.0, -leg), (2.0, 0.0)
    turn = (math.pi - ang) * side                   # поворот курса грани (CCW = к −x = к дрону)
    hd = math.pi / 2 + turn
    v2 = (round(v1[0] + leg * math.cos(hd), 4), round(v1[1] + leg * math.sin(hd), 4))
    out1 = (1.0, 0.0)
    out2 = (math.sin(hd), -math.cos(hd))            # правая нормаль курса = от дрона
    faces = [(v0, v1, out1), (v1, v2, out2)]
    off = 0.6
    spawn = (round(v0[0] - off, 3), round(v0[1] + 0.5, 3))
    goal = (round(v2[0] - out2[0] * off - math.cos(hd) * 0.5, 3),
            round(v2[1] - out2[1] * off - math.sin(hd) * 0.5, 3))
    b = _bounds([v0, v1, v2, spawn, goal], margin=1.5)
    spec["params"]["side"] = side
    return _assemble(spec, stage="corner", faces=faces, bounds=b, inside_pt=spawn, closed=False,
                     spawn=spawn, goal=goal)


def build_room(spec: dict) -> dict:
    """Комната w×h, разделённая перегородкой с `doors` дверными проёмами (ширина DOOR_W)."""
    p = spec["params"]
    w, h, doors = float(p["w"]), float(p["h"]), int(p["doors"])
    rng = _layout_rng(spec)
    poly = [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]
    px = round(float(rng.uniform(0.35 * w, 0.65 * w)), 2)
    doors = max(1, min(doors, int((h - 1.2) // (DOOR_W + 0.8))))
    # двери: равные «ячейки» по высоте, в каждой проём со случайным сдвигом
    cell = h / doors
    gaps = []
    for k in range(doors):
        lo, hi = k * cell + 0.6, (k + 1) * cell - 0.6 - DOOR_W
        y = round(float(rng.uniform(lo, max(lo, hi))), 2)
        gaps.append((y, y + DOOR_W))
    parts, y_prev = [], 0.0
    for g0, g1 in gaps:
        if g0 - y_prev > 0.05:
            parts.append(((px, y_prev), (px, g0)))
        y_prev = g1
    if h - y_prev > 0.05:
        parts.append(((px, y_prev), (px, h)))
    spec["params"].update({"doors": doors, "partition_x": px,
                           "door_spans": [[round(a, 2), round(b, 2)] for a, b in gaps]})
    return _assemble(spec, stage="room", faces=_polygon_faces(poly), partitions=parts,
                     bounds=_bounds(poly), inside_pt=(px / 2, h / 2), closed=True)


def build_hall(spec: dict) -> dict:
    """Зал w×h с круглыми колоннами (число columns), раскладка по seed с зазорами ≥1.2 м."""
    p = spec["params"]
    w, h, n = float(p["w"]), float(p["h"]), int(p["columns"])
    rng = _layout_rng(spec)
    poly = [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]
    cols: list[tuple[float, float, float]] = []
    for _ in range(400):
        if len(cols) == n:
            break
        r = float(p["column_r"]) if p.get("column_r") else round(float(rng.uniform(0.15, 0.35)), 2)
        cx = round(float(rng.uniform(1.2 + r, w - 1.2 - r)), 2)
        cy = round(float(rng.uniform(1.2 + r, h - 1.2 - r)), 2)
        if all(math.hypot(cx - ox, cy - oy) >= r + orr + 1.2 for ox, oy, orr in cols):
            cols.append((cx, cy, r))
    spec["params"].update({"columns": len(cols), "column_list": [list(c) for c in cols]})
    free_pt = (0.7, 0.7)
    return _assemble(spec, stage="hall", faces=_polygon_faces(poly), columns=cols,
                     bounds=_bounds(poly), inside_pt=free_pt, closed=True)


def build_corridor(spec: dict) -> dict:
    """Замкнутый коридор шириной width с `turns` поворотами на 90° (ноги длиной ~length)."""
    p = spec["params"]
    wd, base_len, turns = float(p["width"]), float(p["length"]), int(p["turns"])
    rng = _layout_rng(spec)
    for _attempt in range(50):
        pts, heading = [(0.0, 0.0)], 0                      # курс: 0=+x 1=+y 2=−x 3=−y
        legs = []
        for k in range(turns + 1):
            L = round(float(base_len * rng.uniform(0.8, 1.2)), 2)
            dx, dy = ((1, 0), (0, 1), (-1, 0), (0, -1))[heading]
            a = pts[-1]
            b = (round(a[0] + dx * L, 2), round(a[1] + dy * L, 2))
            legs.append((a, b))
            pts.append(b)
            heading = (heading + int(rng.choice([-1, 1]))) % 4
        ok = True
        for i in range(len(legs)):                           # несоседние ноги не пересекаются
            for j in range(i + 2, len(legs)):
                (a, b), (c, d) = legs[i], legs[j]
                m = wd + WALL_T + 0.6
                if not (max(a[0], b[0]) + m < min(c[0], d[0]) or max(c[0], d[0]) + m < min(a[0], b[0])
                        or max(a[1], b[1]) + m < min(c[1], d[1]) or max(c[1], d[1]) + m < min(a[1], b[1])):
                    ok = False
        if ok:
            break
    else:
        raise ValueError("коридор: не удалось разложить без самопересечений")
    hw = wd / 2

    def dirv(a, b):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        return ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
    left, right = [], []
    for i, v in enumerate(pts):
        d_in = dirv(pts[i - 1], v) if i > 0 else dirv(v, pts[1])
        d_out = dirv(v, pts[i + 1]) if i < len(pts) - 1 else d_in
        n_in, n_out = (-d_in[1], d_in[0]), (-d_out[1], d_out[0])       # левая нормаль
        if i == 0 or i == len(pts) - 1:
            ext = -1.0 if i == 0 else 1.0                               # торец: +hw вдоль оси
            base = (v[0] + ext * d_in[0] * hw, v[1] + ext * d_in[1] * hw)
            left.append((base[0] + n_in[0] * hw, base[1] + n_in[1] * hw))
            right.append((base[0] - n_in[0] * hw, base[1] - n_in[1] * hw))
        else:                                                           # поворот 90°
            left.append((v[0] + (n_in[0] + n_out[0]) * hw, v[1] + (n_in[1] + n_out[1]) * hw))
            right.append((v[0] - (n_in[0] + n_out[0]) * hw, v[1] - (n_in[1] + n_out[1]) * hw))
    poly = [(round(x, 3), round(y, 3)) for x, y in left + right[::-1]]
    spawn = (round(pts[0][0], 3), round(pts[0][1], 3))
    goal = (round(pts[-1][0], 3), round(pts[-1][1], 3))
    spec["params"].update({"turns": turns, "centerline": [list(q) for q in pts]})
    return _assemble(spec, stage="corridor", faces=_polygon_faces(poly), bounds=_bounds(poly),
                     inside_pt=spawn, closed=True, spawn=spawn, goal=goal)


BUILDERS = {"straight": build_straight, "circle": build_circle, "sine": build_sine,
            "zigzag": build_zigzag, "serrated": build_serrated, "corner": build_corner,
            "corridor": build_corridor, "room": build_room, "hall": build_hall}


# ══════════════════════════ запись ═════════════════════════════════════
def _npz_bytes(arrays: dict) -> bytes:
    """Детерминированный .npz: фиксированные даты записей zip (np.savez пишет текущее время →
    два запуска давали разные байты). Читается обычным np.load."""
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
        for key in arrays:
            b = io.BytesIO()
            np.lib.format.write_array(b, np.asanyarray(arrays[key]), allow_pickle=False)
            info = zipfile.ZipInfo(key + ".npy", date_time=(1980, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            zf.writestr(info, b.getvalue())
    return buf.getvalue()


class _NoAlias(yaml.SafeDumper):
    """Без якорей &id/*id: один и тот же список в followable и obstacles пишется дважды явно."""

    def ignore_aliases(self, data):
        return True


def geometry_doc(world: dict, spec: dict) -> dict:
    """Геометрия для учебной среды: список отрезков и окружностей видимых поверхностей."""
    a = world["arena"]
    occ = world["occ"]
    return {
        "format": FORMAT, "name": world["name"], "kind": spec["kind"], "seed": spec["seed"],
        "closed": bool(world["closed"]),
        "segments": [[*s["p1"], *s["p2"]] for s in world["surfaces"] if s["type"] == "segment"],
        "circles": [{"center": list(s["center"]), "radius": s["radius"],
                     "inside": bool(s.get("inside", False))}
                    for s in world["surfaces"] if s["type"] == "circle"],
        "spawn": list(a["spawn"]), "finish": dict(a["finish"]),
        "bounds": [occ["origin"][0], occ["origin"][1],
                   round(occ["origin"][0] + occ["shape"][1] * RES, 4),
                   round(occ["origin"][1] + occ["shape"][0] * RES, 4)],
        "wall_height": WALL_H,
        "note": "segments [x1,y1,x2,y2] и circles — ПОВЕРХНОСТИ, которые видит дальномер; "
                "inside=true — дрон внутри окружности; единицы — метры, кадр мира Gazebo",
    }


def generate(spec_in: dict) -> tuple[dict, dict]:
    """Описание → (полное описание, мир). Чистая функция: без записи на диск."""
    spec = resolve_spec(spec_in)
    world = BUILDERS[spec["kind"]](spec)
    return spec, world


def write_world(spec_in: dict, out_root: Path) -> Path:
    spec, world = generate(spec_in)
    name = world["name"]
    d = Path(out_root) / name
    d.mkdir(parents=True, exist_ok=True)
    dump = lambda obj: yaml.dump(obj, Dumper=_NoAlias, sort_keys=False,   # noqa: E731
                                 allow_unicode=True)
    (d / f"{name}.spec.yaml").write_text(dump(spec))
    (d / f"{name}.sdf").write_text(world["sdf"])
    (d / f"{name}.arena.yaml").write_text(dump(world["arena"]))
    (d / f"{name}.occupancy.npz").write_bytes(_npz_bytes(world["occ"]))
    (d / f"{name}.geometry.yaml").write_text(dump(geometry_doc(world, spec)))
    return d


def load_set(path: Path) -> list[dict]:
    """Файл набора → список описаний. Запись: {kind, seed} | {kind, seeds: 'a:b'} | {kind, params, name}."""
    doc = yaml.safe_load(Path(path).read_text())
    out = []
    for e in doc["worlds"]:
        if "seeds" in e:
            a, b = (int(v) for v in str(e["seeds"]).split(":"))
            out += [{**{k: v for k, v in e.items() if k != "seeds"}, "seed": s} for s in range(a, b)]
        else:
            out.append(dict(e))
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--spec", help="YAML-описание мира")
    ap.add_argument("--kind", choices=KINDS)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--seeds", help="пакет: a:b → seed из [a, b)")
    ap.add_argument("--set", dest="set_file", help="файл набора (worlds/sets/*.yaml)")
    ap.add_argument("--legacy", action="store_true", help="шесть арен V5")
    ap.add_argument("--out", default=str(SIM_ROOT / "src/drone_sim/worlds/worm"))
    a = ap.parse_args()
    specs: list[dict] = []
    if a.spec:
        specs.append(yaml.safe_load(Path(a.spec).read_text()))
    if a.set_file:
        specs += load_set(Path(a.set_file))
    if a.legacy:
        specs += [dict(s) for s in LEGACY_SPECS]
    if a.kind:
        if a.seeds:
            lo, hi = (int(v) for v in a.seeds.split(":"))
            specs += [{"kind": a.kind, "seed": s} for s in range(lo, hi)]
        else:
            specs.append({"kind": a.kind, "seed": a.seed})
    if not specs:
        ap.error("нужно --spec, --kind, --set или --legacy")
    for s in specs:
        d = write_world(s, Path(a.out))
        print(f"[worldgen] {d.name}: {s.get('kind')} seed={s.get('seed')} → {d}")
    print(f"[worldgen] ✅ {len(specs)} миров → {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
