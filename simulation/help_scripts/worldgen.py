#!/usr/bin/env python3
"""worldgen.py — генератор миров из ОДНОГО описания: kind + params + seed (WORM1 B1-8, TASK-121).

Одно описание мира (YAML) детерминированно даёт ВСЕ файлы — один источник правды для
Gazebo и для быстрой учебной среды:
    <name>.spec.yaml       разрешённое описание (kind, seed, все параметры числами)
    <name>.sdf             мир Gazebo (без <gui>, спавн iris_claudedrone)
    <name>.arena.yaml      дескриптор для wall_gt_node (followable/obstacles/spawn/finish)
    <name>.occupancy.npz   растр препятствий (0.1 м/клетку)
    <name>.geometry.yaml   геометрия для учебной среды: отрезки и окружности ПОВЕРХНОСТЕЙ
    <name>.truth.yaml      ИСТИННЫЙ ГРАФ: места (start, opening, corner, column, hall, corridor,
                           dead_end) с координатами и связи с длиной — эталон для песочницы
                           картографа (типы — /data/git/cartograf/docs/SEMANTICS.md, черновик 0.1)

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

ПОВОРОТ И СДВИГ МИРА (замечание rl-lab 2026-12-02): при заданном seed весь мир повёрнут на
world_yaw ∈ [−π, π) и сдвинут на (world_dx, world_dy) ∈ [−3, 3] м — иначе стена во всех мирах
шла вдоль +y при x=2 и политика могла выучить мировой курс. Без seed (канон V5) — тождественно.
Отключить: params: {world_yaw: 0, world_dx: 0, world_dy: 0}.

ЗАДАЧА «ВЕСТИ СТЕНУ» — блок follow в .geometry.yaml: цепочка поверхностей по ходу движения,
сторона стены, длина, финиш по пути. Спавн гарантированно в пределах SPAWN_NEAR от цепочки.

    worldgen.py --check-sets <train.yaml> <eval.yaml>          # правило диапазонов seed на ЛЮБЫХ файлах

РЕЛЬЕФ СТЕНЫ (поправка Aleks 2026-12-02): params relief_depth > 0 → на прямых гранях (straight,
corner, внешний контур room/hall) по seed расставляются прямоугольные выступы (к дрону) и ниши
(от дрона): глубина relief_depth, ширина relief_width, средний шаг relief_step. По умолчанию
рельефа нет — прежние миры не меняются. В .geometry.yaml рельеф есть, в истинном графе — нет.
СПАВН: spawn_dist — расстояние спавна до ведомой стены; spawn_at: corner — спавн у вершины угла
на spawn_dist от ОБЕИХ стен (corner, room, hall).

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
import room_shapes                    # noqa: E402  замкнутые комнаты разной формы (K-2)

SIM_ROOT = Path(__file__).resolve().parent.parent
WALL_T, WALL_HALF, WALL_H, RES = legacy.WALL_T, legacy.WALL_HALF, legacy.WALL_H, legacy.RES
DRONE_R = 0.32          # опасный радиус дрона (prop_tip, drone_geometry.yaml), м
SPAWN_CLEAR = 0.6       # мин. зазор центра от препятствий для спавна и цели, м
DOOR_W = 1.0            # ширина дверного проёма, м
SPAWN_NEAR = 1.1        # спавн не дальше этого от ведомой стены (ToF видит её: клип 1.2 м)
FINISH_BACKOFF = 0.5    # открытая стена: финиш за 0.5 м до конца цепочки (как line_y в V5)
TRAIN_SEEDS, EVAL_SEEDS = (1000, 2000), (9000, 10000)
# общие необязательные параметры любого вида (не выбираются по seed)
COMMON = {"relief_depth": 0.0, "relief_width": 0.6, "relief_step": 1.5,
          "spawn_dist": None, "spawn_at": None,
          # ступень пола (TASK-218, постановка M3): плита высотой floor_step на части пола — от линии
          # x = floor_step_x (в кадре вида, до поворота мира) до края пола по +x; None — четверть пола
          "floor_step": 0.0, "floor_step_x": None}
FLOOR_TOP = 0.025         # верх плиты пола (плита 0.05 м с центром в z = 0)
FLOOR_STEP_MAX = 1.0      # выше — это уже стена, а не ступень
FLOOR_STEP_SPAWN = 0.6    # спавн — на нижнем уровне и не ближе этого к кромке ступени
RELIEF_KINDS = ("straight", "corner", "room", "hall")
RELIEF_END_MARGIN = 2.0   # без рельефа ближе этого к концам грани: там спавн (0.5 м от конца
                          # + 1.5 м чистой зоны, просьба rl-lab) и зона зависания в углу
RELIEF_SPAWN_CLEAR = 1.5  # спавн в помещениях — не ближе этого к элементу рельефа
CORNER_SPAWN_KINDS = ("corner", "room", "hall")
POSE_RANGES = {"world_yaw": (-math.pi, math.pi), "world_dx": (-3.0, 3.0), "world_dy": (-3.0, 3.0)}
FORMAT = "worldgen_v1"

# диапазоны случайных параметров (по seed). (lo, hi) — равномерно; int-диапазон включительно.
RANGES = {
    "sine": {"A": (0.2, 0.6), "T": (4.0, 9.0)},
    "zigzag": {"angle": (100.0, 150.0), "period": (2.0, 4.0)},
    "corner": {"angle": (60.0, 150.0), "leg": (3.0, 5.0)},
    "corridor": {"width": (1.4, 2.2), "length": (3.0, 6.0), "turns": (1, 3)},
    "room": {"w": (4.0, 8.0), "h": (4.0, 8.0), "doors": (1, 2)},
    "hall": {"w": (6.0, 10.0), "h": (6.0, 10.0), "columns": (2, 6)},
    "tube": {"size": (1.5, 2.2)},
}
DEFAULTS = {
    "straight": {"wall_x": 2.0, "y0": -4.0, "y1": 4.0},
    "circle": {"radius": 4.5, "nseg": 36},
    "sine": {"wall_x": 2.0, "half_len": 4.0, "nseg": 48},
    "zigzag": {"wall_x": 2.0, "half_len": 2.5},
    "serrated": {"amp": 0.12, "period": 0.5},
    "corner": {"side": None},
    "corridor": {}, "room": {}, "hall": {"column_r": None},
    # замкнутая комната семейства family, вписанная в квадрат size × size (room_shapes.py);
    # поворот комнаты — внутри формы, мир не сдвигается и не поворачивается (центр в (0, 0))
    "shape": {"family": None, "size": room_shapes.SIZE},
    # вертикальная труба (TASK-218): сечение section, size — поперечник (вписанный диаметр; у трапеции и
    # прямоугольника — меньшая сторона), height — высота стен, groove_w — ширина желоба
    "tube": {"section": None, "groove_w": 0.2, "bend": 0.25, "height": 7.5,
             "tilt_deg": 0.0, "taper_top": 1.0},
}
KINDS = tuple(DEFAULTS)
CLOSED_KINDS = ("corridor", "room", "hall", "shape", "tube")
# сечения труб — по списку Aleks 2026-12-30 (19:05)
TUBE_SECTIONS = ("square", "rect", "trapezoid", "rhombus", "pentagon", "pentagon_irregular", "round",
                 "groove", "two_grooves", "ledge", "two_ledges", "square_one_round", "square_two_round", "square_bent")
TUBE_MIN_SIZE, TUBE_MAX_SIZE = 1.2, 3.0       # диапазон Aleks 2026-12-30 (17:11)
TUBE_CLEAR = DRONE_R + 0.02                   # в трубе дрон обязан хотя бы помещаться (в 1.2 м — впритык)
TUBE_MAX_HEIGHT = 20.0                        # выше 8 м нижний дальномер высоту не меряет (слово Aleks: 10 и 20 м)
TUBE_CONVEX = ("square", "rect", "trapezoid", "rhombus", "pentagon", "pentagon_irregular", "round")
TUBE_MAX_TILT = 45.0                          # градусы от вертикали
BEND_DEPTHS = (0.1, 0.25, 0.4)                # излом стен внутрь: лёгкий, средний, глубокий
ROUND_N = 48                                  # круг многоугольником: отклонение от окружности ≤ 3.3 мм
GROOVE_DEPTH, GROOVE_WIDTHS = 0.5, (0.1, 0.2, 0.3)
LEDGE_OUT, LEDGE_W = 0.25, 0.2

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
    for key, val in COMMON.items():
        params.setdefault(key, val)
    params.update(given)
    if float(params["relief_depth"]) > 0 and kind not in RELIEF_KINDS:
        raise ValueError(f"relief_depth: рельеф есть только у видов {RELIEF_KINDS}, не у {kind}")
    if not 0.0 <= float(params["floor_step"]) <= FLOOR_STEP_MAX:
        raise ValueError(f"floor_step={params['floor_step']}: допустимо 0…{FLOOR_STEP_MAX} м")
    if params["spawn_at"] not in (None, "corner"):
        raise ValueError(f"spawn_at={params['spawn_at']!r}: допустимо только corner")
    if params["spawn_at"] == "corner" and kind not in CORNER_SPAWN_KINDS:
        raise ValueError(f"spawn_at: corner есть только у видов {CORNER_SPAWN_KINDS}, не у {kind}")
    if params["spawn_dist"] is not None and not DRONE_R + 0.1 <= float(params["spawn_dist"]) <= SPAWN_NEAR:
        raise ValueError(f"spawn_dist={params['spawn_dist']}: допустимо {DRONE_R + 0.1:.2f}…{SPAWN_NEAR} м "
                         "(ближе — винты у стены, дальше — стена вне дальности ToF)")
    pose_rng = np.random.default_rng([int(seed), 2]) if seed is not None else None
    for key, (lo, hi) in POSE_RANGES.items():
        v = round(float(pose_rng.uniform(lo, hi)), 4) if pose_rng is not None else 0.0
        if kind == "shape":
            v = 0.0
        params[key] = float(given[key]) if key in given else v
    # сторона ведомой стены (R5: намерение включает сторону): по seed пополам left/right;
    # без seed — None = естественная сторона вида (канон V5 не меняется)
    side_rng = np.random.default_rng([int(seed), 3]) if seed is not None else None
    fs = given.get("follow_side", str(side_rng.choice(["left", "right"])) if side_rng is not None else None)
    if fs not in (None, "left", "right"):
        raise ValueError(f"follow_side={fs!r}: допустимо left | right")
    params["follow_side"] = fs
    if kind == "shape":
        if params["family"] is None and seed is not None:     # семейство не задано — по seed
            params["family"] = room_shapes.FAMILIES[int(seed) % len(room_shapes.FAMILIES)]
        if params["family"] not in room_shapes.FAMILIES:
            raise ValueError(f"shape: family={params['family']!r}; допустимо {room_shapes.FAMILIES}")
        if seed is None:
            raise ValueError("shape: нужен seed")
    if kind == "tube":
        if params["section"] is None and seed is not None:    # сечение не задано — по seed по кругу
            params["section"] = TUBE_SECTIONS[int(seed) % len(TUBE_SECTIONS)]
        if params["section"] not in TUBE_SECTIONS:
            raise ValueError(f"tube: section={params['section']!r}; допустимо {TUBE_SECTIONS}")
        if not TUBE_MIN_SIZE <= float(params["size"]) <= TUBE_MAX_SIZE:
            raise ValueError(f"tube: size={params['size']} вне {TUBE_MIN_SIZE}…{TUBE_MAX_SIZE} м")
        if not 1.0 <= float(params["height"]) <= TUBE_MAX_HEIGHT:
            raise ValueError(f"tube: height={params['height']} вне 1…{TUBE_MAX_HEIGHT} м")
        tilt, taper = float(params["tilt_deg"]), float(params["taper_top"])
        if not 0.0 <= tilt <= TUBE_MAX_TILT or not 0.0 <= taper <= 1.0:
            raise ValueError(f"tube: tilt_deg 0…{TUBE_MAX_TILT}, taper_top 0…1; дано {tilt}, {taper}")
        if (tilt or taper != 1.0) and params["section"] not in TUBE_CONVEX:
            raise ValueError(f"tube: наклон и сужение — только у выпуклых сечений {TUBE_CONVEX}")
        if params["section"] == "two_ledges" and "size" not in given:     # по seed — не уже, чем влезает дрон
            params["size"] = max(float(params["size"]), 2 * (SPAWN_CLEAR + LEDGE_OUT))
        if params["section"] == "two_ledges" and float(params["size"]) / 2 - LEDGE_OUT < TUBE_CLEAR - 1e-9:
            raise ValueError(f"tube: two_ledges при size={params['size']} — между наростами нет места дрону")
        if params["section"] in ("groove", "two_grooves", "ledge", "two_ledges"):    # ширина желоба / нароста
            if "groove_w" not in given and seed is not None:
                params["groove_w"] = GROOVE_WIDTHS[(int(seed) // len(TUBE_SECTIONS)) % len(GROOVE_WIDTHS)]
        if params["section"] == "square_bent" and "bend" not in given:      # по seed — мельче в узкой трубе
            params["bend"] = round(min(float(params["bend"]), float(params["size"]) / 2 - SPAWN_CLEAR), 3)
        if params["section"] == "square_bent" and not 0 < float(params["bend"]) <= float(params["size"]) / 2 - TUBE_CLEAR:
            raise ValueError(f"tube: bend={params['bend']} — у оси не остаётся места дрону")
    name = spec.get("name") or (f"{kind}_s{seed}" if seed is not None else kind)
    if kind == "tube" and not spec.get("name"):
        name = f"tube_{params['section']}_s{seed}" if seed is not None else f"tube_{params['section']}"
    if kind == "shape" and not spec.get("name"):
        name = f"shape_{params['family']}_s{seed}"
    return {"format": FORMAT, "name": name, "kind": kind, "seed": seed, "params": params}


def _layout_rng(spec: dict) -> np.random.Generator:
    """Генератор для РАСКЛАДКИ (двери, колонны, повороты) — отдельный поток от параметров."""
    return np.random.default_rng([0 if spec["seed"] is None else int(spec["seed"]), 1])


# ══════════════════════════ стены-полилинии (как V5) ═══════════════════
def _from_legacy(built, spec: dict, boxes, floor) -> dict:
    """Мир в формулах V5 (тождественная поза) + структура (коробки, пол) для поворота."""
    name, sdf, arena, occ = built
    surfaces = [dict(o) for o in arena["obstacles"]]
    return {"name": name, "sdf": sdf, "arena": arena, "occ": occ, "surfaces": surfaces,
            "truth": _Truth(),
            "closed": arena["finish"]["type"] == "loop_angle", "boxes": boxes, "columns": [],
            "floor": floor, "poly_n": 0}


def _chain_boxes(surf_pts, color):
    """Те же коробки, что legacy._chain_sdf строит из поверхности: (cx, cy, length, yaw, color)."""
    c = legacy._offset_surface(surf_pts, -WALL_HALF)
    return [((c[i][0] + c[i + 1][0]) / 2, (c[i][1] + c[i + 1][1]) / 2,
             math.hypot(c[i + 1][0] - c[i][0], c[i + 1][1] - c[i][1]) + WALL_T,
             math.atan2(c[i + 1][1] - c[i][1], c[i + 1][0] - c[i][0]), color)
            for i in range(len(c) - 1)]


def build_straight(spec: dict) -> dict:
    p = spec["params"]
    name, face_x, y0, y1 = spec["name"], float(p["wall_x"]), float(p["y0"]), float(p["y1"])
    if float(p["relief_depth"]) > 0:                 # с рельефом — общая сборка (не формулы V5)
        sp_, gl_ = (face_x - 0.50, y0 + 0.5), (face_x - 0.50, y1 - 0.5)
        w = _assemble(spec, stage="P0", faces=[((face_x, y0), (face_x, y1), (1.0, 0.0))],
                      bounds=_bounds([(face_x, y0), (face_x, y1), sp_, gl_], margin=1.5),
                      inside_pt=sp_, closed=False, spawn=sp_, goal=gl_)
        w["truth"] = _Truth()
        return w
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
    w = _from_legacy((name, sdf, arena, occ), spec,
                     [(wall_cx, (y0 + y1) / 2, length, math.pi / 2, (0.85, 0.12, 0.12))],
                     (0.0, 0.0, 2 * half_x, 2 * half_y))
    w["truth"] = _Truth()
    return w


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
    boxes = [(R * math.cos(2 * math.pi * k / nseg), R * math.sin(2 * math.pi * k / nseg), seg_len,
              2 * math.pi * k / nseg + math.pi / 2, (0.78, 0.78, 0.82)) for k in range(nseg)]
    w = _from_legacy((name, sdf, arena, occ), spec, boxes, (0.0, 0.0, 2 * R + 1.5, 2 * R + 1.5))
    w["truth"] = _Truth()
    w["truth"].place("hall", (0.0, 0.0), radius=face_r, note="круглое помещение, дрон внутри")
    return w


def build_sine(spec: dict) -> dict:
    p = spec["params"]
    A, T, L, N, x0 = float(p["A"]), float(p["T"]), float(p["half_len"]), int(p["nseg"]), float(p["wall_x"])
    ys = [-L + 2 * L * k / N for k in range(N + 1)]
    surf = [(x0 + A * math.sin(2 * math.pi * y / T), y) for y in ys]
    col = (0.30, 0.55, 0.85)
    return _from_legacy(legacy._poly_arena(spec["name"], "P3", surf, y_spawn=-L + 0.5,
                                           finish_y=L - 0.5, color=col), spec,
                        _chain_boxes(surf, col), (0.0, 0.0, 10.0, 12.0))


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
    col = (0.85, 0.45, 0.12)
    w = _from_legacy(legacy._poly_arena(spec["name"], "P4", surf, y_spawn=-L + T / 4.0,
                                        finish_y=L - 0.5, color=col), spec,
                     _chain_boxes(surf, col), (0.0, 0.0, 10.0, 12.0))
    t = _Truth()
    ang = float(p["angle"])
    # дрон со стороны −x: вершина дальше от дрона (+A) — внутренний угол (concave),
    # вершина к дрону (−A) — внешний (convex). Крайние вершины — концы стены, не углы.
    ids = [t.place("corner", v, shape="concave" if k % 2 == 0 else "convex", angle_deg=ang)
           for k, v in enumerate(verts) if 0 < k < len(verts) - 1]
    for a_, b_ in zip(ids, ids[1:]):
        t.edge(a_, b_, "wall_follow")
    w["truth"] = t
    return w


def build_serrated(spec: dict) -> dict:
    amp, per = float(spec["params"]["amp"]), float(spec["params"]["period"])
    ys = [-4.0 + 8.0 * k / 320 for k in range(321)]
    surf = [(2.0 - amp * (1 - abs((((y + 4.0) / per) % 1.0) * 2 - 1)), y) for y in ys]
    col = (0.55, 0.35, 0.55)
    return _from_legacy(legacy._poly_arena(spec["name"], "P5", surf, y_spawn=-3.5, color=col),
                        spec, _chain_boxes(surf, col), (0.0, 0.0, 10.0, 12.0))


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


def _relief_faces(faces: list, spec: dict) -> tuple[list, list]:
    """Грани → грани с рельефом: прямоугольные выступы (к дрону) и ниши (от дрона).

    Каждая грань (a, b, outward) режется на куски В ПОРЯДКЕ a→b. Перемычки (поперёк стены,
    длиной depth) — тоже грани со своей нормалью. У концов грани RELIEF_END_MARGIN без рельефа.
    → (грани с рельефом, элементы [{kind, face, s0, s1, depth, first, count}]): first/count —
    какие куски в выходном списке принадлежат элементу."""
    p = spec["params"]
    depth = float(p["relief_depth"])
    if depth <= 0:
        return list(faces), []
    elements: list[dict] = []
    width, step = float(p["relief_width"]), float(p["relief_step"])
    rng = np.random.default_rng([0 if spec["seed"] is None else int(spec["seed"]), 4])
    out = []
    for a, b, n in faces:
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        tx, ty = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        if L < 2 * RELIEF_END_MARGIN + width:
            out.append((a, b, n))
            continue
        pt = lambda s_, off: (round(a[0] + tx * s_ + n[0] * off, 4),     # noqa: E731
                              round(a[1] + ty * s_ + n[1] * off, 4))
        fi = faces.index((a, b, n))
        cur_s, s_pos = 0.0, RELIEF_END_MARGIN + float(rng.uniform(0.0, 0.5 * step))
        while s_pos + width <= L - RELIEF_END_MARGIN:
            sign = 1.0 if rng.random() < 0.5 else -1.0      # +1 ниша (от дрона), −1 выступ
            off = sign * depth
            out.append((pt(cur_s, 0.0), pt(s_pos, 0.0), n))
            # перемычка «вход»: у ниши тело стены со стороны меньших s, у выступа — больших
            n_in = (-tx, -ty) if sign > 0 else (tx, ty)
            elements.append({"kind": "niche" if sign > 0 else "protrusion", "face": fi,
                             "s0": round(s_pos, 3), "s1": round(s_pos + width, 3),
                             "depth": depth, "first": len(out), "count": 3})
            out.append((pt(s_pos, 0.0), pt(s_pos, off), n_in))
            out.append((pt(s_pos, off), pt(s_pos + width, off), n))
            n_out = (tx, ty) if sign > 0 else (-tx, -ty)
            out.append((pt(s_pos + width, off), pt(s_pos + width, 0.0), n_out))
            cur_s = s_pos + width
            s_pos = cur_s + float(rng.uniform(0.6 * step, 1.4 * step))
        out.append((pt(cur_s, 0.0), b, n))
    return out, elements


def _seg(a, b) -> dict:
    return {"type": "segment", "p1": [round(float(a[0]), 4), round(float(a[1]), 4)],
            "p2": [round(float(b[0]), 4), round(float(b[1]), 4)]}


def _box_from_face(a, b, outward, ext_a: float = WALL_HALF,
                   ext_b: float = WALL_HALF) -> tuple[float, float, float, float]:
    """Грань a→b (поверхность, которую видит дрон) → (cx, cy, length, yaw) коробки стены,
    сдвинутой на полутолщину в сторону outward (от дрона). Коробка длиннее грани на ext_a и
    ext_b у концов a и b (по умолчанию по полутолщине — углы без щелей)."""
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    tx, ty = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    sh = (ext_b - ext_a) / 2
    mx = (a[0] + b[0]) / 2 + outward[0] * WALL_HALF + tx * sh
    my = (a[1] + b[1]) / 2 + outward[1] * WALL_HALF + ty * sh
    return mx, my, L + ext_a + ext_b, math.atan2(ty, tx)


def _room_boxes(faces) -> list:
    """Коробки замкнутой цепочки граней. У вогнутого угла (вершина смотрит внутрь комнаты)
    коробку за вершину НЕ продлеваем: продление торчало бы в комнату на полутолщину стены, и
    дальномер видел бы стену ближе, чем она в геометрии. Щели там нет — коробки соседних стен
    и так перекрываются за углом."""
    out, n = [], len(faces)
    for i, (a, b, nrm) in enumerate(faces):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        t = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
        n_prev, n_next = faces[i - 1][2], faces[(i + 1) % n][2]
        ext = []
        for sign, nb in ((-1.0, n_prev), (1.0, n_next)):          # конец a, конец b
            along = sign * (t[0] * nb[0] + t[1] * nb[1])          # < 0: продление ушло бы в комнату
            if along >= -1e-9:
                ext.append(WALL_HALF)                             # выпуклый угол — как раньше
                continue
            if nrm[0] * nb[0] + nrm[1] * nb[1] < -1e-6:           # угол больше 270°
                raise ValueError("вогнутый угол больше 270°: коробками стен без щели и без "
                                 "выступа в комнату не собрать — поправь форму комнаты")
            ext.append(0.0)
        ext_a, ext_b = ext
        out.append(_box_from_face(a, b, nrm, ext_a, ext_b))
    return out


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


def _near_faces_mask(shape, bounds, faces, max_d: float) -> np.ndarray:
    """Клетки не дальше max_d от граней faces (ведомая стена) — спавн берём только из них."""
    ys, xs = np.mgrid[0:shape[0], 0:shape[1]]
    wx, wy = bounds[0] + (xs + 0.5) * RES, bounds[1] + (ys + 0.5) * RES
    best = np.full(shape, np.inf)
    for a, b, _ in faces:
        ax, ay, bx, by = a[0], a[1], b[0], b[1]
        t = np.clip(((wx - ax) * (bx - ax) + (wy - ay) * (by - ay)) /
                    ((bx - ax) ** 2 + (by - ay) ** 2), 0.0, 1.0)
        best = np.minimum(best, np.hypot(wx - ax - t * (bx - ax), wy - ay - t * (by - ay)))
    return best <= max_d


def _pick_spawn_goal(grid, bounds, inside_pt, rng, near=None) -> tuple[tuple, tuple, float]:
    """Спавн и цель: свободные (зазор SPAWN_CLEAR), связаны путём для дрона (зазор DRONE_R),
    цель — самая дальняя по пути из 12 случайных кандидатов спавна берём лучшую пару."""
    safe = _free_mask(grid, SPAWN_CLEAR)
    passable = _free_mask(grid, DRONE_R)
    reach = _bfs(passable, _cell(inside_pt, bounds)) >= 0      # только ВНУТРИ помещения
    spawn_ok = safe & reach if near is None else safe & reach & near
    cand = np.argwhere(spawn_ok)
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
              inside_pt, closed: bool, spawn=None, goal=None, note: str = "",
              poly_n: int = 0, trim_reentrant: bool = False) -> dict:
    """trim_reentrant: грани — одна замкнутая цепочка, у вогнутых углов коробки не продлевать.
    faces: [(a, b, outward)] — видимые грани стен; partitions: [(a, b)] — тонкие перегородки
    (видны с двух сторон); columns: [(cx, cy, r)]. → все файлы мира."""
    name = spec["name"]
    base_faces = list(faces[:poly_n] if poly_n else faces)       # ведомая линия БЕЗ рельефа
    rf, relief = _relief_faces(base_faces, spec)
    faces = rf + (list(faces[poly_n:]) if poly_n else [])
    n_chain = len(rf)                                            # столько первых поверхностей — контур
    boxes = (_room_boxes(faces) if trim_reentrant and not relief
             else [_box_from_face(a, b, n) for a, b, n in faces])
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
        near = (_near_faces_mask(grid.shape, bounds, base_faces, SPAWN_NEAR - 0.15)
                if poly_n else None)                # −0.15: клетка растра ≠ точное расстояние
        if near is not None and relief:             # чистая зона: спавн не у элемента рельефа
            rel_faces = [faces[i] for e in relief for i in range(e["first"], e["first"] + e["count"])]
            near &= ~_near_faces_mask(grid.shape, bounds, rel_faces, RELIEF_SPAWN_CLEAR)
        s, g, path_len = _pick_spawn_goal(grid, bounds, inside_pt, rng, near)
        spawn = spawn or s
        goal = goal or g
    yaw = round(math.atan2(goal[1] - spawn[1], goal[0] - spawn[0]), 4)   # уточнится по follow

    arena = {
        "name": name, "stage": stage,
        "spawn": [spawn[0], spawn[1], yaw],
        "spawn_note": f"зазор центра от препятствий ≥ {SPAWN_CLEAR} м, нос на цель",
        "finish": {"type": "point", "x": goal[0], "y": goal[1], "radius": 0.5,
                   "desc": "долетел до точки цели"},
        "followable": [_seg(a, b) for a, b, _ in base_faces] if relief else surfaces,
        "obstacles": surfaces, "r_usable": 1.2,
        "note": note or f"worldgen {spec['kind']} seed={spec['seed']}; geometry = видимые ПОВЕРХНОСТИ",
    }
    if path_len is not None:
        arena["path_len_m"] = path_len
    occ = dict(occupancy=grid, resolution=RES, origin=[round(bounds[0], 4), round(bounds[1], 4)],
               shape=[ny, nx], cy="south_iy0")
    floor = (round((bounds[0] + bounds[2]) / 2, 4), round((bounds[1] + bounds[3]) / 2, 4),
             round(bounds[2] - bounds[0], 4), round(bounds[3] - bounds[1], 4))
    return {"name": name, "sdf": None, "arena": arena, "occ": occ, "surfaces": surfaces,
            "closed": closed, "boxes": [(*bx, (0.78, 0.78, 0.82)) for bx in boxes],
            "columns": list(columns), "floor": floor, "poly_n": poly_n,
            "loop": bool(poly_n), "n_chain": n_chain, "relief": relief,
            "base": [_seg(a, b) for a, b, _ in base_faces]}


def _bounds(points, margin: float = 1.0):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    snap = lambda v, up: (math.ceil(v / RES) if up else math.floor(v / RES)) * RES   # noqa: E731
    return (round(snap(min(xs) - margin, False), 4), round(snap(min(ys) - margin, False), 4),
            round(snap(max(xs) + margin, True), 4), round(snap(max(ys) + margin, True), 4))


# ══════════════════════════ истинный граф ══════════════════════════════
class _Truth:
    """Сборка истинного графа в КАНОНИЧЕСКОМ кадре мира (поворот применит _finalize)."""

    def __init__(self) -> None:
        self.places: list[dict] = []
        self.edges: list[dict] = []

    def place(self, typ: str, xy, **extra) -> int:
        self.places.append({"type": typ, "x": float(xy[0]), "y": float(xy[1]), **extra})
        return len(self.places) - 1

    def edge(self, a: int, b: int, kind: str, length: float | None = None) -> None:
        if length is None:
            pa, pb = self.places[a], self.places[b]
            length = math.hypot(pa["x"] - pb["x"], pa["y"] - pb["y"])
        self.edges.append({"a": a, "b": b, "kind": kind, "length_m": round(float(length), 3)})

    def ring(self, ids: list[int], kind: str = "wall_follow") -> None:
        for a, b in zip(ids, ids[1:] + ids[:1]):
            self.edge(a, b, kind)


def _attach_start(t: _Truth, spawn) -> None:
    """Место start + связь crossing до ближайшего другого места (если оно есть)."""
    others = list(range(len(t.places)))
    s_id = t.place("start", spawn)
    if others:
        near = min(others, key=lambda i: math.hypot(t.places[i]["x"] - spawn[0],
                                                    t.places[i]["y"] - spawn[1]))
        t.edge(s_id, near, "crossing")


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
    w = _assemble(spec, stage="corner", faces=faces, bounds=b, inside_pt=spawn, closed=False,
                  spawn=spawn, goal=goal)
    t = _Truth()
    # side=+1: стена поворачивает К дрону — внутренний угол; −1: ОТ дрона — внешний
    t.place("corner", v1, shape="concave" if side > 0 else "convex",
            angle_deg=round(float(p["angle"]), 3))
    w["truth"] = t
    # точка на биссектрисе со стороны дрона: внутренний угол — на d от ОБЕИХ граней
    # (масштаб 1/sin(θ/2)); внешний — на d от вершины (ближайшая точка стен)
    n1, n2 = (-out1[0], -out1[1]), (-out2[0], -out2[1])
    bl = math.hypot(n1[0] + n2[0], n1[1] + n2[1])
    bis = ((n1[0] + n2[0]) / bl, (n1[1] + n2[1]) / bl)
    scale = 1.0 / math.sin(ang / 2.0) if side > 0 else 1.0
    w["corner_spawns"] = [(v1, bis, scale)]
    return w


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
    wld = _assemble(spec, stage="room", faces=_polygon_faces(poly), partitions=parts,
                    bounds=_bounds(poly), inside_pt=(px / 2, h / 2), closed=True, poly_n=len(poly))
    t = _Truth()
    half = WALL_HALF
    left = t.place("hall", (px / 2, h / 2), w=round(px - half, 3), h=h, note="левая половина")
    right = t.place("hall", ((px + w) / 2, h / 2), w=round(w - px - half, 3), h=h,
                    note="правая половина")
    # углы каждой половины (внутренние; у перегородки — её грань)
    t.ring([t.place("corner", c, shape="concave", angle_deg=90.0) for c in
            ((0.0, 0.0), (px - half, 0.0), (px - half, h), (0.0, h))])
    t.ring([t.place("corner", c, shape="concave", angle_deg=90.0) for c in
            ((px + half, 0.0), (w, 0.0), (w, h), (px + half, h))])
    for g0, g1 in gaps:
        d = t.place("opening", (px, (g0 + g1) / 2), width=round(g1 - g0, 3),
                    note="дверной проём в перегородке")
        t.edge(d, left, "opening")
        t.edge(d, right, "opening")
    wld["truth"] = t
    r2 = 1.0 / math.sqrt(2.0)
    wld["corner_spawns"] = [((0.0, 0.0), (r2, r2), math.sqrt(2.0)), ((0.0, h), (r2, -r2), math.sqrt(2.0)),
                            ((w, 0.0), (-r2, r2), math.sqrt(2.0)), ((w, h), (-r2, -r2), math.sqrt(2.0))]
    return wld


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
    wld = _assemble(spec, stage="hall", faces=_polygon_faces(poly), columns=cols,
                    bounds=_bounds(poly), inside_pt=free_pt, closed=True, poly_n=len(poly))
    t = _Truth()
    centre = t.place("hall", (w / 2, h / 2), w=w, h=h)
    t.ring([t.place("corner", c, shape="concave", angle_deg=90.0) for c in poly])
    for cx, cy, r in cols:
        t.edge(t.place("column", (cx, cy), radius=r), centre, "crossing")
    wld["truth"] = t
    r2 = 1.0 / math.sqrt(2.0)
    wld["corner_spawns"] = [((0.0, 0.0), (r2, r2), math.sqrt(2.0)), ((0.0, h), (r2, -r2), math.sqrt(2.0)),
                            ((w, 0.0), (-r2, r2), math.sqrt(2.0)), ((w, h), (-r2, -r2), math.sqrt(2.0))]
    return wld


def build_shape(spec: dict) -> dict:
    """Замкнутая комната семейства family в квадрате size × size (K-2). Спавн — первая точка
    старта, цель — самая далёкая от неё; все точки старта идут в геометрию (starts)."""
    p = spec["params"]
    room = room_shapes.shape_room(p["family"], int(spec["seed"]), float(p["size"]))
    poly, cols, starts = room["poly"], room["columns"], room["starts"]
    s0 = (starts[0]["x"], starts[0]["y"])
    far = max(starts[1:], key=lambda s: math.hypot(s["x"] - s0[0], s["y"] - s0[1]))
    wld = _assemble(spec, stage="shape", faces=_polygon_faces(poly), columns=cols,
                    bounds=_bounds(poly), inside_pt=s0, closed=True, spawn=s0,
                    goal=(far["x"], far["y"]), poly_n=len(poly), trim_reentrant=True,
                    note=f"worldgen shape {p['family']} seed={spec['seed']}: комната в квадрате "
                         f"{p['size']} м; geometry = видимые ПОВЕРХНОСТИ")
    wld["shape"] = room
    return wld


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
    wld = _assemble(spec, stage="corridor", faces=_polygon_faces(poly), bounds=_bounds(poly),
                    inside_pt=spawn, closed=True, spawn=spawn, goal=goal, poly_n=len(poly))
    t = _Truth()
    prev = t.place("dead_end", (pts[0][0] - dirv(pts[0], pts[1])[0] * hw,
                                pts[0][1] - dirv(pts[0], pts[1])[1] * hw), note="торец у старта")
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        leg = t.place("corridor", ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), width=wd,
                      length=round(math.hypot(b[0] - a[0], b[1] - a[1]), 3))
        t.edge(prev, leg, "wall_follow")
        prev = leg
        if i < len(pts) - 2:                      # поворот в вершине b: внутренний и внешний угол
            d_in, d_out = dirv(a, b), dirv(b, pts[i + 2])
            n_in, n_out = (-d_in[1], d_in[0]), (-d_out[1], d_out[0])
            lpt = (b[0] + (n_in[0] + n_out[0]) * hw, b[1] + (n_in[1] + n_out[1]) * hw)
            rpt = (b[0] - (n_in[0] + n_out[0]) * hw, b[1] - (n_in[1] + n_out[1]) * hw)
            turn_left = d_in[0] * d_out[1] - d_in[1] * d_out[0] > 0
            inner, outer = (lpt, rpt) if turn_left else (rpt, lpt)
            cv = t.place("corner", inner, shape="convex", angle_deg=90.0,
                         turn="left_90" if turn_left else "right_90")
            cc = t.place("corner", outer, shape="concave", angle_deg=90.0)
            t.edge(prev, cv, "wall_follow")
            t.edge(cv, cc, "crossing")
            prev = cv
    end = t.place("dead_end", (pts[-1][0] + dirv(pts[-2], pts[-1])[0] * hw,
                               pts[-1][1] + dirv(pts[-2], pts[-1])[1] * hw), note="дальний торец")
    t.edge(prev, end, "wall_follow")
    wld["truth"] = t
    return wld


_FLOOR_YAW = """    <model name="floor">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} 0 0 0 {yaw:.5f}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} 0.05</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} 0.05</size></box></geometry>
          <material><ambient>0.82 0.80 0.72 1</ambient><diffuse>0.82 0.80 0.72 1</diffuse></material></visual>
      </link>
    </model>
"""


_FLOOR_STEP = """    <model name="floor_step">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.5f}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>0.62 0.66 0.74 1</ambient><diffuse>0.62 0.66 0.74 1</diffuse></material></visual>
      </link>
    </model>
"""


def _xf(pt, th: float, dx: float, dy: float) -> tuple[float, float]:
    c, s_ = math.cos(th), math.sin(th)
    return (round(pt[0] * c - pt[1] * s_ + dx, 4), round(pt[0] * s_ + pt[1] * c + dy, 4))


def _wrap(a: float) -> float:
    return round((a + math.pi) % (2 * math.pi) - math.pi, 4)


def _seg_len(sg) -> float:
    return math.hypot(sg["p2"][0] - sg["p1"][0], sg["p2"][1] - sg["p1"][1])


def _base(world: dict) -> list[dict]:
    """Ведомая линия стены БЕЗ рельефа, по ходу движения. Для миров без рельефа это те же
    словари, что и первые поверхности (цепочка follow.chain)."""
    if "base" not in world:
        surf = world["surfaces"]
        n = world["poly_n"] or sum(1 for o in surf if o["type"] == "segment")
        world["base"] = surf[:n]
        world["n_chain"] = n
        world["loop"] = bool(world["poly_n"])
        world["relief"] = []
    elif not world["relief"]:
        world["base"] = world["surfaces"][:world["n_chain"]]       # те же объекты, не копии
    return world["base"]


def _follow(world: dict) -> dict:
    """Задача «вести стену»: цепочка поверхностей ПО ХОДУ движения, сторона стены, длина,
    старт и финиш по пути. Индексы — в списки segments/circles файла geometry."""
    surf, a = world["surfaces"], world["arena"]
    sx, sy = a["spawn"][0], a["spawn"][1]
    seg_idx = [i for i, o in enumerate(surf) if o["type"] == "segment"]
    circ_idx = [i for i, o in enumerate(surf) if o["type"] == "circle"]
    if not seg_idx and circ_idx and surf[circ_idx[0]].get("inside"):
        c = surf[circ_idx[0]]
        yaw = a["spawn"][2]
        rx, ry = sx - c["center"][0], sy - c["center"][1]
        ccw = (rx * math.sin(yaw) - ry * math.cos(yaw)) > 0          # нос по касательной CCW?
        length = 2 * math.pi * c["radius"]
        return {"kind": "circle", "circle": 0, "direction": "ccw" if ccw else "cw",
                "side": "right" if ccw else "left", "length_m": round(length, 3),
                "start_s": 0.0, "finish_s": round(length, 3), "loop": True,
                "spawn_dist_m": round(abs(c["radius"] - math.hypot(rx, ry)), 3),
                "spawn_yaw": round(yaw, 4)}
    segs = list(_base(world))                    # ведомая линия без рельефа
    n = len(segs)
    chain = list(range(n))                       # номера в segments (без рельефа они идут первыми)
    loop = bool(world["loop"])

    def proj(sg):
        ax, ay, bx, by = *sg["p1"], *sg["p2"]
        L2 = (bx - ax) ** 2 + (by - ay) ** 2
        t = max(0.0, min(1.0, ((sx - ax) * (bx - ax) + (sy - ay) * (by - ay)) / L2))
        return math.hypot(sx - ax - t * (bx - ax), sy - ay - t * (by - ay)), t
    if loop:                                     # старт — ближайшая к спавну грань контура
        dists = [proj(sg)[0] for sg in segs]     # равноудалённые грани (спавн на оси коридора):
        k0 = next(i for i in range(n) if dists[i] <= min(dists) + 0.02)   # меньший номер, устойчиво
        chain, segs = chain[k0:] + chain[:k0], segs[k0:] + segs[:k0]
        d0, t0 = min(dists), proj(segs[0])[1]
        start_s = t0 * _seg_len(segs[0])
    else:                                        # открытая стена: старт — проекция на всю цепочку
        best, acc, start_s, d0 = None, 0.0, 0.0, float("inf")
        for sg in segs:
            d, t = proj(sg)
            if best is None or d < best:
                best, start_s, d0 = d, acc + t * _seg_len(sg), d
            acc += _seg_len(sg)
    length = sum(_seg_len(sg) for sg in segs)
    f = segs[0] if loop else min(segs, key=lambda sg: proj(sg)[0])
    tx, ty = f["p2"][0] - f["p1"][0], f["p2"][1] - f["p1"][1]
    cross = tx * (sy - f["p1"][1]) - ty * (sx - f["p1"][0])          # >0: дрон слева от хода
    return {"kind": "segments", "chain": None if world["relief"] else chain,
            "base_segments": [[*sg["p1"], *sg["p2"]] for sg in segs],
            "side": "right" if cross > 0 else "left",                 # с какой стороны СТЕНА
            "length_m": round(length, 3), "start_s": round(start_s, 3),
            "finish_s": round(start_s + length if loop else length - FINISH_BACKOFF, 3),
            "loop": loop, "spawn_dist_m": round(d0, 3),
            "spawn_yaw": round(math.atan2(ty, tx), 4)}


def _point_on_chain(segs: list[dict], s_at: float):
    """Точка на цепочке на пути s_at и единичная касательная в ней."""
    acc = 0.0
    for sg in segs:
        L = _seg_len(sg)
        if s_at <= acc + L or sg is segs[-1]:
            t = max(0.0, min(1.0, (s_at - acc) / L))
            tx, ty = (sg["p2"][0] - sg["p1"][0]) / L, (sg["p2"][1] - sg["p1"][1]) / L
            return (sg["p1"][0] + t * L * tx, sg["p1"][1] + t * L * ty), (tx, ty)
        acc += L
    raise ValueError("пустая цепочка")


def _reverse_follow(world: dict) -> None:
    """Сменить сторону ведомой стены = пройти ту же стену В ОБРАТНУЮ сторону (канонический кадр).

    Открытая стена: спавн переносится к другому концу (тот же отступ и то же расстояние от
    конца), нос разворачивается. Помещение: обход контура в другую сторону, спавн на месте.
    Круг: нос разворачивается на месте."""
    a, surf = world["arena"], world["surfaces"]
    f = _follow(world)
    if f["kind"] == "circle":
        a["spawn"][2] = _wrap(a["spawn"][2] + math.pi)
        return
    segs = list(_base(world))
    n = len(segs)
    if not f["loop"]:
        sx, sy = a["spawn"][0], a["spawn"][1]
        (px, py), (tx, ty) = _point_on_chain(segs, f["length_m"] - f["start_s"])
        sgn = 1.0 if f["side"] == "right" else -1.0        # дрон слева от хода при side=right
        nx, ny = -ty * sgn, tx * sgn                       # нормаль от стены к дрону
        if a["finish"]["type"] == "point":                 # цель — прежнее место спавна
            a["finish"]["x"], a["finish"]["y"] = round(sx, 3), round(sy, 3)
        a["spawn"] = [round(px + nx * f["spawn_dist_m"], 3), round(py + ny * f["spawn_dist_m"], 3),
                      _wrap(math.atan2(-ty, -tx))]
    for sg in segs:
        sg["p1"], sg["p2"] = sg["p2"], sg["p1"]
    world["base"] = segs[::-1]
    if not world["relief"]:                      # без рельефа цепочка = первые поверхности
        surf[:n] = world["base"]
        a["followable"] = a["obstacles"] = surf
    else:
        a["followable"] = world["base"]
    world["reversed"] = True


def _nearest_on_chain(world: dict, pt):
    """Ближайшая точка ведомой цепочки к pt: (точка, расстояние)."""
    best = None
    for sg in _base(world):
        ax, ay, bx, by = *sg["p1"], *sg["p2"]
        t = max(0.0, min(1.0, ((pt[0] - ax) * (bx - ax) + (pt[1] - ay) * (by - ay)) /
                         ((bx - ax) ** 2 + (by - ay) ** 2)))
        q = (ax + t * (bx - ax), ay + t * (by - ay))
        d = math.hypot(pt[0] - q[0], pt[1] - q[1])
        if best is None or d < best[1]:
            best = (q, d)
    return best


def _apply_spawn_params(world: dict, spec: dict) -> None:
    """spawn_at: corner и spawn_dist (канонический кадр, до поворота мира)."""
    p, a = spec["params"], world["arena"]
    d = p.get("spawn_dist")
    if p.get("spawn_at") == "corner":
        dist = float(d) if d is not None else 0.8
        cand = world.get("corner_spawns") or []
        if not cand:
            raise ValueError("spawn_at: corner — у мира нет подходящих углов")
        rng = np.random.default_rng([0 if spec["seed"] is None else int(spec["seed"]), 5])
        order = list(rng.permutation(len(cand)))
        for i in order:
            v, (bx, by), scale = cand[i]             # вершина, единичная биссектриса внутрь
            pt = (round(v[0] + bx * dist * scale, 3), round(v[1] + by * dist * scale, 3))
            clear = min((abs(math.hypot(pt[0] - c[0], pt[1] - c[1]) - c[2]) for c in world["columns"]),
                        default=9.9)
            if clear >= SPAWN_CLEAR:
                a["spawn"] = [pt[0], pt[1], a["spawn"][2]]
                a["spawn_note"] = (f"у вершины угла, {dist} м от обеих стен")
                world["spawn_corner"] = {"vertex": [round(v[0], 4), round(v[1], 4)], "dist": dist}
                return
        raise ValueError("spawn_at: corner — все углы заняты колоннами")
    if d is not None and world["surfaces"] and world["surfaces"][0]["type"] == "segment":
        _base(world)
        d = float(d)
        x, y = a["spawn"][0], a["spawn"][1]
        for _ in range(12):
            # грани ближе d отталкивают (у угла их две), затем ближайшая подтягивает до d
            moved = False
            for sg in world["base"]:
                ax, ay, bx, by = *sg["p1"], *sg["p2"]
                t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) /
                                 ((bx - ax) ** 2 + (by - ay) ** 2)))
                qx, qy = ax + t * (bx - ax), ay + t * (by - ay)
                cur = math.hypot(x - qx, y - qy)
                if 1e-6 < cur < d - 0.002:
                    x, y = qx + (x - qx) * d / cur, qy + (y - qy) * d / cur
                    moved = True
            q, cur = _nearest_on_chain(world, (x, y))
            if cur > d + 0.002:
                x, y = q[0] + (x - q[0]) * d / cur, q[1] + (y - q[1]) * d / cur
                moved = True
            if not moved:
                break
        a["spawn"] = [round(x, 3), round(y, 3), a["spawn"][2]]
        a["spawn_note"] = f"зазор центра от ведомой стены {d} м (spawn_dist)"


def _wall_ends(world: dict) -> None:
    """Открытая стена: места wall_end на концах цепочки и связи wall_follow вдоль неё
    (конец — углы по порядку — конец) с length_m по прямой и path_m вдоль стены."""
    surf = world["surfaces"]
    if world["closed"] or not surf or surf[0]["type"] != "segment":
        return
    t = world["truth"]
    segs = list(_base(world))
    acc, cum = 0.0, []
    for sg in segs:
        cum.append(acc)
        acc += _seg_len(sg)

    def arc(xy) -> float:
        best = None
        for sg, c0 in zip(segs, cum):
            ax, ay, bx, by = *sg["p1"], *sg["p2"]
            L2 = (bx - ax) ** 2 + (by - ay) ** 2
            u = max(0.0, min(1.0, ((xy[0] - ax) * (bx - ax) + (xy[1] - ay) * (by - ay)) / L2))
            d = math.hypot(xy[0] - ax - u * (bx - ax), xy[1] - ay - u * (by - ay))
            if best is None or d < best[0]:
                best = (d, c0 + u * math.sqrt(L2))
        return best[1]
    corners = [i for i, pl in enumerate(t.places) if pl["type"] == "corner"]
    t.edges = [e for e in t.edges if not (e["kind"] == "wall_follow" and e["a"] in corners
                                          and e["b"] in corners)]
    e0 = t.place("wall_end", segs[0]["p1"])
    e1 = t.place("wall_end", segs[-1]["p2"])
    seq = [(0.0, e0)] + sorted((arc((t.places[i]["x"], t.places[i]["y"])), i) for i in corners) \
        + [(acc, e1)]
    for (sa, ia), (sb, ib) in zip(seq, seq[1:]):
        t.edge(ia, ib, "wall_follow")
        t.edges[-1]["path_m"] = round(sb - sa, 3)


_LID = """    <model name="lid">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} 0.05</size></box></geometry></collision>
        <visual name="v"><transparency>0.75</transparency>
          <geometry><box><size>{sx:.4f} {sy:.4f} 0.05</size></box></geometry>
          <material><ambient>0.7 0.85 1 0.25</ambient><diffuse>0.7 0.85 1 0.25</diffuse></material></visual>
      </link>
    </model>
"""


def _finalize(world: dict, spec: dict) -> dict:
    """Сторона ведомой стены, поворот/сдвиг мира (world_yaw, world_dx, world_dy), блок follow,
    итоговый SDF."""
    p = spec["params"]
    th, dx, dy = float(p["world_yaw"]), float(p["world_dx"]), float(p["world_dy"])
    identity = th == 0.0 and dx == 0.0 and dy == 0.0
    a = world["arena"]
    world["reversed"] = False
    world.setdefault("truth", _Truth())
    _wall_ends(world)                                # до разворота хода: граф от стороны не зависит
    if p.get("follow_side") and _follow(world)["side"] != p["follow_side"]:
        _reverse_follow(world)
    _apply_spawn_params(world, spec)
    step = None
    if float(p.get("floor_step") or 0.0) > 0:      # ступень пола: плита от кромки до края пола по +x
        fx, fy, fsx, fsy = world["floor"]
        x1 = fx + fsx / 2
        x0 = float(p["floor_step_x"]) if p.get("floor_step_x") is not None else fx + fsx / 4
        if not fx - fsx / 2 < x0 < x1:
            raise ValueError(f"floor_step_x={x0}: кромка вне пола ({fx - fsx / 2:.2f}…{x1:.2f})")
        if a["spawn"][0] > x0 - FLOOR_STEP_SPAWN:
            raise ValueError(f"floor_step: спавн x={a['spawn'][0]:.2f} — нужен на нижнем уровне, не ближе "
                             f"{FLOOR_STEP_SPAWN} м к кромке x={x0:.2f}")
        p["floor_step_x"] = round(x0, 4)
        step = {"c": ((x0 + x1) / 2, fy), "sx": x1 - x0, "sy": fsy, "h": float(p["floor_step"])}
    t = world.setdefault("truth", _Truth())
    canon_spawn = tuple(a["spawn"][:2])
    if not any(pl["type"] == "start" for pl in t.places):
        _attach_start(t, canon_spawn)
    for pl in t.places:
        pl["x"], pl["y"] = _xf((pl["x"], pl["y"]), th, dx, dy)
    if not identity:
        for o in world["surfaces"]:
            if o["type"] == "segment":
                o["p1"], o["p2"] = list(_xf(o["p1"], th, dx, dy)), list(_xf(o["p2"], th, dx, dy))
            else:
                o["center"] = list(_xf(o["center"], th, dx, dy))
        if world.get("relief"):                   # ведомая линия — отдельные словари
            for o in world["base"]:
                o["p1"], o["p2"] = list(_xf(o["p1"], th, dx, dy)), list(_xf(o["p2"], th, dx, dy))
            a["followable"], a["obstacles"] = world["base"], world["surfaces"]
        else:
            a["followable"] = a["obstacles"] = world["surfaces"]
        sx, sy = _xf(a["spawn"][:2], th, dx, dy)
        a["spawn"] = [sx, sy, _wrap(a["spawn"][2] + th)]
        if a["finish"]["type"] == "point":
            a["finish"]["x"], a["finish"]["y"] = _xf((a["finish"]["x"], a["finish"]["y"]), th, dx, dy)
        if world.get("spawn_corner"):
            world["spawn_corner"]["vertex"] = list(_xf(world["spawn_corner"]["vertex"], th, dx, dy))
        if world.get("shape"):                    # точки старта комнаты едут вместе с миром
            world["shape"] = dict(world["shape"])
            world["shape"]["starts"] = [
                {**s, **dict(zip(("x", "y"), (round(v, 4) for v in _xf((s["x"], s["y"]), th, dx, dy))))}
                for s in world["shape"]["starts"]]
        world["boxes"] = [(*_xf((cx, cy), th, dx, dy), ln, yaw + th, col)
                          for cx, cy, ln, yaw, col in world["boxes"]]
        world["solids"] = [(*_xf((cx, cy), th, dx, dy), lx, ly, yaw + th, col)
                           for cx, cy, lx, ly, yaw, col in world.get("solids", [])]
        world["columns"] = [(*_xf((cx, cy), th, dx, dy), r) for cx, cy, r in world["columns"]]
        fx, fy, fsx, fsy = world["floor"]
        world["floor"] = (*_xf((fx, fy), th, dx, dy), fsx, fsy)
        pts = [q for o in world["surfaces"] if o["type"] == "segment" for q in (o["p1"], o["p2"])]
        pts += [(c[0] + sgn * c[2], c[1] + sgn2 * c[2]) for c in world["columns"]
                for sgn in (-1, 1) for sgn2 in (-1, 1)]
        pts += [(o["center"][0] + sgn * o["radius"], o["center"][1] + sgn2 * o["radius"])
                for o in world["surfaces"] if o["type"] == "circle" for sgn in (-1, 1)
                for sgn2 in (-1, 1)]
        pts.append(tuple(a["spawn"][:2]))
        b = _bounds(pts, margin=1.5)
        grid, nx, ny = _raster([bx[:4] for bx in world["boxes"]], world["columns"], b)
        world["occ"] = dict(occupancy=grid, resolution=RES, origin=[b[0], b[1]], shape=[ny, nx],
                            cy="south_iy0")
    fl = _follow(world)
    world["follow"] = fl
    legacy_kind = world["sdf"] is not None
    if not legacy_kind:                           # новые виды: нос вдоль ведомой стены
        a["spawn"][2] = fl["spawn_yaw"]
    if (not identity or world["reversed"]) and a["finish"]["type"] in ("line_y",):
        a["finish"] = {"type": "follow_s", "s": fl["finish_s"],
                       "desc": "прошёл длину стены (путь вдоль цепочки follow)"}
    if legacy_kind and identity and not world["reversed"]:
        if step:
            raise ValueError("floor_step: у канонических арен V5 SDF не пересобирается — задай поворот или другой вид")
        return world                              # канон V5: SDF из формул V5, бит-в-бит
    name = world["name"]
    sdf = legacy._HEADER.format(name=name)
    fx, fy, fsx, fsy = world["floor"]
    sdf += _FLOOR_YAW.format(cx=fx, cy=fy, sx=round(fsx, 4), sy=round(fsy, 4), yaw=th)
    if step:
        cx, cy = _xf(step["c"], th, dx, dy)
        hx, hy, c, s_ = step["sx"] / 2, step["sy"] / 2, math.cos(th), math.sin(th)
        world["floor_step"] = {
            "height_m": step["h"], "base_z_m": FLOOR_TOP, "top_z_m": round(FLOOR_TOP + step["h"], 4),
            "polygon": [[round(cx + ux * hx * c - uy * hy * s_, 4), round(cy + ux * hx * s_ + uy * hy * c, 4)]
                        for ux, uy in ((-1, -1), (1, -1), (1, 1), (-1, 1))],
            # кромка — первая и последняя вершины polygon (сторона, обращённая к нижнему уровню)
            "edge": [[round(cx - hx * c - uy * hy * s_, 4), round(cy - hx * s_ + uy * hy * c, 4)] for uy in (-1, 1)]}
        sdf += _FLOOR_STEP.format(cx=cx, cy=cy, cz=FLOOR_TOP + step["h"] / 2, yaw=th,
                                  sx=round(step["sx"], 4), sy=round(step["sy"], 4), sz=step["h"])
    if world.get("tube3d"):
        t = world["tube3d"]
        if not identity:
            t["center"] = list(_xf(t["center"], th, dx, dy))
            ax, ay = t["axis_per_m"]
            t["axis_per_m"] = [round(ax * math.cos(th) - ay * math.sin(th), 6),
                               round(ax * math.sin(th) + ay * math.cos(th), 6)]
        sdf += _tilted_walls(world, th)
    for i, (cx, cy, ln, yaw, col) in enumerate([] if world.get("tube3d") else world["boxes"]):
        h = world.get("wall_height")
        sdf += (legacy._wall_box(f"wall_{i:03d}", cx, cy, ln, yaw, col) if h is None else
                legacy._WALL.format(name=f"wall_{i:03d}", cx=cx, cy=cy, cz=h / 2, yaw=yaw, lx=ln, ly=WALL_T,
                                    lz=h, r=col[0], g=col[1], b=col[2]))
    for i, (cx, cy, lx, ly, yaw, col) in enumerate(world.get("solids", [])):
        h = world["wall_height"]
        sdf += legacy._WALL.format(name=f"wall_{900 + i}", cx=cx, cy=cy, cz=h / 2, yaw=yaw, lx=lx, ly=ly, lz=h,
                                    r=col[0], g=col[1], b=col[2])
    for i, (cx, cy, r) in enumerate(world["columns"]):
        sdf += _COLUMN.format(name=f"column_{i:02d}", cx=cx, cy=cy, cz=WALL_H / 2, r=r, h=WALL_H)
    if world.get("lid"):                          # прозрачная крышка на верхней кромке стен
        b = world["occ"]["origin"]
        ny, nx = world["occ"]["shape"]
        top = world.get("tube3d", {}).get("axis_per_m", (0.0, 0.0))     # крышка — над верхним сечением
        sdf += _LID.format(cx=b[0] + nx * RES / 2 + top[0] * world["wall_height"],
                           cy=b[1] + ny * RES / 2 + top[1] * world["wall_height"], cz=world["wall_height"] + 0.025,
                           sx=nx * RES, sy=ny * RES)
    sdf += legacy._FOOTER.format(sx=a["spawn"][0], sy=a["spawn"][1], syaw=a["spawn"][2])
    world["sdf"] = sdf
    return world


def tube_polygon(section: str, size: float, groove_w: float = 0.2, seed: int = 0, bend: float = 0.25) -> list:
    """Сечение трубы — замкнутый многоугольник вокруг (0, 0), обход против часовой стрелки."""
    r = size / 2.0

    def regular(n: int, turn: float) -> list:
        out_r = r / math.cos(math.pi / n)
        return [(out_r * math.cos(turn + 2 * math.pi * i / n), out_r * math.sin(turn + 2 * math.pi * i / n))
                for i in range(n)]

    def tangential(normals: list, dist: list) -> list:
        """Многоугольник по касательным прямым: нормали по возрастанию угла, расстояния ≥ r."""
        out = []
        for i, (a, d) in enumerate(zip(normals, dist)):
            b, e = normals[(i + 1) % len(normals)], dist[(i + 1) % len(normals)]
            det = math.sin(b - a)
            out.append(((d * math.sin(b) - e * math.sin(a)) / det, (e * math.cos(a) - d * math.cos(b)) / det))
        return out

    def half_circle(mid: float) -> list:                     # полукруг наружу на стороне с направлением mid
        u, v = (math.cos(mid), math.sin(mid)), (-math.sin(mid), math.cos(mid))
        n = ROUND_N // 2
        return [(r * u[0] + r * (math.cos(a) * u[0] + math.sin(a) * v[0]),
                 r * u[1] + r * (math.cos(a) * u[1] + math.sin(a) * v[1]))
                for a in (-math.pi / 2 + math.pi * i / n for i in range(n + 1))]

    if section == "square":
        poly = regular(4, math.pi / 4)
    elif section == "square_one_round":
        poly = half_circle(0.0) + [(-r, r), (-r, -r)]
    elif section == "square_two_round":
        poly = half_circle(0.0) + half_circle(math.pi)
    elif section == "square_bent":                           # середина каждой стены вдавлена внутрь на bend
        k = r - bend
        poly = [(r, -r), (k, 0.0), (r, r), (0.0, k), (-r, r), (-k, 0.0), (-r, -r), (0.0, -k)]
    elif section == "rect":
        poly = [(-0.8 * size, -r), (0.8 * size, -r), (0.8 * size, r), (-0.8 * size, r)]
    elif section == "trapezoid":
        poly = [(-0.8 * size, -r), (0.8 * size, -r), (0.5 * size, r), (-0.5 * size, r)]
    elif section == "rhombus":                               # острый угол 60°, вписанный диаметр = size
        a, b = r / math.sin(math.radians(30)), r / math.cos(math.radians(30))
        poly = [(a, 0.0), (0.0, b), (-a, 0.0), (0.0, -b)]
    elif section == "pentagon":
        poly = regular(5, math.pi / 2)
    elif section == "pentagon_irregular":                    # стороны разные, круг диаметра size внутри
        rng = np.random.default_rng([int(seed), 11])
        normals = [-math.pi / 2 + 2 * math.pi * i / 5 + float(rng.uniform(-0.25, 0.25)) for i in range(5)]
        poly = tangential(normals, [r * float(rng.uniform(1.0, 1.3)) for _ in range(5)])
    else:                                                    # круг: без выреза, с желобами, с наростом
        cuts = {"round": [], "groove": [(0.0, GROOVE_DEPTH, groove_w)],
                "two_grooves": [(0.0, GROOVE_DEPTH, groove_w), (math.pi, GROOVE_DEPTH, groove_w)],
                "ledge": [(math.pi / 2, -LEDGE_OUT, groove_w)],
                "two_ledges": [(math.pi / 2, -LEDGE_OUT, groove_w), (-math.pi / 2, -LEDGE_OUT, groove_w)]}[section]
        pts = []                                             # (угол, точка)
        half = []
        for phi, depth, width in cuts:
            al = math.asin(width / 2 / r)
            u = (math.cos(phi), math.sin(phi))
            mouth = [(r * math.cos(phi + s * al), r * math.sin(phi + s * al)) for s in (-1, 1)]
            far = [(m[0] + depth * u[0], m[1] + depth * u[1]) for m in mouth]
            for k, q in enumerate((mouth[0], far[0], far[1], mouth[1])):
                pts.append((((phi - al) % (2 * math.pi)) + 1e-6 * k, q))
            half.append((phi % (2 * math.pi), al))
        for i in range(ROUND_N):
            t = 2 * math.pi * (i + 0.5) / ROUND_N
            if all(abs((t - phi + math.pi) % (2 * math.pi) - math.pi) > al + 0.081 / r for phi, al in half):     # хорда у выреза не короче полутолщины стены
                pts.append((t, (r * math.cos(t), r * math.sin(t))))
        poly = [q for _, q in sorted(pts, key=lambda p: p[0])]
    return [(round(x, 4), round(y, 4)) for x, y in poly]


def _solid_ledges(wld: dict, poly: list, size: float, width: float, color: tuple) -> None:
    """Нарост в Gazebo — сплошной брусок ширины width, а не три стенки толщиной WALL_T: у нароста уже
    толщины стены боковые стенки торчали бы друг сквозь друга. Грани нароста из boxes убираются."""
    r = size / 2.0
    inner = [any(math.hypot(*q) < r - 0.02 for q in (a, b)) for a, b, _ in _polygon_faces(poly)]
    wld["boxes"] = [bx for bx, led in zip(wld["boxes"], inner) if not led]
    tips = sorted({(0.0, 1.0 if q[1] > 0 else -1.0) for q in poly if math.hypot(*q) < r - 0.02})
    r_mouth = math.sqrt(r * r - (width / 2) ** 2)
    far = r + WALL_HALF                                      # уходит в тело стены
    wld["solids"] = [(0.0, uy * (r_mouth - LEDGE_OUT + far) / 2, far - (r_mouth - LEDGE_OUT), width,
                      uy * math.pi / 2, color) for _, uy in tips]


def _tilted_walls(world: dict, th: float) -> str:
    """Стенки наклонной / сужающейся трубы: по одной наклонной коробке на грань. Сечение выпуклое, поэтому
    выступ коробки за ребро грани остаётся снаружи трубы."""
    t, h = world["tube3d"], world["wall_height"]
    c = np.array(t["center"])
    axis = np.array(t["axis_per_m"])
    segs = [o for o in world["surfaces"] if o["type"] == "segment"]
    out = ""
    for i, (o, box) in enumerate(zip(segs, world["boxes"])):
        a, b = np.array(o["p1"], float), np.array(o["p2"], float)
        mid = (a + b) / 2
        top = c + axis * h + t["taper_top"] * (mid - c)
        u = np.array([*(top - mid), h])
        ex = np.array([*(b - a), 0.0]) / np.linalg.norm(b - a)
        along = float(u @ ex)
        ez = u - along * ex
        length = float(np.linalg.norm(ez))
        ez /= length
        ey = np.cross(ez, ex)
        if ey[:2] @ (mid - c) < 0:                              # ex → обратно, чтобы ey смотрел наружу
            ex, ey = -ex, -ey
        centre = np.array([*mid, 0.0]) + u / 2 + ey * WALL_HALF
        rpy = (math.atan2(ey[2], ez[2]), -math.asin(max(-1.0, min(1.0, ex[2]))), math.atan2(ex[1], ex[0]))
        col = box[4]
        block = legacy._WALL.format(name=f"wall_{i:03d}", cx=centre[0], cy=centre[1], cz=centre[2], yaw=0.0,
                                    lx=np.linalg.norm(b - a) + 2 * abs(along) + WALL_T, ly=WALL_T, lz=length,
                                    r=col[0], g=col[1], b=col[2])
        pose = f"<pose>{centre[0]:.4f} {centre[1]:.4f} {centre[2]:.4f} "
        start = block.index(pose)
        end = block.index("</pose>", start)
        out += block[:start] + pose + f"{rpy[0]:.5f} {rpy[1]:.5f} {rpy[2]:.5f}" + block[end:]
    return out


def _margin(doc: dict) -> float:
    """Зазор на старте сверх опасного радиуса дрона, м."""
    p = np.array(doc["spawn"][:2])
    s = np.array(doc["segments"], float)
    a, ab = s[:, :2], s[:, 2:] - s[:, :2]
    t = np.clip(((p - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(p - a - t[:, None] * ab, axis=1).min()) - DRONE_R


def build_tube(spec: dict) -> dict:
    """Вертикальная труба постоянного сечения (TASK-218): замкнутый контур, стены высотой height.
    Старт — на оси; у нароста сдвинут от него, чтобы зазор центра был не меньше SPAWN_CLEAR."""
    p = spec["params"]
    size = float(p["size"])
    poly = tube_polygon(p["section"], size, float(p["groove_w"]), 0 if spec["seed"] is None else spec["seed"],
                        float(p["bend"]))
    tip = math.sqrt((size / 2) ** 2 - (float(p["groove_w"]) / 2) ** 2) - LEDGE_OUT     # от оси до конца нароста
    room = max(0.0, (size / 2 - tip) / 2)                    # середина просвета напротив нароста
    shift = min(room, max(0.0, SPAWN_CLEAR + 0.01 - tip)) if p["section"] == "ledge" else 0.0
    spawn = (0.0, round(-shift, 3))
    wld = _assemble(spec, stage="tube", faces=_polygon_faces(poly), bounds=_bounds(poly), inside_pt=spawn,
                    closed=True, spawn=spawn, goal=(0.0, round(-shift + 0.1, 3)), poly_n=len(poly),
                    trim_reentrant=True, note=f"worldgen tube {p['section']}: поперечник {size} м, "
                                              f"высота {p['height']} м; geometry = видимые ПОВЕРХНОСТИ")
    wld["wall_height"] = float(p["height"])
    wld["lid"] = True
    tilt, taper = float(p["tilt_deg"]), float(p["taper_top"])
    if tilt or taper != 1.0:                      # сечение как функция высоты (ось наклонена в сторону +x)
        wld["tube3d"] = {"center": [0.0, 0.0], "axis_per_m": [round(math.tan(math.radians(tilt)), 6), 0.0],
                         "taper_top": taper}
    if p["section"] in ("ledge", "two_ledges"):
        _solid_ledges(wld, poly, size, float(p["groove_w"]), (0.9, 0.55, 0.15))
    if p["section"] in ("groove", "two_grooves"):            # стенки желоба подкрашены
        tint = (0.2, 0.45, 0.85)
        for i, (a, b, _) in enumerate(_polygon_faces(poly)):
            off = max(abs(math.hypot(*q) - size / 2) for q in (a, b))
            if off > 0.02:
                wld["boxes"][i] = (*wld["boxes"][i][:4], tint)
    return wld


BUILDERS = {"straight": build_straight, "circle": build_circle, "sine": build_sine,
            "zigzag": build_zigzag, "serrated": build_serrated, "corner": build_corner,
            "corridor": build_corridor, "room": build_room, "hall": build_hall,
            "shape": build_shape, "tube": build_tube}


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
    doc = {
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
        "wall_height": world.get("wall_height", WALL_H),
        "follow": {k: v for k, v in world["follow"].items() if k != "spawn_yaw"},
        "relief": ({"depth_m": float(spec["params"]["relief_depth"]),
                    "width_m": float(spec["params"]["relief_width"]),
                    "step_m": float(spec["params"]["relief_step"]),
                    "elements": [{"kind": e["kind"], "depth_m": e["depth"],
                                  "segments": list(range(e["first"], e["first"] + e["count"]))}
                                 for e in world.get("relief", [])]}
                   if float(spec["params"]["relief_depth"]) > 0 else None),
        "spawn_corner": world.get("spawn_corner"),
        # ступень пола: уровни по z мира и контур плиты (ключа нет — пол плоский, верх на z = 0.025)
        **({"floor_step": world["floor_step"]} if world.get("floor_step") else {}),
        # комнаты kind=shape: семейство, габарит и точки старта (отбор — room_shapes.pick_starts)
        **({"shape": {k: world["shape"][k] for k in ("family", "size_m", "extent_m", "area_m2", "shape",
                                                      "train", "vertical_only", "symmetry_deg")},
            "starts": world["shape"]["starts"],
            "starts_rule": {"clearance_m": room_shapes.START_CLEAR, "min_beams": room_shapes.MIN_BEAMS,
                            "of_beams": room_shapes.N_BEAMS, "beam_clip_m": room_shapes.BEAM_CLIP,
                            "fix_yaw_deg": room_shapes.FIX_YAW_DEG, "fix_pos_m": room_shapes.FIX_POS_M,
                            "fix_frames": room_shapes.FIX_FRAMES,
                            "note": "отступ центра дрона от стен; на ЛЮБОМ курсе не меньше min_beams "
                                    "лучей достают до стен ближе beam_clip (от центра дрона); граница "
                                    "Крамера — Рао за fix_frames кадров на любом курсе: σ курса ≤ "
                                    "fix_yaw_deg, σ положения ≤ fix_pos_m (в комнатах vertical_only "
                                    "третье условие не применяется, числа в точках — справочно)"}}
           if world.get("shape") else {}),
        "world_pose": {"yaw": spec["params"]["world_yaw"], "dx": spec["params"]["world_dx"],
                       "dy": spec["params"]["world_dy"]},
        "conventions": {
            "units": "метры, радианы",
            "frame": "мир Gazebo (ENU): x, y в плоскости пола, z вверх",
            "yaw": "0 — вдоль +x, положительное — против часовой стрелки (от +x к +y)",
            "spawn": "[x, y, yaw] — центр дрона и курс носа",
            "segments": "[x1, y1, x2, y2] — ПОВЕРХНОСТЬ, которую видит дальномер",
            "circles": "center, radius; inside=true — дрон внутри окружности, false — колонна",
            "finish_types": {
                "point": "x, y, radius — долететь до точки (слой карты, не пилот)",
                "line_y": "y — пересечь линию (только канон V5 без поворота мира)",
                "loop_angle": "budget_rad — обойти окружность",
                "follow_s": "s — пройти путь s вдоль цепочки follow",
            },
            "follow_side": "параметр мира: left|right — с какой стороны вести стену; по seed "
                           "пополам. Смена стороны = та же стена в обратную сторону",
            "relief": "elements[].segments — номера в segments, образующие выступ (protrusion, к "
                      "дрону) или нишу (niche, от дрона): две перемычки и дно. Лучи и столкновения "
                      "считаются по ВСЕМ segments; отступ и продвижение — от follow.base_segments",
            "follow": "base_segments — ведомая линия стены БЕЗ рельефа, по ходу движения "
                      "([x1,y1,x2,y2], p1→p2), есть всегда; chain = null, если у мира есть рельеф. "
                      "kind=segments: chain — номера в segments ПО ХОДУ движения (p1→p2); "
                      "kind=circle: circle — номер в circles, direction ccw|cw. side — с какой "
                      "стороны от дрона стена (left|right). start_s — проекция спавна на "
                      "цепочку, finish_s — путь до финиша; loop=true — замкнутый обход "
                      "(finish_s = start_s + периметр). spawn_dist_m ≤ "
                      f"{SPAWN_NEAR} — стена в дальности ToF со спавна",
        },
    }
    if spec["kind"] == "tube":                    # непролётные — только для картографа
        limit = float(yaml.safe_load((SIM_ROOT / "config" / "flyable.yaml").read_text())["min_margin_m"])
        doc["margin_m"] = round(_margin(doc), 3)
        doc["flyable"] = doc["margin_m"] >= limit
    t = world.get("tube3d")
    if t:                                         # сечение — функция высоты; границы — с учётом сноса оси
        doc["tube"] = {**t, "height": world["wall_height"]}
        dx, dy = (v * world["wall_height"] for v in t["axis_per_m"])
        x0, y0, x1, y1 = doc["bounds"]
        doc["bounds"] = [round(x0 + min(dx, 0), 4), round(y0 + min(dy, 0), 4),
                         round(x1 + max(dx, 0), 4), round(y1 + max(dy, 0), 4)]
    return doc


def truth_doc(world: dict, spec: dict) -> dict:
    """Истинный граф мира: места и связи. Эталон для картографа; пилоту НЕ выдаётся (R3)."""
    t = world["truth"]
    ids = [f"N{i + 1:03d}" for i in range(len(t.places))]
    places = [{"id": ids[i], **{k: (round(v, 4) if isinstance(v, float) else v)
                                for k, v in pl.items()}} for i, pl in enumerate(t.places)]
    counts: dict[str, int] = {}
    for pl in places:
        counts[pl["type"]] = counts.get(pl["type"], 0) + 1
    return {
        "format": "worldgen_truth_v1", "name": world["name"], "kind": spec["kind"],
        "seed": spec["seed"], "semantics": "cartograf/docs/SEMANTICS.md v0.2 (черновик)",
        "counts": dict(sorted(counts.items())),
        "places": places,
        "edges": [{"a": ids[e["a"]], "b": ids[e["b"]], "kind": e["kind"],
                   "length_m": e["length_m"],
                   **({"path_m": e.get("path_m", e["length_m"])} if e["kind"] == "wall_follow" else {})}
                  for e in t.edges],
        "conventions": {
            "frame": "мир Gazebo, метры — тот же кадр, что в .geometry.yaml (после поворота мира)",
            "corner.shape": "concave — внутренний угол (вершина дальше от дрона, как угол комнаты); "
                            "convex — внешний (вершина выступает к дрону, стену огибают)",
            "edge.kind": "wall_follow — вдоль стены между приметами; crossing — по прямой через "
                         "свободное место; opening — через проём (проём ↔ помещение)",
            "edge.length_m": "длина по прямой между местами",
            "edge.path_m": "только у wall_follow: путь ВДОЛЬ стены между местами (на волнистой "
                           "стене длиннее length_m); рельеф стены в путь не входит",
            "wall_end": "конец открытой стены без продолжения (SEMANTICS 0.2)",
            "not_modelled": "junction и anomaly в нынешних видах миров не возникают; рельеф "
                            "стены (выступы и ниши) в граф не входит",
        },
    }


def generate(spec_in: dict) -> tuple[dict, dict]:
    """Описание → (полное описание, мир). Чистая функция: без записи на диск."""
    spec = resolve_spec(spec_in)
    world = _finalize(BUILDERS[spec["kind"]](spec), spec)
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
    (d / f"{name}.truth.yaml").write_text(dump(truth_doc(world, spec)))
    return d


def write_shape_set(name: str, rooms: list[tuple[str, int]], out_root: Path, *,
                    size: float = room_shapes.SIZE, pitch: float = 5.0, cols: int = 4) -> Path:
    """Несколько комнат kind=shape в ОДНОМ мире, сеткой с шагом pitch (K-2 п.7, G-1): стенд
    меняет комнату переносом дрона, без перезапуска. rooms — [(family, seed)…].
    Файлы — те же, что у одного мира; в геометрии добавлен список rooms: имя, семейство, центр,
    точки старта, номера своих отрезков и окружностей. Спавн мира, follow и truth — от комнаты 0."""
    if pitch < size + 1.5:
        raise ValueError(f"pitch={pitch}: между комнатами {size} м нужен зазор не меньше 1.5 м")
    parts = []
    for i, (family, seed) in enumerate(rooms):
        dx, dy = (i % cols) * pitch, (i // cols) * pitch
        spec, world = generate({"kind": "shape", "seed": int(seed), "name": f"{name}_r{i:02d}",
                                "params": {"family": family, "size": size, "world_dx": dx, "world_dy": dy}})
        parts.append((spec, world, (dx, dy)))
    spec0, w0, _ = parts[0]
    boxes = [bx for _, w, _ in parts for bx in w["boxes"]]
    columns = [c for _, w, _ in parts for c in w["columns"]]
    half = size / 2 + 1.5
    xs = [c[0] for _, _, c in parts]
    ys = [c[1] for _, _, c in parts]
    b = _bounds([(min(xs) - half, min(ys) - half), (max(xs) + half, max(ys) + half)], margin=0.0)
    grid, nx, ny = _raster([bx[:4] for bx in boxes], columns, b)
    a0 = w0["arena"]
    sdf = legacy._HEADER.format(name=name)
    sdf += _FLOOR_YAW.format(cx=round((b[0] + b[2]) / 2, 4), cy=round((b[1] + b[3]) / 2, 4),
                             sx=round(b[2] - b[0], 4), sy=round(b[3] - b[1], 4), yaw=0.0)
    for i, (cx, cy, ln, yaw, col) in enumerate(boxes):
        sdf += legacy._wall_box(f"wall_{i:03d}", cx, cy, ln, yaw, col)
    for i, (cx, cy, r) in enumerate(columns):
        sdf += _COLUMN.format(name=f"column_{i:02d}", cx=cx, cy=cy, cz=WALL_H / 2, r=r, h=WALL_H)
    sdf += legacy._FOOTER.format(sx=a0["spawn"][0], sy=a0["spawn"][1], syaw=a0["spawn"][2])
    geom = geometry_doc(w0, spec0)
    segs, circs, room_docs = [], [], []
    for spec, w, (dx, dy) in parts:
        g = geometry_doc(w, spec)
        room_docs.append({"name": w["name"], "family": g["shape"]["family"], "seed": spec["seed"],
                          "centre": [dx, dy], "size_m": size, "train": g["shape"]["train"],
                          "vertical_only": g["shape"]["vertical_only"], "starts": g["starts"],
                          "segments": [len(segs), len(segs) + len(g["segments"])],
                          "circles": [len(circs), len(circs) + len(g["circles"])]})
        segs += g["segments"]
        circs += g["circles"]
    geom.update({"name": name, "kind": "shape_set", "seed": None, "segments": segs, "circles": circs,
                 "bounds": [b[0], b[1], b[2], b[3]], "rooms": room_docs,
                 "world_pose": {"yaw": 0.0, "dx": 0.0, "dy": 0.0}})
    geom["conventions"]["rooms"] = ("комнаты одного мира: centre — центр описанного квадрата; segments и "
                                    "circles — полуинтервалы номеров [first, last) в общих списках; "
                                    "starts — точки старта в координатах мира. spawn, finish, follow, "
                                    "shape и starts верхнего уровня — от комнаты 0")
    d = Path(out_root) / name
    d.mkdir(parents=True, exist_ok=True)
    dump = lambda obj: yaml.dump(obj, Dumper=_NoAlias, sort_keys=False, allow_unicode=True)   # noqa: E731
    arena = dict(a0, name=name, note=f"набор из {len(parts)} комнат shape, шаг {pitch} м; арена — комната 0")
    (d / f"{name}.spec.yaml").write_text(dump({"format": FORMAT, "name": name, "kind": "shape_set",
                                               "size": size, "pitch": pitch, "cols": cols,
                                               "rooms": [{"family": f, "seed": int(s)} for f, s in rooms]}))
    (d / f"{name}.sdf").write_text(sdf)
    (d / f"{name}.arena.yaml").write_text(dump(arena))
    (d / f"{name}.occupancy.npz").write_bytes(_npz_bytes(
        dict(occupancy=grid, resolution=RES, origin=[b[0], b[1]], shape=[ny, nx], cy="south_iy0")))
    (d / f"{name}.geometry.yaml").write_text(dump(geom))
    (d / f"{name}.truth.yaml").write_text(dump(truth_doc(w0, spec0)))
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


def check_sets(train_path: Path, eval_path: Path) -> list[str]:
    """Правило наборов на ЛЮБЫХ файлах: seed обучения в TRAIN_SEEDS, оценки в EVAL_SEEDS,
    общих seed и общих имён миров нет. → список нарушений (пусто = ок)."""
    tr, ev = load_set(train_path), load_set(eval_path)
    ts = {s["seed"] for s in tr if s.get("seed") is not None}
    es = {s["seed"] for s in ev if s.get("seed") is not None}
    bad = []
    if ts & es:
        bad.append(f"общие seed в train и eval: {sorted(ts & es)[:10]}")
    out_t = sorted(s for s in ts if not TRAIN_SEEDS[0] <= s < TRAIN_SEEDS[1])
    out_e = sorted(s for s in es if not EVAL_SEEDS[0] <= s < EVAL_SEEDS[1])
    if out_t:
        bad.append(f"seed обучения вне {TRAIN_SEEDS}: {out_t[:10]}")
    if out_e:
        bad.append(f"seed оценки вне {EVAL_SEEDS}: {out_e[:10]}")
    names = lambda specs: {resolve_spec(s)["name"] for s in specs}     # noqa: E731
    if names(tr) & names(ev):
        bad.append(f"один и тот же мир в обоих наборах: {sorted(names(tr) & names(ev))[:10]}")
    return bad


def write_manifest(specs: list[dict], out_root: Path, set_name: str) -> Path:
    """manifest.yaml: имя мира → вид, seed, набор, группа, каталог."""
    worlds = {}
    for s in specs:
        r = resolve_spec(s)
        worlds[r["name"]] = {"kind": r["kind"], "seed": r["seed"], "set": set_name,
                             "group": s.get("group"), "dir": r["name"]}
    path = Path(out_root) / "manifest.yaml"
    old = yaml.safe_load(path.read_text())["worlds"] if path.is_file() else {}
    old.update(worlds)
    path.write_text(yaml.dump({"format": FORMAT, "worlds": dict(sorted(old.items()))},
                              Dumper=_NoAlias, sort_keys=False, allow_unicode=True))
    return path


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--spec", help="YAML-описание мира")
    ap.add_argument("--kind", choices=KINDS)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--seeds", help="пакет: a:b → seed из [a, b)")
    ap.add_argument("--set", dest="set_file", help="файл набора (worlds/sets/*.yaml)")
    ap.add_argument("--legacy", action="store_true", help="шесть арен V5")
    ap.add_argument("--check-sets", nargs=2, metavar=("TRAIN", "EVAL"),
                    help="проверить правило диапазонов seed и непересечение двух файлов наборов")
    ap.add_argument("--shape-set", metavar="ИМЯ",
                    help="комнаты kind=shape в одном мире; семейства — --families, seed — --seed")
    ap.add_argument("--families", default="all",
                    help="для --shape-set: all | train | список через запятую (room_shapes.FAMILIES)")
    ap.add_argument("--out", default=str(SIM_ROOT / "src/drone_sim/worlds/worm"))
    a = ap.parse_args()
    if a.check_sets:
        bad = check_sets(Path(a.check_sets[0]), Path(a.check_sets[1]))
        for line in bad:
            print(f"[worldgen] ❌ {line}")
        if not bad:
            print(f"[worldgen] ✅ наборы не пересекаются; train {TRAIN_SEEDS}, eval {EVAL_SEEDS}")
        return 1 if bad else 0
    if a.shape_set:
        if a.seed is None:
            ap.error("--shape-set: нужен --seed")
        fams = {"all": room_shapes.FAMILIES,
                "train": tuple(f for f in room_shapes.FAMILIES if f not in room_shapes.NO_TRAIN)
                }.get(a.families) or tuple(a.families.split(","))
        d = write_shape_set(a.shape_set, [(f, a.seed) for f in fams], Path(a.out))
        print(f"[worldgen] {d}: комнат {len(fams)} в одном мире")
        return 0
    specs: list[dict] = []
    set_name = ""
    if a.spec:
        specs.append(yaml.safe_load(Path(a.spec).read_text()))
    if a.set_file:
        specs += load_set(Path(a.set_file))
        set_name = str(yaml.safe_load(Path(a.set_file).read_text()).get("set", Path(a.set_file).stem))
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
    m = write_manifest(specs, Path(a.out), set_name)
    print(f"[worldgen] ✅ {len(specs)} миров → {a.out} (манифест {m.name})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
