#!/usr/bin/env python3
"""room_shapes.py — замкнутые комнаты разной формы, вписанные в квадрат (K-2, TASK-167).

Концепт «пилот, якорь и комнаты» (DESKTOP-1/proposals/CONCEPT_pilot-rooms-anchor_v1.md, раздел
«Комнаты»): 16 семейств, прямоугольных нет, смысл — разные рисунки лучей. Здесь только
геометрия и выбор точек старта; файлы мира (SDF, геометрия для быстрой среды) пишет worldgen.py,
вид мира `shape`.

    shape_room(family, seed, size=3.0) → {"poly": [(x, y)…], "columns": [(cx, cy, r)…],
                                           "starts": [{tag, x, y, clearance_m, min_beams}…], …}

Контур — по ВНУТРЕННИМ граням стен, против часовой, центр описанного квадрата в (0, 0).
Числа отбора точек старта — параметры (ОЦЕНКА, не замер): отступ от стен START_CLEAR, не меньше
MIN_BEAMS лучей из N_BEAMS достают до стен ближе BEAM_CLIP на ЛЮБОМ курсе.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

FAMILIES = (
    "tri_equilateral", "tri_acute", "tri_obtuse", "rhombus", "trapezoid", "pentagon",
    "hexagon", "hexagon_irregular", "octagon", "star5", "star6", "wave_wall", "arc_wall",
    "columns", "l_shape", "circle16",
)
NO_TRAIN = ("pentagon", "star6", "circle16")     # в обучение не входят: форма, которой пилот не видел
VERTICAL_ONLY = ("octagon", "circle16")          # курс по слепку плох: только задания по вертикали
SIZE = 3.0            # сторона квадрата, в который вписана комната, м (внутренние грани)
# Числа датчика и дрона — из конфигурации стенда, не копии: поменяли датчик — отбор точек
# старта пересчитается сам (замечание ревью DESKTOP-1 2026-12-29).
_CONFIG = Path(__file__).resolve().parents[1] / "config"
_TOF = yaml.safe_load((_CONFIG / "tof_model.yaml").read_text())["tof"]
_DRONE = yaml.safe_load((_CONFIG / "drone_geometry.yaml").read_text())["geometry"]
N_BEAMS = int(_TOF["count"])                          # боковых дальномеров
RING_R = float(_DRONE["sensor_ring_r"])               # радиус установки дальномеров, м
CONE_DEG, CONE_RAYS = float(_TOF["fov_deg"]), int(_TOF["rays"])   # конус датчика и лучей в нём;
                                  # показание датчика = ближайшее в конусе, дальность — от датчика
BEAM_CLIP = 1.2       # обрезка дальности на входе пилота, м (концепт, решения 1.3 п.2)
MIN_BEAMS = 4         # столько лучей должны доставать до стен на любом курсе
START_CLEAR = 0.45    # отступ центра дрона от стен и колонн, м: радиус по винтам 0.32 + запас
FACET = 0.25          # длина грани ломаной для дуги и волны, м (задание: 0.2–0.3)
MIN_EDGE = 0.20       # короче — не стена, а щель в углу
# третье условие отбора (концепт 1.3 п.3; расчёт researchbest, gap8): граница Крамера — Рао за
# 1 с стояния (30 кадров дальномеров) на ЛЮБОМ курсе
FIX_FRAMES = int(round(float(_TOF["rate_hz"])))       # кадров за 1 с
FIX_YAW_DEG = 1.0     # σ курса не больше, градусы
FIX_POS_M = 0.02      # σ положения не больше, м
SIGMA_FRAC, SIGMA_FLOOR = float(_TOF["noise"]["sigma_frac"]), float(_TOF["noise"]["sigma_floor_m"])
# поворот комнаты на этот угол даёт тот же слепок лучей (правильные формы); None — симметрии нет
SYMMETRY_DEG = {"tri_equilateral": 120.0, "pentagon": 72.0, "hexagon": 60.0, "octagon": 45.0,
                "star5": 72.0, "star6": 60.0, "circle16": 22.5}


def _rot(pts, th):
    c, s = math.cos(th), math.sin(th)
    return [(c * x - s * y, s * x + c * y) for x, y in pts]


def _fit(pts, size):
    """Сдвиг и масштаб: описанный квадрат контура = size × size (по большей стороне), центр (0, 0)."""
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    k = size / max(max(xs) - min(xs), max(ys) - min(ys))
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    return [((x - cx) * k, (y - cy) * k) for x, y in pts]


def _area(pts) -> float:
    return sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1]
               for i in range(len(pts))) / 2.0


def _ccw(pts):
    return list(pts) if _area(pts) > 0 else list(reversed(pts))


def _regular(n, phase=0.0):
    return [(math.cos(phase + 2 * math.pi * i / n), math.sin(phase + 2 * math.pi * i / n)) for i in range(n)]


def _is_convex(pts) -> bool:
    n = len(pts)
    return all((pts[(i + 1) % n][0] - pts[i][0]) * (pts[(i + 2) % n][1] - pts[(i + 1) % n][1])
               - (pts[(i + 1) % n][1] - pts[i][1]) * (pts[(i + 2) % n][0] - pts[(i + 1) % n][0]) > 1e-9
               for i in range(n))


def _irregular(rng, n, r_lo=0.7, jitter=0.35):
    """Выпуклый неправильный n-угольник: случайные радиусы и углы; повтор, пока не выпуклый."""
    for _ in range(200):
        ang = np.sort(2 * math.pi * (np.arange(n) + rng.uniform(-jitter, jitter, n)) / n)
        rad = rng.uniform(r_lo, 1.0, n)
        pts = [(float(r * math.cos(a)), float(r * math.sin(a))) for a, r in zip(ang, rad)]
        if _is_convex(pts):
            return pts
    raise ValueError("не удалось построить выпуклый многоугольник")


def _triangle(angles_deg):
    a, b = math.radians(angles_deg[0]), math.radians(angles_deg[1])
    c = math.pi - a - b
    side_b = math.sin(b) / math.sin(c)                  # сторона AC при AB = 1
    return [(0.0, 0.0), (1.0, 0.0), (side_b * math.cos(a), side_b * math.sin(a))]


def _replace_edge(pts, i, chain):
    """Заменить ребро i (pts[i] → pts[i+1]) ломаной chain (без концов ребра)."""
    return pts[:i + 1] + list(chain) + pts[i + 1:]


def _longest_edge(pts) -> int:
    n = len(pts)
    return max(range(n), key=lambda i: math.dist(pts[i], pts[(i + 1) % n]))


def _edge_chain(a, b, offset):
    """Точки вдоль ребра a→b с шагом FACET; offset(u) — смещение ВНУТРЬ комнаты (м), u ∈ (0, 1)."""
    length = math.dist(a, b)
    n = max(4, int(round(length / FACET)))
    tx, ty = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    nx, ny = -ty, tx                                     # для контура против часовой — внутрь
    return [(a[0] + tx * length * k / n + nx * offset(k / n), a[1] + ty * length * k / n + ny * offset(k / n))
            for k in range(1, n)]


def _outline(family: str, rng, size: float):
    """Контур семейства в метрах (до окончательной подгонки) и параметры формы для описания."""
    info: dict = {}
    if family == "tri_equilateral":
        pts = _regular(3)
    elif family == "tri_acute":
        a = float(rng.uniform(50, 70)); b = float(rng.uniform(50, min(80, 130 - a)))   # третий угол 50…80°
        info["angles_deg"] = [round(a, 1), round(b, 1), round(180 - a - b, 1)]
        pts = _triangle((a, b))
    elif family == "tri_obtuse":
        big = float(rng.uniform(100, 125)); a = float(rng.uniform(25, 180 - big - 25))
        info["angles_deg"] = [round(big, 1), round(a, 1), round(180 - big - a, 1)]
        pts = _triangle((big, a))
    elif family == "rhombus":
        ang = math.radians(float(rng.uniform(55, 78))); ratio = float(rng.uniform(0.75, 1.0))
        info.update(angle_deg=round(math.degrees(ang), 1), side_ratio=round(ratio, 2))
        pts = [(0, 0), (1, 0), (1 + ratio * math.cos(ang), ratio * math.sin(ang)),
               (ratio * math.cos(ang), ratio * math.sin(ang))]
    elif family == "trapezoid":
        pts = _irregular(rng, 4, r_lo=0.72, jitter=0.25)
    elif family == "pentagon":
        pts = _regular(5)
    elif family == "hexagon":
        pts = _regular(6)
    elif family == "hexagon_irregular":
        pts = _irregular(rng, 6, r_lo=0.75, jitter=0.25)
    elif family == "octagon":
        pts = _regular(8)
    elif family in ("star5", "star6"):
        n = 5 if family == "star5" else 6
        inner = float(rng.uniform(0.62, 0.74))           # «короткие лучи»: вершины впадин близко к концам
        info["inner_ratio"] = round(inner, 2)
        pts = [((1.0 if i % 2 == 0 else inner) * math.cos(math.pi * i / n),
                (1.0 if i % 2 == 0 else inner) * math.sin(math.pi * i / n)) for i in range(2 * n)]
    elif family in ("wave_wall", "arc_wall", "columns"):
        n = int(rng.integers(4, 6))                      # базовый контур — 4- или 5-угольник, не прямоугольник
        pts = _fit(_ccw(_irregular(rng, n, r_lo=0.78, jitter=0.2)), size)
        info["base_sides"] = n
        i = _longest_edge(pts)
        a, b = pts[i], pts[(i + 1) % n]
        length = math.dist(a, b)
        if family == "wave_wall":
            amp = float(rng.uniform(0.10, 0.20)); waves = float(rng.choice([1.5, 2.0, 2.5]))
            info.update(wave_amp_m=round(amp, 3), waves=waves)
            pts = _replace_edge(pts, i, _edge_chain(a, b, lambda u: amp * (1 - math.cos(2 * math.pi * waves * u)) / 2))
        elif family == "arc_wall":
            sag = float(rng.uniform(0.25, 0.45)) * (1 if rng.random() < 0.5 else -1)
            info.update(arc_sag_m=round(sag, 3), arc="внутрь комнаты" if sag > 0 else "наружу")
            pts = _replace_edge(pts, i, _edge_chain(a, b, lambda u: sag * 4 * u * (1 - u)))
            _ = length
    elif family == "l_shape":
        w, h = 1.0, float(rng.uniform(0.85, 1.0))
        cw, ch = float(rng.uniform(0.35, 0.5)), float(rng.uniform(0.35, 0.5))   # вырезанный угол
        # перекос: стены не под прямым углом к осям. Только в ту сторону, где вырезанный угол
        # не больше 270°: за углом круче коробки двух стен либо торчат в комнату, либо дают щель
        skew = float(rng.uniform(-0.12, 0.0))
        info.update(cut=[round(cw, 2), round(ch, 2)], skew=round(skew, 2))
        raw = [(0, 0), (w, 0), (w, h - ch), (w - cw, h - ch), (w - cw, h), (0, h)]
        pts = [(x + skew * y, y) for x, y in raw]
    elif family == "circle16":
        pts = _regular(16)
    else:
        raise ValueError(f"семейство {family!r}: допустимо {FAMILIES}")
    return _ccw(pts), info


# ── лучи и отступы (numpy; та же геометрия, что в быстрой среде: отрезки и окружности) ──
def _segments(poly) -> np.ndarray:
    p = np.asarray(poly, float)
    return np.concatenate([p, np.roll(p, -1, axis=0)], axis=1)            # (S, 4)


def clearance(pts: np.ndarray, segs: np.ndarray, cols: np.ndarray) -> np.ndarray:
    """Расстояние от точек (P, 2) до ближайшей стены или колонны."""
    a, b = segs[None, :, :2], segs[None, :, 2:]
    ab = b - a
    t = np.clip(((pts[:, None, :] - a) * ab).sum(-1) / (ab * ab).sum(-1), 0.0, 1.0)
    d = np.linalg.norm(pts[:, None, :] - (a + t[..., None] * ab), axis=-1).min(axis=1)
    if len(cols):
        d = np.minimum(d, (np.linalg.norm(pts[:, None, :] - cols[None, :, :2], axis=-1) - cols[None, :, 2]).min(axis=1))
    return d


def ray_dist(org: np.ndarray, dirs: np.ndarray, segs: np.ndarray, cols: np.ndarray) -> np.ndarray:
    """Дальности лучей (R, 2)+(R, 2) до ближайшей поверхности; нет пересечения → inf."""
    ox, oy, dx, dy = org[:, 0:1], org[:, 1:2], dirs[:, 0:1], dirs[:, 1:2]
    ax, ay = segs[None, :, 0], segs[None, :, 1]
    sx, sy = segs[None, :, 2] - ax, segs[None, :, 3] - ay
    den = dx * sy - dy * sx
    ok = np.abs(den) > 1e-12
    den = np.where(ok, den, 1.0)
    t = ((ax - ox) * sy - (ay - oy) * sx) / den
    u = ((ax - ox) * dy - (ay - oy) * dx) / den
    best = np.where(ok & (t > 0) & (u >= 0) & (u <= 1), t, np.inf).min(axis=1)
    if len(cols):
        cx, cy, r = cols[None, :, 0] - ox, cols[None, :, 1] - oy, cols[None, :, 2]
        b = cx * dx + cy * dy
        disc = b * b - (cx * cx + cy * cy - r * r)
        sq = np.sqrt(np.where(disc >= 0, disc, 0.0))
        tc = np.where((disc >= 0) & (b - sq > 0), b - sq, np.inf)
        best = np.minimum(best, tc.min(axis=1))
    return best


def _snapshot(pts: np.ndarray, yaw, segs, cols, clip: float, n_beams: int) -> np.ndarray:
    """Слепок: показания n_beams датчиков, (P, K) — ближайшее в конусе, дальность от датчика;
    дальше clip → nan. yaw — число или (P,). Та же модель, что на стенде и в быстрой среде."""
    ang = np.asarray(yaw, float).reshape(-1, 1) + 2 * math.pi * np.arange(n_beams)[None, :] / n_beams
    ang = np.broadcast_to(ang, (len(pts), n_beams))
    org = pts[:, None, :] + RING_R * np.stack([np.cos(ang), np.sin(ang)], axis=-1)          # (P, K, 2)
    sub = np.radians(np.linspace(-CONE_DEG / 2, CONE_DEG / 2, CONE_RAYS))
    th = ang[..., None] + sub                                                             # (P, K, C)
    d = np.stack([np.cos(th), np.sin(th)], axis=-1).reshape(-1, 2)
    o = np.repeat(org.reshape(-1, 2), CONE_RAYS, axis=0)
    r = ray_dist(o, d, segs, cols).reshape(len(pts), n_beams, CONE_RAYS).min(axis=2)
    return np.where(r <= clip, r, np.nan)


def min_beams(pts: np.ndarray, segs: np.ndarray, cols: np.ndarray, clip: float = BEAM_CLIP,
              n_beams: int = N_BEAMS, yaw_step_deg: float = 1.0) -> np.ndarray:
    """Для каждой точки — наименьшее по курсу число датчиков с показанием ближе clip.
    Кольцо симметрично при повороте на 360°/n_beams, поэтому курс перебирается в одном секторе."""
    worst = np.full(len(pts), n_beams)
    for yaw in np.radians(np.arange(0.0, 360.0 / n_beams, yaw_step_deg)):
        worst = np.minimum(worst, np.isfinite(_snapshot(pts, yaw, segs, cols, clip, n_beams)).sum(axis=1))
    return worst


def fix_bound(pts: np.ndarray, segs: np.ndarray, cols: np.ndarray, clip: float = BEAM_CLIP,
              n_beams: int = N_BEAMS, yaw_step_deg: float = 7.5, h: float = 1e-4):
    """Насколько точно слепок определяет положение и курс: граница Крамера — Рао за FIX_FRAMES
    кадров, худшая по курсу. → (σ курса, градусы; σ положения, м), по массиву на точку; если на
    каком-то курсе слепок не определяет позу — inf. Тот же расчёт, что у researchbest (gap8)."""
    worst_yaw, worst_pos = np.zeros(len(pts)), np.zeros(len(pts))
    for yaw in np.radians(np.arange(0.0, 360.0, yaw_step_deg)):
        r0 = _snapshot(pts, yaw, segs, cols, clip, n_beams)
        cols_j = []
        for dx, dy, dpsi in ((h, 0, 0), (0, h, 0), (0, 0, h)):
            shift = np.array([dx, dy])
            cols_j.append((_snapshot(pts + shift, yaw + dpsi, segs, cols, clip, n_beams)
                           - _snapshot(pts - shift, yaw - dpsi, segs, cols, clip, n_beams)) / (2 * h))
        jac = np.stack(cols_j, axis=-1)                                   # (P, K, 3)
        ok = np.isfinite(r0) & np.isfinite(jac).all(axis=-1)
        w = np.where(ok, 1.0 / np.maximum(SIGMA_FRAC * np.nan_to_num(r0, nan=1.0), SIGMA_FLOOR) ** 2, 0.0)
        jz = np.where(ok[..., None], jac, 0.0)
        fisher = FIX_FRAMES * np.einsum("pki,pk,pkj->pij", jz, w, jz)
        good = (ok.sum(axis=1) >= 3) & (np.linalg.det(fisher) > 1e-6)
        cov = np.full((len(pts), 3, 3), np.inf)
        if good.any():
            cov[good] = np.linalg.inv(fisher[good])
        diag = np.stack([cov[:, 0, 0], cov[:, 1, 1], cov[:, 2, 2]], axis=1)
        bad = ~good | (diag < 0).any(axis=1)
        s_yaw = np.where(bad, np.inf, np.degrees(np.sqrt(np.abs(diag[:, 2]))))
        s_pos = np.where(bad, np.inf, np.sqrt(np.abs(diag[:, 0] + diag[:, 1])))
        worst_yaw, worst_pos = np.maximum(worst_yaw, s_yaw), np.maximum(worst_pos, s_pos)
    return worst_yaw, worst_pos


def _inside(pts: np.ndarray, poly) -> np.ndarray:
    x, y = pts[:, 0], pts[:, 1]
    inside = np.zeros(len(pts), bool)
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        cross = ((y1 > y) != (y2 > y)) & (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-300) + x1)
        inside ^= cross
    return inside


def pick_starts(poly, columns, *, clear: float = START_CLEAR, n_max: int = 5, grid: float = 0.05,
                fix: bool = True) -> list[dict]:
    """Точки старта: у стены, в самом остром углу, в центре, дальше — самые далёкие от уже
    выбранных. Годится точка, где (1) отступ ≥ clear, (2) на любом курсе ≥ MIN_BEAMS лучей до
    стен и (3) fix=True: слепок за 1 с определяет курс до FIX_YAW_DEG и положение до FIX_POS_M
    на любом курсе. Комнаты «только вертикаль» (круг, восьмиугольник) берут точки без условия (3)."""
    segs, cols = _segments(poly), np.asarray(columns, float).reshape(-1, 3)
    xs = np.arange(min(p[0] for p in poly), max(p[0] for p in poly) + grid, grid)
    ys = np.arange(min(p[1] for p in poly), max(p[1] for p in poly) + grid, grid)
    pts = np.array([(x, y) for x in xs for y in ys])
    pts = pts[_inside(pts, poly)]
    cl = clearance(pts, segs, cols)
    pts, cl = pts[cl >= clear], cl[cl >= clear]
    if not len(pts):
        return []
    mb = min_beams(pts, segs, cols)
    pts, cl, mb = pts[mb >= MIN_BEAMS], cl[mb >= MIN_BEAMS], mb[mb >= MIN_BEAMS]
    if not len(pts):
        return []
    s_yaw, s_pos = fix_bound(pts, segs, cols)
    if fix:
        keep = (s_yaw <= FIX_YAW_DEG) & (s_pos <= FIX_POS_M)
        pts, cl, mb, s_yaw, s_pos = pts[keep], cl[keep], mb[keep], s_yaw[keep], s_pos[keep]
        if not len(pts):
            return []
    n = len(poly)
    centroid = np.mean(np.asarray(poly), axis=0)
    def angle(i):
        a, b, c = np.asarray(poly[i - 1]), np.asarray(poly[i]), np.asarray(poly[(i + 1) % n])
        v1, v2 = a - b, c - b
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        ang = math.degrees(math.acos(np.clip(v1 @ v2 / (np.linalg.norm(v1) * np.linalg.norm(v2)), -1, 1)))
        return ang if cross < 0 else 360.0 - ang          # внутренний угол (контур против часовой)
    sharp = min(range(n), key=angle)
    i_long = _longest_edge(poly)
    mid = (np.asarray(poly[i_long]) + np.asarray(poly[(i_long + 1) % n])) / 2
    out: list[dict] = []
    def take(tag, target, max_d=None):
        d = np.linalg.norm(pts - target, axis=1)
        if max_d is not None:
            d = np.where(d <= max_d, d, np.inf)           # «центр» вдали от центра — уже не центр
        if out:
            far = np.min([np.linalg.norm(pts - (o["x"], o["y"]), axis=1) for o in out], axis=0)
            d = np.where(far >= 0.35, d, np.inf)          # точки не слипаются
        if not np.isfinite(d).any():
            return
        j = int(np.argmin(d))
        out.append({"tag": tag, "x": round(float(pts[j, 0]), 3), "y": round(float(pts[j, 1]), 3),
                    "clearance_m": round(float(cl[j]), 3), "min_beams": int(mb[j]),
                    "fix_yaw_deg": round(float(s_yaw[j]), 2) if np.isfinite(s_yaw[j]) else None,
                    "fix_pos_cm": round(float(100 * s_pos[j]), 1) if np.isfinite(s_pos[j]) else None})
    take("wall", mid)
    take("corner", np.asarray(poly[sharp]))
    take("centre", centroid, max_d=0.3)
    while len(out) < n_max:
        far = np.min([np.linalg.norm(pts - (o["x"], o["y"]), axis=1) for o in out], axis=0)
        if far.max() < 0.35:
            break
        j = int(np.argmax(far))
        out.append({"tag": "far", "x": round(float(pts[j, 0]), 3), "y": round(float(pts[j, 1]), 3),
                    "clearance_m": round(float(cl[j]), 3), "min_beams": int(mb[j]),
                    "fix_yaw_deg": round(float(s_yaw[j]), 2) if np.isfinite(s_yaw[j]) else None,
                    "fix_pos_cm": round(float(100 * s_pos[j]), 1) if np.isfinite(s_pos[j]) else None})
    return out


def shape_room(family: str, seed: int, size: float = SIZE, *, min_starts: int = 3) -> dict:
    """Комната семейства family по seed, вписанная в квадрат size × size. Повторяет попытки
    (до 60) со сдвигом потока, пока контур годен: нет слишком коротких стен и есть min_starts точек."""
    if family not in FAMILIES:
        raise ValueError(f"семейство {family!r}: допустимо {FAMILIES}")
    for attempt in range(60):
        rng = np.random.default_rng([int(seed), FAMILIES.index(family), attempt])
        raw, info = _outline(family, rng, size)
        rot = float(rng.uniform(0.0, 2 * math.pi))
        poly = [(round(x, 4), round(y, 4)) for x, y in _fit(_rot(raw, rot), size)]
        n = len(poly)
        if min(math.dist(poly[i], poly[(i + 1) % n]) for i in range(n)) < (MIN_EDGE if family not in ("wave_wall", "arc_wall") else 0.12):
            continue
        columns: list[tuple[float, float, float]] = []
        if family == "columns":
            segs = _segments(poly)
            for _ in range(300):
                if len(columns) >= int(info.setdefault("columns_wanted", int(rng.integers(3, 7)))):
                    break
                r = round(float(rng.uniform(0.05, 0.10)), 3)
                p = np.array([[rng.uniform(-size / 2, size / 2), rng.uniform(-size / 2, size / 2)]])
                if not _inside(p, poly)[0]:
                    continue
                d = float(clearance(p, segs, np.zeros((0, 3)))[0])
                if not 0.25 + r <= d <= 0.45 + r:        # «по периметру»: в 0.25–0.45 м от стены
                    continue
                if all(math.hypot(p[0, 0] - cx, p[0, 1] - cy) >= 0.6 for cx, cy, _ in columns):
                    columns.append((round(float(p[0, 0]), 3), round(float(p[0, 1]), 3), r))
            if len(columns) < 3:
                continue
        starts = pick_starts(poly, columns, fix=family not in VERTICAL_ONLY)
        if len(starts) < min_starts:
            continue
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        return {"family": family, "seed": int(seed), "size_m": float(size), "attempt": attempt,
                "rotation_rad": round(rot, 4), "poly": poly, "columns": columns, "starts": starts,
                "extent_m": [round(max(xs) - min(xs), 3), round(max(ys) - min(ys), 3)],
                "area_m2": round(abs(_area(poly)), 3), "shape": info,
                "train": family not in NO_TRAIN, "vertical_only": family in VERTICAL_ONLY,
                "symmetry_deg": SYMMETRY_DEG.get(family)}
    raise ValueError(f"{family} seed={seed}: за 60 попыток нет комнаты с {min_starts} точками старта "
                     f"(отступ {START_CLEAR} м, {MIN_BEAMS} лучей ближе {BEAM_CLIP} м)")


if __name__ == "__main__":
    import sys
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    for fam in FAMILIES:
        try:
            r = shape_room(fam, seed)
            print(f"{fam:18s} стен {len(r['poly']):2d} колонн {len(r['columns'])} площадь {r['area_m2']:5.2f} м² "
                  f"попытка {r['attempt']} точки: " + " ".join(f"{s['tag']}({s['fix_yaw_deg']}°,{s['fix_pos_cm']}см)" for s in r["starts"]))
        except ValueError as e:
            print(f"{fam:18s} ОТКАЗ: {e}")
