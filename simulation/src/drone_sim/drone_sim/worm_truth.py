"""Истина конца эпизода стенда worm: где дрон, с какой скоростью, касался ли стен и пола.

Считается по записи эпизода (истина Gazebo, шаг control_dt) и геометрии мира — теми же
правилами, что в быстрой среде (worm_env.env): стена — центр дрона ближе радиуса кончика винта
к поверхности; жёсткое касание пола — вертикальная скорость или наклон в момент касания выше
порога. Пилоту в полёте не даётся (цель R3): пишется в ep_NNN.meta.json при закрытии записи.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

LAND_VZ_MAX = 0.5          # м/с: касание пола быстрее — удар (worm_env.env, land_vz_max)
LAND_TILT_MAX_DEG = 10.0   # наклон в момент касания больше — удар (land_tilt_max_deg)
AIR_MARGIN = 0.05          # м над высотой стояния: выше — дрон в воздухе


def load_surfaces(geometry_yaml: Path) -> tuple[np.ndarray, np.ndarray]:
    """<мир>.geometry.yaml → отрезки (S, 4) и окружности (C, 3: центр, радиус)."""
    doc = yaml.safe_load(Path(geometry_yaml).read_text())
    segs = np.array([s[:4] for s in doc.get("segments") or []], float).reshape(-1, 4)
    circ = np.array([[*c["center"], c["radius"]] for c in doc.get("circles") or []], float).reshape(-1, 3)
    return segs, circ


def load_floor_step(geometry_yaml: Path) -> dict | None:
    """Ступень пола мира (ключ floor_step в geometry.yaml) или None — пол плоский."""
    return yaml.safe_load(Path(geometry_yaml).read_text()).get("floor_step")


def floor_offset(x, y, step: dict | None) -> np.ndarray:
    """Насколько местный пол выше стартового под точками (x, y), м: высота ступени внутри её контура, иначе 0."""
    x, y = np.atleast_1d(np.asarray(x, float)), np.atleast_1d(np.asarray(y, float))
    if not step:
        return np.zeros(len(x))
    poly = np.asarray(step["polygon"], float)
    inside, c = np.ones(len(x), bool), poly.mean(0)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):           # выпуклый контур: точка с той же стороны рёбер, что центр
        side = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        inside &= ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) * side >= 0
    return np.where(inside, float(step["height_m"]), 0.0)


def wall_clearance(xy: np.ndarray, segs: np.ndarray, circ: np.ndarray) -> np.ndarray:
    """Расстояние от центра дрона до ближайшей поверхности, (N,). Нет поверхностей — inf."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    d = np.full(len(xy), np.inf)
    if len(segs):
        a, e = segs[None, :, :2], segs[None, :, 2:] - segs[None, :, :2]
        t = np.clip(((xy[:, None, :] - a) * e).sum(-1) / np.maximum((e * e).sum(-1), 1e-12), 0.0, 1.0)
        d = np.minimum(d, np.linalg.norm(xy[:, None, :] - (a + t[..., None] * e), axis=-1).min(axis=1))
    if len(circ):
        dc = np.abs(np.linalg.norm(xy[:, None, :] - circ[None, :, :2], axis=-1) - circ[None, :, 2])
        d = np.minimum(d, dc.min(axis=1))
    return d


def episode_truth(cols: dict, drone_radius: float, z_ground: float,
                  segs: np.ndarray | None = None, circ: np.ndarray | None = None,
                  floor_step: dict | None = None) -> dict:
    """cols: колонки записи (x, y, z, yaw, roll_gt, pitch_gt, vx_gt, vy_gt, vz_gt) → словарь для meta.
    Нет геометрии мира (segs None) — поля стен равны None: «не знаю», а не «не касался»."""
    def col(name):
        return np.asarray(cols.get(name, []), float)

    x, y, z = col("x"), col("y"), col("z")
    ok = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if not ok.any():
        return {"rows": 0}
    idx = np.flatnonzero(ok)
    last = idx[-1]

    def at(name, i):
        v = col(name)
        return round(float(v[i]), 4) if len(v) > i and math.isfinite(v[i]) else None

    out = {"rows": int(ok.sum()),
           "end": {k: at(c, last) for k, c in (("x", "x"), ("y", "y"), ("z", "z"), ("yaw", "yaw"),
                                               ("vx", "vx_gt"), ("vy", "vy_gt"), ("vz", "vz_gt"),
                                               ("roll", "roll_gt"), ("pitch", "pitch_gt"))},
           "z_max": round(float(z[ok].max()), 3)}
    tilt = np.degrees(np.maximum(np.abs(col("roll_gt")), np.abs(col("pitch_gt"))))
    out["tilt_max_deg"] = round(float(np.nanmax(tilt[ok])), 2) if len(tilt) == len(x) else None
    # стены
    if segs is None:
        out.update(wall_clear_min_m=None, wall_contact=None, wall_contact_row=None)
    else:
        d = wall_clearance(np.stack([x[ok], y[ok]], axis=1), segs, circ if circ is not None else np.zeros((0, 3)))
        hit = np.flatnonzero(d < drone_radius)
        out.update(wall_clear_min_m=round(float(d.min()), 3) if np.isfinite(d.min()) else None,
                   wall_contact=bool(len(hit)), wall_contact_row=int(idx[hit[0]]) if len(hit) else None)
    out["drone_radius_m"] = round(float(drone_radius), 3)
    # пол: касание — переход «в воздухе → на полу»
    zf = z - floor_offset(np.where(ok, x, 0.0), np.where(ok, y, 0.0), floor_step)    # над местным полом
    air = zf > z_ground + AIR_MARGIN
    air[~ok] = False
    was_air = bool(air.any())
    out["on_floor_at_end"] = bool(zf[last] <= z_ground + AIR_MARGIN)
    if floor_step:
        out["floor_step_m"] = float(floor_step["height_m"])
        out["end_on_step"] = bool(floor_offset(x[last], y[last], floor_step)[0] > 0)
    touch = [i for i in range(1, len(z)) if ok[i] and ok[i - 1] and air[i - 1] and not air[i]]
    vz = col("vz_gt")
    hits = []
    for i in touch:
        v = float(vz[i - 1]) if len(vz) == len(z) and math.isfinite(vz[i - 1]) else float("nan")
        tl = float(tilt[i]) if len(tilt) == len(z) and math.isfinite(tilt[i]) else float("nan")
        hits.append({"row": int(i), "vz": round(v, 3), "tilt_deg": round(tl, 2),
                     "hard": bool((-v > LAND_VZ_MAX) or (tl > LAND_TILT_MAX_DEG))})
    out.update(was_airborne=was_air, floor_touches=hits, floor_hit=any(h["hard"] for h in hits),
               land_vz_max=LAND_VZ_MAX, land_tilt_max_deg=LAND_TILT_MAX_DEG)
    return out


def find_geometry(world: str, roots=None) -> Path | None:
    """<мир>.geometry.yaml в каталогах миров пакета; нет файла (мир не от генератора) — None."""
    if not world:
        return None
    if roots is None:
        roots = []
        try:
            from ament_index_python.packages import get_package_share_directory
            roots.append(Path(get_package_share_directory("drone_sim")) / "worlds")
        except Exception:  # noqa: BLE001
            pass
        roots.append(Path(__file__).resolve().parents[1] / "worlds")
    for root in roots:
        hits = sorted(Path(root).glob(f"**/{world}.geometry.yaml")) if Path(root).is_dir() else []
        if hits:
            return hits[0]
    return None


def truth_from_csv(csv_path: Path, drone_radius: float, z_ground: float, segs=None, circ=None,
                   floor_step: dict | None = None) -> dict:
    """Запись эпизода ep_NNN.csv → истина конца эпизода (episode_truth)."""
    import csv
    with Path(csv_path).open() as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {"rows": 0}
    want = ("x", "y", "z", "yaw", "roll_gt", "pitch_gt", "vx_gt", "vy_gt", "vz_gt")
    cols = {k: [float(r[k]) if r.get(k) not in (None, "") else float("nan") for r in rows]
            for k in want if k in rows[0]}
    return episode_truth(cols, drone_radius, z_ground, segs, circ, floor_step)


def landing_from_csv(csv_path: Path, truth: dict) -> dict | None:
    """Итог посадки по цели (серия P, TASK-213): промах по месту и курсу и вертикальная скорость в момент
    первого касания пола при команде посадки. truth — episode_truth этого эпизода (строки касаний).
    В записи нет колонок цели или команды посадки не было — None."""
    import csv
    from drone_sim.land_target import landing_result
    with Path(csv_path).open() as f:
        rows = list(csv.DictReader(f))
    want = ("x", "y", "yaw", "vz_gt", "land_cmd", "land_px", "land_py", "land_pyaw")
    if not rows or "land_cmd" not in rows[0]:
        return None
    cols = {k: [float(r[k]) if r.get(k) not in (None, "") else float("nan") for r in rows] for k in want}
    return landing_result(cols, [h["row"] for h in (truth or {}).get("floor_touches", [])])
