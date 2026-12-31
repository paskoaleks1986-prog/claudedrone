#!/usr/bin/env python3
"""gen_worm_model.py — вариант model.sdf дрона для профиля worm из ЕДИНОЙ модели датчика.

WORM1 B1-9 часть B. Читает config/tof_model.yaml и переписывает шесть боковых датчиков
vl53l0x_0…5 в SDF: число лучей в конусе, углы конуса, частота, пределы дальности.
Исходная модель НЕ меняется (V5 работает на ней): результат пишется в копию, которую
launch.sh --worm кладёт первой в GZ_SIM_RESOURCE_PATH. Модель дрона остаётся Iris.

    gen_worm_model.py --in <model.sdf> --out <model.sdf> [--tof-model config/tof_model.yaml]
"""
from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

import yaml

SIM_ROOT = Path(__file__).resolve().parent.parent
N_SENSORS = 6
_BLOCK = re.compile(r'(<sensor name="vl53l0x_(\d)" type="gpu_lidar">)(.*?)(</sensor>)', re.S)


def rewrite(sdf: str, tof: dict) -> str:
    """SDF → SDF с конусом лучей. Ошибка, если найдено не ровно шесть датчиков."""
    half = math.radians(float(tof["fov_deg"])) / 2.0
    rays, rate = int(tof["rays"]), float(tof["rate_hz"])
    rmin, rmax = float(tof["range_min_m"]), float(tof["range_max_m"])
    seen = []

    def one(m: re.Match) -> str:
        seen.append(int(m.group(2)))
        body = m.group(3)
        body, n1 = re.subn(r"<update_rate>[^<]*</update_rate>", f"<update_rate>{rate:g}</update_rate>", body)
        body, n2 = re.subn(r"<samples>[^<]*</samples>", f"<samples>{rays}</samples>", body, count=1)
        body, n3 = re.subn(r"<min_angle>[^<]*</min_angle><max_angle>[^<]*</max_angle>",
                           f"<min_angle>{-half:.6f}</min_angle><max_angle>{half:.6f}</max_angle>",
                           body, count=1)
        body, n4 = re.subn(r"<range><min>[^<]*</min><max>[^<]*</max>",
                           f"<range><min>{rmin:g}</min><max>{rmax:g}</max>", body, count=1)
        if not (n1 == n2 == n3 == n4 == 1):
            raise ValueError(f"vl53l0x_{m.group(2)}: блок датчика не в ожидаемом виде "
                             f"(update_rate {n1}, samples {n2}, angles {n3}, range {n4})")
        return m.group(1) + body + m.group(4)

    out = _BLOCK.sub(one, sdf)
    if sorted(seen) != list(range(N_SENSORS)):
        raise ValueError(f"ожидалось шесть датчиков vl53l0x_0…5, найдено: {sorted(seen)}")
    return out


_VISUAL = re.compile(r'[ \t]*(?:<!--[^\n]*-->\s*)?<visual name="vl53l0x_\d_body">.*?</visual>\s*\n', re.S)


def relayout(sdf: str, angles_deg: list[float], ring_r: float) -> str:
    """Заменить шесть датчиков базовой модели на кольцо worm: по датчику на каждый угол из
    angles_deg (система дрона, + = против часовой), на радиусе ring_r, топики
    /drone/vl53l0x/ch0…ch{N-1}. Настройки луча (конус, частота, дальность, шум) берутся из
    первого датчика — он уже переписан rewrite(). Высота установки — как у базовых датчиков."""
    blocks = list(_BLOCK.finditer(sdf))
    if len(blocks) != N_SENSORS:
        raise ValueError(f"relayout: ожидалось шесть датчиков, найдено {len(blocks)}")
    if not 1 <= len(angles_deg) <= 10:
        raise ValueError(f"relayout: число лучей {len(angles_deg)} вне 1…10 (имя датчика — одна цифра)")
    body0 = blocks[0].group(3)
    pose0 = re.search(r"<pose>([^<]*)</pose>", body0)
    if pose0 is None or "<topic>/drone/vl53l0x/ch0</topic>" not in body0:
        raise ValueError("relayout: у датчика vl53l0x_0 нет позы или топика ch0")
    z = float(pose0.group(1).split()[2])
    indent = re.search(r"\n([ \t]*)<sensor name=\"vl53l0x_0\"", sdf).group(1)
    parts = []
    for i, deg in enumerate(angles_deg):
        a = math.radians(float(deg))
        pose = f"{ring_r * math.cos(a):.5f} {ring_r * math.sin(a):.5f} {z:g} 0 0 {a:.6f}"
        body = body0.replace(pose0.group(0), f"<pose>{pose}</pose>", 1).replace(
            "<topic>/drone/vl53l0x/ch0</topic>", f"<topic>/drone/vl53l0x/ch{i}</topic>", 1)
        parts.append(
            f'{indent}<!-- worm: луч {i}, {float(deg):g}° -->\n'
            f'{indent}<visual name="vl53l0x_{i}_body">\n{indent}  <pose>{pose}</pose>\n'
            f'{indent}  <geometry><box><size>0.02 0.015 0.01</size></box></geometry>\n{indent}</visual>\n'
            f'{indent}<sensor name="vl53l0x_{i}" type="gpu_lidar">{body}</sensor>\n')
    first = blocks[0].start()
    line0 = sdf.rfind("\n", 0, first) + 1
    out = sdf[:line0] + "\0WORM_RING\0" + sdf[line0:]
    out = _BLOCK.sub("", out)
    out = _VISUAL.sub("", out)
    return out.replace("\0WORM_RING\0", "".join(parts), 1)


_DOWN = re.compile(r'(<sensor name="tf_luna_down" type="gpu_lidar">)(.*?)(</sensor>)', re.S)


def rewrite_down(sdf: str, down: dict) -> str:
    """Нижний дальномер tf_luna_down: частота, пределы дальности и СКО шума из tof_model.yaml."""
    found = []

    def one(m: re.Match) -> str:
        found.append(1)
        body = m.group(2)
        subs = [(r"<update_rate>[^<]*</update_rate>", f"<update_rate>{float(down['rate_hz']):g}</update_rate>"),
                (r"<min>[^<]*</min>", f"<min>{float(down['range_min_m']):g}</min>"),
                (r"<max>[^<]*</max>", f"<max>{float(down['range_max_m']):g}</max>"),
                (r"<stddev>[^<]*</stddev>", f"<stddev>{float(down['noise']['sigma_m']):g}</stddev>")]
        for pat, rep in subs:
            body, n = re.subn(pat, rep, body, count=1)
            if n != 1:
                raise ValueError(f"tf_luna_down: в блоке датчика нет {pat}")
        return m.group(1) + body + m.group(3)

    out = _DOWN.sub(one, sdf)
    if len(found) != 1:
        raise ValueError(f"ожидался один датчик tf_luna_down, найдено: {len(found)}")
    return out


def add_up(sdf: str, up: dict, link_z: float = 0.1) -> str:
    """Дальномер вверх tf_luna_up (TASK-223): копия нижнего, повёрнутая вверх. link_z — высота
    sensors_link над началом модели."""
    found = _DOWN.findall(sdf)
    if len(found) != 1:
        raise ValueError(f"ожидался один датчик tf_luna_down, найдено: {len(found)}")
    m = _DOWN.search(sdf)
    body = m.group(2)
    for pat, rep in [(r"<pose>[^<]*</pose>", f"<pose>0 0 {float(up['mount_z_m']) - link_z:g} 0 -1.5708 0</pose>"),
                     (r"<topic>[^<]*</topic>", "<topic>/drone/tf_luna_up</topic>"),
                     (r"<update_rate>[^<]*</update_rate>", f"<update_rate>{float(up['rate_hz']):g}</update_rate>"),
                     (r"<min>[^<]*</min>", f"<min>{float(up['range_min_m']):g}</min>"),
                     (r"<max>[^<]*</max>", f"<max>{float(up['range_max_m']):g}</max>"),
                     (r"<stddev>[^<]*</stddev>", f"<stddev>{float(up['noise']['sigma_m']):g}</stddev>")]:
        body, n = re.subn(pat, rep, body, count=1)
        if n != 1:
            raise ValueError(f"tf_luna_up: в блоке нижнего датчика нет {pat}")
    block = f'\n      <sensor name="tf_luna_up" type="gpu_lidar">{body}</sensor>'
    return sdf[:m.end()] + block + sdf[m.end():]


def add_lidar(sdf: str, cfg: dict) -> str:
    """SG90 с TF-Luna → лидар 360° (TASK-206): ход 0…2π, частота луча, контроллер задаёт СКОРОСТЬ (следит
    за треугольником без отставания инерционного ПИД). Только в копии модели стенда; model.sdf не меняется."""
    speed = math.radians(float(cfg["speed_deg_s"]))

    def sub(s: str, pattern: str, repl: str) -> str:
        out, n = re.subn(pattern, repl, s, count=1, flags=re.S)
        if n != 1:
            raise ValueError(f"add_lidar: в модели не найдено {pattern!r}")
        return out

    sdf = sub(sdf, r'(<sensor name="tf_luna_sweep".*?<update_rate>)[^<]*', rf"\g<1>{float(cfg['rate_hz']):g}")
    sdf = sub(sdf, r'(<joint name="sg90_joint".*?<upper>)[^<]*', r"\g<1>6.28319")
    sdf = sub(sdf, r'(<joint name="sg90_joint".*?<velocity>)[^<]*', rf"\g<1>{2 * speed:.3f}")
    return sub(sdf, r'(<joint_name>sg90_joint</joint_name>.*?)<cmd_max>[^<]*</cmd_max>\s*<cmd_min>[^<]*</cmd_min>',
               rf"\g<1><use_velocity_commands>true</use_velocity_commands>\n      <cmd_max>{1.5 * speed:.3f}</cmd_max>"
               rf"\n      <cmd_min>{-1.5 * speed:.3f}</cmd_min>")


def model_mass(sdf: str, included: list[Path]) -> float:
    """Масса модели, кг: сумма <mass> в самой модели и во включённых в неё моделях."""
    texts = [sdf] + [Path(f).read_text() for f in included]
    return sum(float(v) for t in texts for v in re.findall(r"<mass>([^<]+)</mass>", t))


def add_drag(sdf: str, k_per_s: float, mass: float, include: str = "model://iris_with_standoffs",
             link: str = "base_link") -> str:
    """Линейное сопротивление корпуса: сила −k·m·v в плоскости винтов (оси x и y корпуса).
    k_per_s — k_d/m, 1/с (docs/worm/stand_dynamics.yaml, drag.linear_per_s); 0 — не добавлять.
    Вертикаль (z корпуса) не трогается: замеры тяги сняты без сопротивления. Плагин ставится
    ВНУТРЬ <include> рамы: Hydrodynamics ищет звено только среди звеньев своей модели, имя
    вложенного звена (iris_with_standoffs::base_link) он не находит (стенд 2026-12-28)."""
    if k_per_s <= 0.0:
        return sdf
    if "gz::sim::systems::Hydrodynamics" in sdf:
        raise ValueError("в модели уже есть плагин сопротивления")
    c = -k_per_s * mass
    plugin = f"""      <!-- worm: линейное сопротивление корпуса, k_d/m = {k_per_s:g} 1/с, масса {mass:.3f} кг -->
      <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">
        <link_name>{link}</link_name>
        <xU>{c:.5f}</xU>
        <yV>{c:.5f}</yV>
        <disable_coriolis>true</disable_coriolis>
        <disable_added_mass>true</disable_added_mass>
      </plugin>
"""
    m = re.search(r"<include>\s*<uri>" + re.escape(include) + r"</uri>.*?(?=[ \t]*</include>)", sdf, re.S)
    if m is None:
        raise ValueError(f"в SDF нет <include> с {include}")
    body = m.group(0)
    return sdf[:m.start()] + body + ("" if body.endswith("\n") else "\n") + plugin + sdf[m.end():]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--in", dest="src", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--tof-model", default=str(SIM_ROOT / "config" / "tof_model.yaml"))
    ap.add_argument("--geometry", default=str(SIM_ROOT / "config" / "drone_geometry.yaml"))
    ap.add_argument("--dynamics", default=str(SIM_ROOT.parent / "docs" / "worm" / "stand_dynamics.yaml"))
    ap.add_argument("--drag-per-s", type=float, default=None,
                    help="k_d/m, 1/с; по умолчанию drag.linear_per_s из --dynamics; 0 — без сопротивления")
    ap.add_argument("--up", action="store_true", help="добавить дальномер вверх (WORM_ALT=1, TASK-223)")
    ap.add_argument("--lidar", action="store_true", help="лидар 360° вместо SG90 0…180° (WORM_LIDAR=1, TASK-206)")
    a = ap.parse_args()
    doc = yaml.safe_load(Path(a.tof_model).read_text())
    tof = doc["tof"]
    k = a.drag_per_s
    if k is None:
        k = float(yaml.safe_load(Path(a.dynamics).read_text())["drag"]["linear_per_s"]["value"])
    src = Path(a.src).read_text()
    mass = model_mass(src, [SIM_ROOT / "src/drone_sim/models/iris_with_standoffs/model.sdf"])
    ring = rewrite(src, tof)
    if "angles_deg" in tof:                      # раскладка worm (8 лучей); без ключа — шесть базовых
        geom = yaml.safe_load(Path(a.geometry).read_text())["geometry"]
        ring = relayout(ring, [float(x) for x in tof["angles_deg"]], float(geom["sensor_ring_r"]))
    body = rewrite_down(ring, doc["down"])
    if a.up:
        body = add_up(body, doc["up"])
    if a.lidar:
        body = add_lidar(body, doc["lidar_stand"])
    Path(a.out).write_text(add_drag(body, k, mass))
    print(f"[gen_worm_model] {a.out}: {len(tof.get("angles_deg", range(N_SENSORS)))} датчиков × {tof['rays']} лучей, конус "
          f"{tof['fov_deg']}°, {tof['rate_hz']} Гц, дальность {tof['range_min_m']}–{tof['range_max_m']} м; "
          f"нижний дальномер {doc['down']['rate_hz']} Гц, {doc['down']['range_min_m']}–"
          f"{doc['down']['range_max_m']} м; сопротивление корпуса {k:g} 1/с (масса {mass:.3f} кг)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
