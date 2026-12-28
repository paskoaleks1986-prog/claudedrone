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
    ap.add_argument("--dynamics", default=str(SIM_ROOT.parent / "docs" / "worm" / "stand_dynamics.yaml"))
    ap.add_argument("--drag-per-s", type=float, default=None,
                    help="k_d/m, 1/с; по умолчанию drag.linear_per_s из --dynamics; 0 — без сопротивления")
    a = ap.parse_args()
    doc = yaml.safe_load(Path(a.tof_model).read_text())
    tof = doc["tof"]
    k = a.drag_per_s
    if k is None:
        k = float(yaml.safe_load(Path(a.dynamics).read_text())["drag"]["linear_per_s"]["value"])
    src = Path(a.src).read_text()
    mass = model_mass(src, [SIM_ROOT / "src/drone_sim/models/iris_with_standoffs/model.sdf"])
    Path(a.out).write_text(add_drag(rewrite_down(rewrite(src, tof), doc["down"]), k, mass))
    print(f"[gen_worm_model] {a.out}: {N_SENSORS} датчиков × {tof['rays']} лучей, конус "
          f"{tof['fov_deg']}°, {tof['rate_hz']} Гц, дальность {tof['range_min_m']}–{tof['range_max_m']} м; "
          f"нижний дальномер {doc['down']['rate_hz']} Гц, {doc['down']['range_min_m']}–"
          f"{doc['down']['range_max_m']} м; сопротивление корпуса {k:g} 1/с (масса {mass:.3f} кг)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
