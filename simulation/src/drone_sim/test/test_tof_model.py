"""Тесты единой модели ToF-датчика и конуса лучей (WORM1 B1-9 часть B)."""
from __future__ import annotations

import importlib.util
import math
import re
from pathlib import Path

import pytest
import yaml
from sensor_msgs.msg import LaserScan

from conftest import PubStub
from drone_sim.tof_model import TofModel
from drone_sim.tof_ring_node import TofRingNode, reduce_rays

SIM = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location("gen_worm_model", SIM / "help_scripts" / "gen_worm_model.py")
gwm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gwm)
MODEL_SDF = SIM / "src" / "drone_sim" / "models" / "iris_claudedrone" / "model.sdf"
S = 1_000_000_000


def test_model_file_loads_and_matches_datasheet_numbers() -> None:
    m = TofModel.load()
    assert m.fov_deg == 25.0 and m.rate_hz == 30.0 and m.range_max_m == 2.0
    assert m.sigma_frac == 0.04 and 0.0 < m.p_dropout <= 0.06
    doc = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["tof"]
    assert doc["rate_hz"] == pytest.approx(1.0 / doc["timing_budget_s"], rel=0.02)
    assert doc["noise"]["p_dropout"] <= doc["noise"]["p_dropout_max"]


def test_every_number_in_model_file_has_a_source_tag() -> None:
    """Задание: числа — с источником."""
    for line in (SIM / "config" / "tof_model.yaml").read_text().splitlines():
        body = line.split("#")[0]
        if re.search(r":\s*-?\d", body) and "count" not in body:
            assert re.search(r"\[(DS|R83|SIM|BW|SUBST)\]", line), f"нет источника: {line.strip()}"


def test_ray_angles_span_the_cone_symmetrically() -> None:
    a = TofModel.load().ray_angles_rad()
    assert len(a) == 5 and a[2] == pytest.approx(0.0)
    assert a[0] == pytest.approx(-math.radians(12.5)) and a[-1] == pytest.approx(math.radians(12.5))


def test_even_ray_count_is_rejected(tmp_path) -> None:
    doc = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())
    doc["tof"]["rays"] = 4
    f = tmp_path / "t.yaml"
    f.write_text(yaml.safe_dump(doc))
    with pytest.raises(ValueError):
        TofModel.load(f)


def test_reduce_rays_center_and_min() -> None:
    rays = [1.9, 0.8, 1.2, float("inf"), 0.01]
    assert reduce_rays(rays, "center", 0.03, 2.0) == 1.2
    assert reduce_rays(rays, "min", 0.03, 2.0) == 0.03                 # клип снизу
    assert reduce_rays([float("inf")] * 5, "min", 0.03, 2.0) == 2.0     # нет отражения
    assert reduce_rays([0.7], "center", 0.03, 2.0) == reduce_rays([0.7], "min", 0.03, 2.0) == 0.7


# ── вариант модели дрона ──────────────────────────────────────────────────
def test_generated_model_has_cone_on_all_six_sensors_and_nothing_else_changes() -> None:
    src = MODEL_SDF.read_text()
    tof = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["tof"]
    out = gwm.rewrite(src, tof)
    a, b = src.splitlines(), out.splitlines()
    assert len(a) == len(b)
    changed = [(x, y) for x, y in zip(a, b) if x != y]
    assert len(changed) == 6 * 4                                        # частота, лучи, углы, дальность
    full = gwm.rewrite_down(out, yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["down"])
    blk = re.search(r'<sensor name="tf_luna_down".*?</sensor>', full, re.S).group(0)
    assert "<update_rate>30</update_rate>" in blk and "<min>0.2</min>" in blk
    assert "<max>8</max>" in blk and "<stddev>0.01</stddev>" in blk
    diff = [(x, y) for x, y in zip(out.splitlines(), full.splitlines()) if x != y]
    assert len(diff) == 4                                               # только блок нижнего дальномера
    blocks = re.findall(r'<sensor name="vl53l0x_\d" type="gpu_lidar">.*?</sensor>', out, re.S)
    assert len(blocks) == 6
    for blk in blocks:
        assert "<update_rate>30</update_rate>" in blk and "<samples>5</samples>" in blk
        assert "<min_angle>-0.218166</min_angle><max_angle>0.218166</max_angle>" in blk
    assert "<samples>1</samples>" in src                                # исходник не тронут


def test_generator_fails_loudly_on_unexpected_sdf() -> None:
    tof = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["tof"]
    with pytest.raises(ValueError):
        gwm.rewrite(MODEL_SDF.read_text().replace('name="vl53l0x_3"', 'name="other"'), tof)


def test_launch_sh_worm_builds_model_and_starts_worm_tof() -> None:
    text = (SIM / "help_scripts" / "launch.sh").read_text()
    assert "gen_worm_model.py" in text and 'kargs+=" worm:=true"' in text


# ── узел ──────────────────────────────────────────────────────────────────
def _scan(ranges: list[float], stamp_ns: int = 5 * S) -> LaserScan:
    m = LaserScan()
    m.header.stamp.sec, m.header.stamp.nanosec = stamp_ns // S, stamp_ns % S
    m.ranges = ranges
    return m


def _stub(node):
    for attr in ("_pub", "_pub_raw", "_pub_stamped", "_pub_stale"):
        setattr(node, attr, PubStub())
    return node


CONE = [1.8, 1.7, 1.5, 0.9, 2.5]        # центр 1.5, минимум 0.9


def test_v5_node_takes_center_ray_of_a_cone_scan(make_node) -> None:
    """В профиле worm скан из 5 лучей; узел /krot/* берёт центральный — как единственный луч V5."""
    n = _stub(make_node(TofRingNode))
    for ch in range(6):
        n._scan_cb(_scan(CONE), ch)
    n._publish()
    assert list(n._pub_raw.last.data) == pytest.approx([1.5] * 6)
    assert list(n._pub.last.data) == pytest.approx([1.2] * 6)           # клип V5 на месте


def test_worm_node_takes_cone_minimum_no_v5_clip_model_rate(make_node) -> None:
    n = _stub(make_node(TofRingNode, use_tof_model=True, ray_reduce="min", seed=3))
    assert n.sensor_rate == 30.0 and n.clip == 2.0 and n.noise.enabled
    assert n.noise.sigma_frac == 0.04 and n.noise.p_dropout == 0.03
    n.noise.p_dropout = 0.0
    vals = []
    for k in range(400):
        for ch in range(n.n):
            n._scan_cb(_scan(CONE, 5 * S + k * S // 30), ch)
        n._publish()
        assert len(n._pub_stamped.last.ranges) == 8          # кольцо worm — восемь лучей
        vals += list(n._pub_stamped.last.ranges)
    mean = sum(vals) / len(vals)
    std = math.sqrt(sum((v - mean) ** 2 for v in vals) / len(vals))
    assert abs(mean - 0.9 - n.noise.bias) < 0.005                       # минимум конуса (+смещение)
    assert std == pytest.approx(max(0.015, 0.04 * 0.9), rel=0.1)        # шум из модели
    assert list(n._pub.last.data) == pytest.approx(list(n._pub_raw.last.data))   # без клипа 1.2
    m = n._pub_stamped.last
    assert m.header.stamp.sec * S + m.header.stamp.nanosec == 5 * S + 399 * S // 30
    assert m.scan_time == pytest.approx(1 / 30.0)


def test_bad_ray_reduce_is_rejected(make_node) -> None:
    with pytest.raises(SystemExit):
        make_node(TofRingNode, ray_reduce="max")


def test_height_reading_follows_down_sensor_model() -> None:
    """Нижний дальномер: смещение эпизода и рабочая дальность (слепая зона ближе 0.2 м)."""
    import math as m
    from drone_sim.height_worm_node import height_reading
    assert height_reading(1.0, 0.03, 0.2, 8.0) == pytest.approx(1.03)
    assert height_reading(0.17, 0.0, 0.2, 8.0) == -m.inf                # ближе слепой зоны
    # слепая зона — по истинной дальности: на земле (0.245 м) замер есть при любом смещении эпизода
    assert height_reading(0.245, -0.05, 0.2, 8.0) == pytest.approx(0.195)
    assert height_reading(0.19, +0.05, 0.2, 8.0) == -m.inf              # истина ближе зоны — замера нет
    assert height_reading(m.inf, 0.0, 0.2, 8.0) == m.inf and height_reading(9.0, 0.0, 0.2, 8.0) == m.inf
    assert m.isnan(height_reading(m.nan, 0.0, 0.2, 8.0))
    down = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["down"]
    assert down["range_min_m"] == 0.2 and down["noise"]["bias_max_m"] == 0.06 and down["measures"] == "slant"
    assert down["mount_z_m"] == 0.05 and down["floor_top_m"] == 0.025   # по замеру на стенде


# ── кольцо worm из восьми лучей (слово Aleks 2026-12-28) ──
def test_worm_ring_is_eight_beams_every_45_deg_nose_first() -> None:
    m = TofModel.load()
    assert m.angles_deg == (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)
    doc = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["tof"]
    assert doc["count"] == 8
    geom = yaml.safe_load((SIM / "config" / "drone_geometry.yaml").read_text())["geometry"]
    assert geom["sensor_angles_deg"] == [0, 60, 120, 180, 240, 300]      # V5 не тронут


def test_generated_worm_model_has_eight_sensors_on_the_ring() -> None:
    doc = yaml.safe_load((SIM / "config" / "tof_model.yaml").read_text())["tof"]
    out = gwm.relayout(gwm.rewrite(MODEL_SDF.read_text(), doc), doc["angles_deg"], 0.10)
    import re
    blocks = re.findall(r'<sensor name="vl53l0x_(\d)" type="gpu_lidar">\s*<pose>([^<]*)</pose>\s*'
                        r'<topic>/drone/vl53l0x/ch(\d)</topic>', out)
    assert [int(b[0]) for b in blocks] == list(range(8)) and all(b[0] == b[2] for b in blocks)
    for (i, pose, _), deg in zip(blocks, doc["angles_deg"]):
        x, y, z, _r, _p, yaw = (float(v) for v in pose.split())
        a = math.radians(deg)
        assert x == pytest.approx(0.10 * math.cos(a), abs=1e-4) and y == pytest.approx(0.10 * math.sin(a), abs=1e-4)
        assert yaw == pytest.approx(a, abs=1e-5) and z == 0.0
    assert out.count("<samples>5</samples>") == 8 and out.count("<update_rate>30</update_rate>") >= 8
    assert out.count('<visual name="vl53l0x_') == 8
    assert 'name="tf_luna_down"' in out                                    # остальное на месте
    base = MODEL_SDF.read_text()
    assert base.count('<sensor name="vl53l0x_') == 6                       # базовая модель V5 не менялась


def test_v5_ring_node_still_has_six_beams(make_node) -> None:
    n = _stub(make_node(TofRingNode))
    assert n.n == 6


def test_v5_ring_node_is_not_started_in_worm_profile() -> None:
    """У модели worm восемь датчиков: узел V5 подписал бы каналы ch0…5 углами через 60°."""
    text = (SIM / "src" / "drone_sim" / "launch" / "krot_bridges.launch.py").read_text()
    i = text.index("name='tof_ring_node'")
    assert "condition=UnlessCondition(worm)" in text[i:i + 80]
    j = text.index("name='tof_worm_node'")
    assert "condition=IfCondition(worm)" in text[j:j + 80]


def test_bridge_carries_every_channel_of_the_worm_ring() -> None:
    """Проверка стенда 2026-12-28: датчики 6 и 7 были в модели, но их каналы не шли из Gazebo
    в ROS — лучи молча показывали «пусто» (2.0 м)."""
    text = (SIM / "src" / "drone_sim" / "launch" / "drone.launch.py").read_text()
    for ch in range(len(TofModel.load().angles_deg)):
        assert f"'/drone/vl53l0x/ch{ch}'" in text, f"канал ch{ch} не проброшен мостом"


def test_reduce_rays_weighted_mean_and_cone_from_config() -> None:
    """TASK-205: узел кольца сворачивает конус той же cone_reduce, что быстрая среда и layer_check."""
    from drone_sim.tof_model import CONE_MODELS, TofModel, cone_reduce
    m = TofModel.load()
    offs = m.ray_angles_rad()
    rays = [1.0, 1.1, 1.2, 1.3, float("inf")]
    want = cone_reduce([1.0, 1.1, 1.2, 1.3, float("inf")], offs, "weighted_mean")
    assert reduce_rays(rays, "weighted_mean", 0.03, 2.0, offs) == want
    assert reduce_rays(rays, "min", 0.03, 2.0, offs) == 1.0
    assert reduce_rays([2.5, 3.0, 9.0, float("nan"), float("inf")], "weighted_mean", 0.03, 2.0, offs) == 2.0
    assert m.cone_model in CONE_MODELS


def test_beam_mount_for_meta() -> None:
    from pathlib import Path
    from drone_sim.tof_model import TofModel, beam_mount, sensor_z_from_sdf
    m = TofModel.load()
    sdf = Path(__file__).resolve().parents[1] / "models" / "iris_claudedrone" / "model.sdf"
    z = sensor_z_from_sdf(sdf)
    assert z is not None
    bm = beam_mount(m, 0.10, m.angles_deg, z)
    assert bm["cone_model"] == m.cone_model and bm["rays"] == m.rays and len(bm["ray_offsets_deg"]) == m.rays
    assert bm["pitch_deg"] == 0.0 and bm["no_return"]["s1_s2"] == "inf" and bm["range_max_m"] == m.range_max_m
