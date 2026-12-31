"""Лидар 360° в модели стенда (TASK-206): качание, угол отсчёта, правка модели."""
import math
import re
import sys
from pathlib import Path

import pytest
import yaml

from drone_sim import worm_lidar_node as L

SIM = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(SIM / "help_scripts"))


def test_swing_goes_there_and_back() -> None:
    w = math.pi                                                      # 180°/с: оборот 2 с
    assert L.target_at(0.0, w) == 0.0 and L.target_at(2.0, w) == pytest.approx(2 * math.pi)
    assert L.target_at(3.0, w) == pytest.approx(math.pi) and L.target_at(4.0, w) == pytest.approx(0.0)


def test_sample_angle_from_nose_and_no_echo() -> None:
    hist = [(1.0, 1.0), (1.1, 1.3)]
    assert L.angle_at(hist, 1.05) == pytest.approx(1.15) and L.angle_at(hist, 2.0) == 1.3
    assert math.isnan(L.angle_at([], 1.0))
    s = L.sample(5.0, L.NOSE + 0.2, 3.0, 0.2, 8.0)
    assert s[1] == pytest.approx(0.2) and s[2:] == [3.0, 1.0]
    s = L.sample(5.0, 0.0, float("inf"), 0.2, 8.0)                   # вправо от носа, отклика нет
    assert s[1] == pytest.approx(1.5 * math.pi) and math.isnan(s[2]) and s[3] == 0.0


def test_model_copy_gets_360_lidar() -> None:
    import gen_worm_model as G
    src = (SIM / "src/drone_sim/models/iris_claudedrone/model.sdf").read_text()
    cfg = yaml.safe_load((SIM / "config/tof_model.yaml").read_text())["lidar_stand"]
    out = G.add_lidar(src, cfg)
    joint = re.search(r'<joint name="sg90_joint".*?</joint>', out, re.S).group(0)
    assert "<upper>6.28319</upper>" in joint
    assert "<update_rate>100</update_rate>" in re.search(r'<sensor name="tf_luna_sweep".*?</sensor>', out, re.S).group(0)
    assert "<use_velocity_commands>true</use_velocity_commands>" in out and "<cmd_max>4.712</cmd_max>" in out
    assert out.count("<update_rate>10</update_rate>") == src.count("<update_rate>10</update_rate>") - 1
