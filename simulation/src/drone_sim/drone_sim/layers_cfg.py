"""Допуски слоёв сигнала стенда (config/layers.yaml) — общий читатель для узлов стенда.

Отдельный модуль пакета, а не код в узле: исполняемый файл узла после установки лежит в
install/…/lib и путь «от себя» до config/ у него другой (узел сброса на этом падал, 2026-12-29).
"""
from __future__ import annotations

from pathlib import Path

import yaml

# config/layers.yaml относительно корня simulation/ (как drone_geometry.yaml в geometry.py)
LAYERS_YAML = Path(__file__).resolve().parents[3] / "config" / "layers.yaml"


def find_layers_yaml() -> Path:
    if LAYERS_YAML.is_file():
        return LAYERS_YAML
    from ament_index_python.packages import get_package_share_directory   # установка без symlink
    return Path(get_package_share_directory("drone_sim")) / "config" / "layers.yaml"


def yaw_drift_limit(path: Path | None = None) -> tuple[float, float]:
    """Допуск ухода курса автопилота в покое: (основание, град; рост, град/с) — тест 3.4.
    ОДНО число на проверку «готов» узла сброса и на «светофор» (layer_check.py)."""
    t = yaml.safe_load((path or find_layers_yaml()).read_text())["tests"]["3.4"]
    return float(t["base"]), float(t.get("rate", 0.0))
