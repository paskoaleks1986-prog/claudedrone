"""Тесты профиля запуска krot (WORM1 B1-6 п.2, 5, 6): sim-time всем узлам, источник GT,
scan_points выключен в тренинг-профиле."""
from __future__ import annotations

import importlib.util
import re
from pathlib import Path

from launch import LaunchContext
from launch_ros.actions import Node

SIM = Path(__file__).resolve().parents[3]
LAUNCH = SIM / "src" / "drone_sim" / "launch" / "krot_bridges.launch.py"


def _description():
    spec = importlib.util.spec_from_file_location("krot_bridges_launch", LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.generate_launch_description()


def _resolved_params(ld, overrides: dict[str, str] | None = None) -> dict[str, dict]:
    """имя узла → параметры, вычисленные так же, как это сделает launch."""
    from launch.actions import DeclareLaunchArgument
    from launch_ros.utilities import evaluate_parameters
    ctx = LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            e.execute(ctx)
    for k, v in (overrides or {}).items():
        ctx.launch_configurations[k] = v
    out = {}
    for e in ld.entities:
        if not isinstance(e, Node):
            continue
        params = {}
        for d in evaluate_parameters(ctx, e._Node__parameters or []):
            params.update(d)
        out[e._Node__node_name] = params
    return out


def test_every_drone_sim_krot_node_runs_on_sim_time() -> None:
    """п.2: use_sim_time был только у рекордера — теперь у всех узлов drone_sim."""
    ld = _description()
    params = _resolved_params(ld)
    ours = [e._Node__node_name for e in ld.entities
            if isinstance(e, Node) and e._Node__package == "drone_sim"]
    assert set(ours) >= {"tof_ring_node", "wall_gt_node", "yaw_slave_node", "vel_setpoint_mux",
                         "collision_node", "reset_node", "flight_recorder"}
    for name in ours:
        assert params[name].get("use_sim_time") is True, name


def test_sim_time_can_be_switched_off_for_debug() -> None:
    params = _resolved_params(_description(), {"use_sim_time": "false"})
    assert params["vel_setpoint_mux"]["use_sim_time"] is False


def test_wall_gt_default_source_is_gazebo_truth() -> None:
    """п.5: основной источник для записи/reward — поза Gazebo; odom — явный выбор."""
    assert _resolved_params(_description())["wall_gt_node"]["pose_source"] == "gz"
    p = _resolved_params(_description(), {"gt_source": "odom"})
    assert p["wall_gt_node"]["pose_source"] == "odom"


def test_tof_seed_is_passed_to_node() -> None:
    assert _resolved_params(_description(), {"tof_seed": "17"})["tof_ring_node"]["seed"] == 17


def test_krot_train_profile_disables_scan_points() -> None:
    """п.6: launch.sh в профиле --krot-train передаёт scan_points:=false."""
    text = (SIM / "help_scripts" / "launch.sh").read_text()
    m = re.search(r"if \(\( KROT \)\).*?scan_points:=false", text)
    assert m, "launch.sh: в cmd_ros нет отключения scan_points для KROT"
    drone_launch = (SIM / "src" / "drone_sim" / "launch" / "drone.launch.py").read_text()
    assert "'scan_points'" in drone_launch                      # аргумент существует


def test_stand_dumps_ap_params_on_every_sitl_start() -> None:
    """п.8: панель apparams ставится всегда, когда поднимается SITL."""
    text = (SIM / "help_scripts" / "launch.sh").read_text()
    assert re.search(r'\(\( WANT_SITL \)\)\s+&& PANES\+=\("apparams\|', text)
    assert "dump_ap_params.py" in text


def test_v5_reproduction_switch_is_exposed_in_launch_sh() -> None:
    """Ревью блока 1, п.6: для воспроизведения V5 нужен gt_source:=odom — он доступен из launch.sh."""
    text = (SIM / "help_scripts" / "launch.sh").read_text()
    assert 'kargs+=" gt_source:=${KROT_GT_SOURCE}"' in text
    assert "KROT_GT_SOURCE=odom" in text.split("usage()")[1].split("EOF")[1]


def test_worm_tof_node_only_in_worm_profile() -> None:
    """B1-9: /worm/tof публикует второй экземпляр узла и только при worm:=true."""
    from launch.actions import DeclareLaunchArgument
    ld = _description()
    node = next(e for e in ld.entities if isinstance(e, Node) and e._Node__node_name == "tof_worm_node")
    ctx = LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            e.execute(ctx)
    assert node.condition.evaluate(ctx) is False
    ctx.launch_configurations["worm"] = "true"
    assert node.condition.evaluate(ctx) is True
    p = _resolved_params(ld, {"worm": "true"})["tof_worm_node"]
    assert p["use_tof_model"] is True and p["ray_reduce"] == "cone" and p["stamped_topic"] == "/worm/tof"
    assert p["use_sim_time"] is True
