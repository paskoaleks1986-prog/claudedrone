"""Тесты проверок цели со стороны стенда (WORM1 B1-9 п.A5, TASK-127/128): R1 и часть R2
читают дамп действующих параметров автопилота."""
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(SIM / "help_scripts"))
_spec = importlib.util.spec_from_file_location("goal_check_sim", SIM / "help_scripts" / "goal_check_sim.py")
gc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gc)
from dump_ap_params import parse_parm      # noqa: E402

WORM = {"GPS1_TYPE": 0, "SIM_GPS1_ENABLE": 0, "AHRS_EKF_TYPE": 3, "EK3_SRC1_POSXY": 0,
        "EK3_SRC1_VELXY": 0, "GUID_OPTIONS": 8}
GPS = {"GPS1_TYPE": 1, "SIM_GPS1_ENABLE": 1, "AHRS_EKF_TYPE": 10, "EK3_SRC1_POSXY": 3,
       "EK3_SRC1_VELXY": 3, "GUID_OPTIONS": 0}


def test_r1_passes_on_worm_profile_and_fails_on_gps_profile() -> None:
    assert gc.check_r1(WORM) == []
    bad = gc.check_r1(GPS)
    assert len(bad) == 5 and bad[0].startswith("GPS1_TYPE = 1")


def test_r1_catches_simulator_truth_estimator() -> None:
    """GPS выключен, но AHRS_EKF_TYPE 10 — положение всё равно берётся из истины симулятора."""
    bad = gc.check_r1(dict(WORM, AHRS_EKF_TYPE=10))
    assert len(bad) == 1 and "истина симулятора" in bad[0]


def test_r1_missing_param_is_a_failure_not_a_pass() -> None:
    p = dict(WORM)
    del p["SIM_GPS1_ENABLE"]
    assert any("нет в дампе" in b for b in gc.check_r1(p))


def test_r2_thrust_bit() -> None:
    assert gc.check_r2(WORM) == [] and gc.check_r2({"GUID_OPTIONS": 72}) == []
    assert "скорость набора" in gc.check_r2(GPS)[0]
    assert gc.check_r2({"GUID_OPTIONS": 64})


def test_worm_parm_file_requests_what_r1_and_r2_need() -> None:
    """Файл профиля просит нужные значения (действительность подтверждает дамп стенда)."""
    worm = parse_parm((SIM / "config" / "ardupilot" / "worm.parm").read_text())
    assert gc.check_r1(worm) == [] and gc.check_r2(worm) == []
    raw = (SIM / "config" / "ardupilot" / "worm.parm").read_bytes()
    assert all(len(l) < 80 for l in raw.decode().splitlines()) and raw.isascii()


def test_cli_exit_codes(tmp_path) -> None:
    from dump_ap_params import format_params
    ok, bad = tmp_path / "ok.parm", tmp_path / "bad.parm"
    ok.write_text(format_params({k: float(v) for k, v in WORM.items()}))
    bad.write_text(format_params({k: float(v) for k, v in GPS.items()}))
    assert gc.main(["R1", "--dump", str(ok)]) == 0 and gc.main(["R2", "--dump", str(ok)]) == 0
    assert gc.main(["R1", "--dump", str(bad)]) == 1 and gc.main(["R2", "--dump", str(bad)]) == 1
    assert gc.main(["R1", "--dump", str(tmp_path / "none.parm")]) == 2


def test_launch_sh_worm_profile_wiring() -> None:
    text = (SIM / "help_scripts" / "launch.sh").read_text()
    assert "--worm)" in text and "worm.parm" in text and "<no_time_sync>0</no_time_sync>" in text
    assert "--add-param-file='$PARAMS' $WORM_PARM_ARG" in text


def test_check_reads_worm_profile_dump_not_last_run(tmp_path, monkeypatch) -> None:
    """rl-lab 07:44: R1 менялся PASS→FAIL после запуска стенда в профиле с GPS. Проверка читает
    дамп профиля worm; запуск в другом профиле пишет свой файл и результат не трогает."""
    from dump_ap_params import format_params
    (tmp_path / "sim-ap-params.worm.parm").write_text(format_params({k: float(v) for k, v in WORM.items()}))
    (tmp_path / "sim-ap-params.gps.parm").write_text(format_params({k: float(v) for k, v in GPS.items()}))
    (tmp_path / "sim-ap-params.parm").write_text(format_params({k: float(v) for k, v in GPS.items()}))  # последний запуск — GPS
    monkeypatch.setenv("LOG_DIR", str(tmp_path))
    assert gc.main(["R1"]) == 0 and gc.main(["R2"]) == 0
    (tmp_path / "sim-ap-params.worm.parm").unlink()
    assert gc.main(["R1"]) == 2                                # нет дампа профиля — не PASS


def test_launch_sh_tags_dump_with_profile() -> None:
    text = (SIM / "help_scripts" / "launch.sh").read_text()
    assert "--profile $( (( WORM )) && echo worm || echo gps )" in text
