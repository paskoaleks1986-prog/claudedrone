"""Тесты help_scripts/dump_ap_params.py (WORM1 B1-6 п.8): формат дампа и сверка с .parm."""
from __future__ import annotations

import importlib.util
from pathlib import Path

SIM = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location("dump_ap_params",
                                               SIM / "help_scripts" / "dump_ap_params.py")
dap = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(dap)


def test_format_is_sorted_parm_and_roundtrips() -> None:
    params = {"WP_YAW_BEHAVIOR": 0.0, "ATC_ANGLE_MAX": 15.0, "PSC_D_VEL_P": 5.5,
              "GPS1_TYPE": 1.0}
    text = dap.format_params(params)
    assert text.splitlines() == ["ATC_ANGLE_MAX 15", "GPS1_TYPE 1", "PSC_D_VEL_P 5.5",
                                 "WP_YAW_BEHAVIOR 0"]
    assert dap.parse_parm(text) == params


def test_parse_parm_skips_comments_and_accepts_commas() -> None:
    text = "# header\n\nGPS1_TYPE 1   # fake gps\nSIM_GPS1_ENABLE,1\n"
    assert dap.parse_parm(text) == {"GPS1_TYPE": 1.0, "SIM_GPS1_ENABLE": 1.0}


def test_diff_reports_ignored_names_and_changed_values() -> None:
    actual = {"GPS1_TYPE": 1.0, "ATC_ANGLE_MAX": 30.0}
    source = {"GPS1_TYPE": 1.0, "ATC_ANGLE_MAX": 15.0, "ARMING_CHECK": 0.0}
    d = dap.diff_vs_source(actual, source)
    assert d["ignored_unknown_names"] == ["ARMING_CHECK"]       # 4.8-dev молча игнорирует
    assert d["value_differs"] == {"ATC_ANGLE_MAX": {"file": 15.0, "actual": 30.0}}


def test_indoor_parm_header_no_longer_claims_no_gps() -> None:
    """п.8: шапка говорила «no GPS» при GPS1_TYPE 1. И файл обязан остаться ASCII <80."""
    path = SIM / "config" / "ardupilot" / "indoor.parm"
    raw = path.read_bytes()
    text = raw.decode("utf-8")
    assert "indoor params (no GPS)" not in text
    assert dap.parse_parm(text)["GPS1_TYPE"] == 1.0
    assert dap.parse_parm(text)["SIM_GPS1_ENABLE"] == 1.0
    header = text.split("GPS1_TYPE 1")[0].splitlines()[:8]
    assert all(len(l) < 80 and l.isascii() for l in header)
