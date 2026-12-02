#!/usr/bin/env python3
"""goal_check_sim.py — проверки требований цели (GOAL.md) со стороны стенда simulation.

    goal_check_sim.py R1 [--dump <файл .parm>]     # профиль без GPS
    goal_check_sim.py R2 [--dump <файл .parm>]     # тяга = тяга (часть simulation в R2)

Проверка читает ДАМП ДЕЙСТВУЮЩИХ параметров автопилота, снятый при последнем запуске стенда
В ПРОФИЛЕ БЕЗ GPS (launch.sh --worm → <session>-ap-params.worm.parm; help_scripts/
dump_ap_params.py, панель apparams), а не текст .parm-файла и не документ: ArduPilot молча
игнорирует неизвестные имена, а SITL сам подменяет часть значений. Запуски стенда в других
профилях (--krot-train) результат не меняют: у них свой дамп (.gps.parm).
Код возврата: 0 — требование выполнено, 1 — нет (первая строка вывода — причина), 2 — нет дампа.
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from dump_ap_params import parse_parm      # noqa: E402

DEFAULT_LOG_DIR = "/data/drone_media/sim/_runtime_logs"

# имя → (ожидание, зачем)
R1_RULES = {
    "GPS1_TYPE": (0, "драйвер GPS выключен"),
    "SIM_GPS1_ENABLE": (0, "симулятор GPS выключен"),
    "AHRS_EKF_TYPE": (3, "оценка — настоящий EKF3; 10 = истина симулятора вместо оценки "
                         "(SITL ставит 10 сам, если модель без синхронизации времени)"),
    "EK3_SRC1_POSXY": (0, "у EKF нет источника горизонтального положения"),
    "EK3_SRC1_VELXY": (0, "у EKF нет источника горизонтальной скорости"),
}
GUID_THRUST_BIT = 8      # GUID_OPTIONS бит 3: SetAttitudeTarget_ThrustAsThrust (ArduCopter/mode.h)


def check_r1(params: dict[str, float]) -> list[str]:
    """Нарушения R1 («в симуляции и на экзамене GPS выключен»). Пусто = выполнено."""
    bad = []
    for name, (want, why) in R1_RULES.items():
        if name not in params:
            bad.append(f"{name}: параметра нет в дампе (ожидалось {want} — {why})")
        elif int(round(params[name])) != want:
            bad.append(f"{name} = {params[name]:g}, нужно {want} — {why}")
    return bad


def check_r2(params: dict[str, float]) -> list[str]:
    """Часть simulation в R2: поле thrust команды наклона — тяга, а не скорость набора высоты."""
    if "GUID_OPTIONS" not in params:
        return ["GUID_OPTIONS: параметра нет в дампе"]
    v = int(round(params["GUID_OPTIONS"]))
    if not v & GUID_THRUST_BIT:
        return [f"GUID_OPTIONS = {v}: бит 3 (значение 8) не установлен — поле thrust трактуется "
                "как скорость набора высоты, высоту держит автопилот, а не политика"]
    return []


def main(argv: list[str]) -> int:
    if not argv or argv[0] not in ("R1", "R2"):
        print(__doc__)
        return 2
    req = argv[0]
    log_dir = Path(os.environ.get("LOG_DIR", DEFAULT_LOG_DIR))
    session = os.environ.get("SIM_SESSION", "sim")
    dump = Path(argv[argv.index("--dump") + 1]) if "--dump" in argv else \
        log_dir / f"{session}-ap-params.worm.parm"
    if not dump.is_file():
        print(f"нет дампа действующих параметров профиля без GPS: {dump} — подними стенд "
              "(launch.sh --worm), дамп снимается при старте")
        return 2
    params = parse_parm(dump.read_text())
    meta_path = dump.with_name(dump.name.replace(".parm", ".meta.json"))
    taken = json.loads(meta_path.read_text()).get("taken", "?") if meta_path.is_file() else "?"
    bad = check_r1(params) if req == "R1" else check_r2(params)
    if bad:
        print(f"{req} FAIL: {bad[0]}")
        for line in bad[1:]:
            print(f"  ещё: {line}")
        print(f"  дамп: {dump} (снят {taken}, {len(params)} параметров) — это дамп запуска "
              "launch.sh --worm")
        return 1
    print(f"{req} PASS: дамп {dump} (снят {taken}, {len(params)} параметров)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
