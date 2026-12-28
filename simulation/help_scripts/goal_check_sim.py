#!/usr/bin/env python3
"""goal_check_sim.py — проверки требований цели (GOAL.md) со стороны стенда simulation.

    goal_check_sim.py R1 [--dump <файл .parm>]     # профиль без GPS
    goal_check_sim.py R2 [--dump <файл .parm>]     # тяга = тяга (часть simulation в R2)
    goal_check_sim.py R1 --exam <ep_NNN.meta.json>  # строгий режим для экзамена в Gazebo

Строгий режим (--exam, WORM1 B2-1 п.4): запись экзамена (worm_recorder_node) несёт время
старта стенда и время дампа параметров. Проверка требует: стенд запущен в профиле worm; дамп
снят ПОСЛЕ старта этого стенда (то есть в этом запуске); дамп на диске — тот же, что в записи.
Иначе FAIL: параметры могли быть от другого запуска.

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


def check_exam(record_meta: dict, dump_meta: dict) -> list[str]:
    """Нарушения строгой привязки R1 к запуску стенда. Пусто = дамп снят в запуске записи."""
    st, dm = record_meta.get("stand_start"), record_meta.get("ap_params_dump")
    if not st or "started_epoch" not in st:
        return ["в записи нет времени старта стенда (stand_start) — запись сделана не "
                "worm_recorder_node или стенд поднят старым launch.sh"]
    if not dm or "taken_epoch" not in dm:
        return ["в записи нет времени дампа параметров (ap_params_dump)"]
    bad = []
    if st.get("profile") != "worm":
        bad.append(f"стенд записи запущен в профиле «{st.get('profile')}», нужен worm")
    if dm.get("profile") != "worm":
        bad.append(f"дамп в записи снят в профиле «{dm.get('profile')}», нужен worm")
    if dm["taken_epoch"] < st["started_epoch"]:
        bad.append(f"дамп снят ({dm.get('taken')}) РАНЬШЕ старта стенда ({st.get('started')}) — "
                   "это параметры другого запуска")
    if dump_meta.get("taken_epoch") != dm["taken_epoch"]:
        bad.append(f"дамп на диске снят {dump_meta.get('taken')}, а в записи — {dm.get('taken')}: "
                   "после записи стенд перезапускали, проверять нужно дамп запуска записи")
    return bad


def main(argv: list[str]) -> int:
    if not argv or argv[0] not in ("R1", "R2"):
        print(__doc__)
        return 2
    req = argv[0]
    log_dir = Path(os.environ.get("LOG_DIR", DEFAULT_LOG_DIR))
    session = os.environ.get("SIM_SESSION", "sim")
    if "--exam" in argv:                    # сессия стенда — из самой записи экзамена
        try:
            st = json.loads(Path(argv[argv.index("--exam") + 1]).read_text()).get("stand_start")
            session = (st or {}).get("session") or session
        except (OSError, ValueError, IndexError):
            pass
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
    if "--exam" in argv:
        rec = Path(argv[argv.index("--exam") + 1])
        if not rec.is_file() or not meta_path.is_file():
            print(f"{req} FAIL: нет файла записи экзамена {rec} или описания дампа {meta_path}")
            return 1
        bad = check_exam(json.loads(rec.read_text()), json.loads(meta_path.read_text())) + bad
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
