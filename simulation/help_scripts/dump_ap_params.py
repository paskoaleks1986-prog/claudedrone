#!/usr/bin/env python3
"""dump_ap_params.py — полный дамп ДЕЙСТВУЮЩИХ параметров ArduPilot запущенного SITL.

WORM1 B1-6 п.8: при каждом старте стенда рядом с логами запуска сохраняется то, что
автопилот РЕАЛЬНО применил (а не то, что написано в .parm: 4.8-dev молча игнорирует
неизвестные имена, eeprom может перекрывать файл). Запускается панелью `apparams`
из launch.sh; можно и руками на живом стенде.

Подключение — отдельный TCP-порт SITL SERIAL1 (5762 + 10·instance): не мешает
MAVProxy (5760) и MAVROS (udp 14550).

Выход (в --out-dir):
    <session>-ap-params.parm          последний дамп (формат .parm: `ИМЯ значение`, по алфавиту)
    <session>-ap-params.meta.json     когда, откуда, сколько, исходный .parm, версия прошивки
    ap-params-history/<session>-<YYYYmmdd-HHMMSS>.parm   копия на каждый старт

    dump_ap_params.py --instance 0 --session sim --out-dir /tmp/sim-logs \
        [--source-parm config/ardupilot/indoor.parm] [--wait 240]
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path


def format_params(params: dict[str, float]) -> str:
    """dict → текст .parm: `ИМЯ значение` по алфавиту; целые без дробной части."""
    lines = []
    for name in sorted(params):
        v = params[name]
        if float(v).is_integer() and abs(v) < 1e15:
            lines.append(f"{name} {int(v)}")
        else:
            lines.append(f"{name} {v:.9g}")
    return "\n".join(lines) + "\n"


def parse_parm(text: str) -> dict[str, float]:
    """Текст .parm → dict (комментарии `#` и пустые строки пропускаются)."""
    out: dict[str, float] = {}
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.replace(",", " ").split()
        if len(parts) >= 2:
            out[parts[0]] = float(parts[1])
    return out


def diff_vs_source(actual: dict[str, float], source: dict[str, float],
                   tol: float = 1e-6) -> dict:
    """Что из исходного .parm НЕ применилось: нет такого имени / другое значение."""
    missing = sorted(n for n in source if n not in actual)
    differ = {n: {"file": source[n], "actual": actual[n]}
              for n in sorted(source)
              if n in actual and abs(actual[n] - source[n]) > tol * max(1.0, abs(source[n]))}
    return {"ignored_unknown_names": missing, "value_differs": differ}


def fetch_all(url: str, wait_s: float, log=print) -> tuple[dict[str, float], str]:
    """Подключиться к SITL и вытащить ВСЕ параметры. → (params, версия прошивки)."""
    from pymavlink import mavutil

    deadline = time.monotonic() + wait_s
    conn = None
    while time.monotonic() < deadline:
        try:
            conn = mavutil.mavlink_connection(url, autoreconnect=False, retries=1)
            if conn.wait_heartbeat(timeout=5) is not None:
                break
            conn.close()
            conn = None
        except Exception:  # noqa: BLE001 — SITL ещё не поднялся: ждём
            conn = None
            time.sleep(2.0)
    if conn is None:
        raise TimeoutError(f"нет heartbeat от {url} за {wait_s:.0f}с")
    log(f"[apparams] heartbeat от {url} (sys {conn.target_system})")

    version = ""
    params: dict[str, float] = {}
    total = None
    last_rx = time.monotonic()
    last_req = 0.0
    while time.monotonic() < deadline:
        if total is None and (time.monotonic() - last_req) > 3.0:
            conn.mav.param_request_list_send(conn.target_system, conn.target_component)
            last_req = time.monotonic()
        m = conn.recv_match(type=["PARAM_VALUE", "STATUSTEXT"], blocking=True, timeout=1.0)
        if m is None:
            # поток встал, а параметров не хватает → перезапросить список целиком
            if total is not None and len(params) < total and (time.monotonic() - last_rx) > 3.0:
                conn.mav.param_request_list_send(conn.target_system, conn.target_component)
                last_rx = time.monotonic()
            continue
        if m.get_type() == "STATUSTEXT":
            if "ArduCopter" in m.text or "ArduPilot" in m.text:
                version = m.text
            continue
        params[m.param_id] = float(m.param_value)
        total = int(m.param_count)
        last_rx = time.monotonic()
        if len(params) >= total:
            break
    conn.close()
    if total is None or len(params) < total:
        raise TimeoutError(f"получено {len(params)} из {total} параметров за {wait_s:.0f}с")
    return params, version


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--instance", type=int, default=0, help="SITL instance (порт 5762+10·I)")
    ap.add_argument("--url", default="", help="явный URL pymavlink (вместо --instance)")
    ap.add_argument("--session", default="sim")
    ap.add_argument("--out-dir", default="/tmp/sim-logs")
    ap.add_argument("--source-parm", default="", help="исходный .parm стенда (сверка)")
    ap.add_argument("--wait", type=float, default=240.0, help="ждать SITL, с")
    ap.add_argument("--profile", default="", help="профиль стенда (gps | worm): дамп дополнительно "
                    "сохраняется как <session>-ap-params.<profile>.parm — проверки цели читают "
                    "дамп СВОЕГО профиля, а не последнего запуска")
    a = ap.parse_args()

    url = a.url or f"tcp:127.0.0.1:{5762 + 10 * a.instance}"
    try:
        params, version = fetch_all(url, a.wait)
    except Exception as e:  # noqa: BLE001
        print(f"[apparams] ❌ дамп НЕ снят: {e}", file=sys.stderr)
        return 1

    out_dir = Path(a.out_dir)
    hist = out_dir / "ap-params-history"
    hist.mkdir(parents=True, exist_ok=True)
    text = format_params(params)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    latest = out_dir / f"{a.session}-ap-params.parm"
    latest.write_text(text)
    (hist / f"{a.session}-{stamp}.parm").write_text(text)

    meta = {"taken": time.strftime("%F %T"), "taken_epoch": int(time.time()), "url": url,
            "count": len(params),
            "profile": a.profile,
            "firmware": version, "source_parm": a.source_parm,
            "history_copy": str(hist / f"{a.session}-{stamp}.parm")}
    if a.source_parm and Path(a.source_parm).is_file():
        d = diff_vs_source(params, parse_parm(Path(a.source_parm).read_text()))
        meta["source_check"] = d
        if d["ignored_unknown_names"]:
            print(f"[apparams] ⚠ имена из {Path(a.source_parm).name}, которых НЕТ в прошивке "
                  f"(молча проигнорированы): {d['ignored_unknown_names']}")
        if d["value_differs"]:
            print(f"[apparams] ⚠ значения отличаются от файла: {d['value_differs']}")
    (out_dir / f"{a.session}-ap-params.meta.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
    if a.profile:
        (out_dir / f"{a.session}-ap-params.{a.profile}.parm").write_text(text)
        (out_dir / f"{a.session}-ap-params.{a.profile}.meta.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
    print(f"[apparams] ✅ {len(params)} параметров → {latest} (+ копия в {hist.name}/)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
