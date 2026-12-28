#!/usr/bin/env bash
# worm_loop.sh — одной командой: стенд --worm → серия эпизодов → гашение СВОЕГО стенда (B2-1).
#
#   worm_loop.sh [--keep] [--restart N] [-- аргументы worm_episodes.py]
#
# Стенд занят другим владельцем → launch.sh отказывает (exit 3), чужое не трогаем.
# --restart N — при «не готов» перезапустить стенд и продолжить с того же эпизода (до N раз;
#   нужен --out у worm_episodes.py). --keep — не гасить стенд после серии. GUI: WORM_LOOP_LAUNCH_ARGS="--gui".
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(dirname "$SCRIPT_DIR")"
SESSION=worm
KEEP=0
RESTARTS=0
while (( $# )); do
    case "$1" in
        --keep)    KEEP=1; shift ;;
        --restart) RESTARTS="${2:?--restart N}"; shift 2 ;;
        --)        shift; break ;;
        *)         break ;;
    esac
done

start_stand() {
    # shellcheck disable=SC2086
    bash "$SCRIPT_DIR/launch.sh" -s "$SESSION" -d -log --worm ${WORM_LOOP_LAUNCH_ARGS:---headless}
}
start_stand
cleanup() { (( KEEP )) || bash "$SCRIPT_DIR/kill_sim_stack.sh" -s "$SESSION" || true; }
trap cleanup EXIT

set +u
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "$SIM_DIR/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
# стенд живёт на loopback-discovery (launch.sh, G-0025) — внешний процесс обязан совпасть,
# иначе узлы стенда не видны (поймано первым прогоном 2026-12-28: «нет подписчика»).
export ROS_AUTOMATIC_DISCOVERY_RANGE="${STAND_DISCOVERY_RANGE:-LOCALHOST}"
REC_ROOT="${DRONE_MEDIA_ROOT:-/data/drone_media}/sim/worm_records"
LOGF="${LOG_DIR:-/data/drone_media/sim/_runtime_logs}/$SESSION-krot.log"
keep_log() {
    # лог узлов стенда (сброс, команды, рекордер) — рядом с записями: иначе следующий запуск его
    # перезапишет и отказ сброса разобрать нечем (ревью DESKTOP-1 2026-12-28)
    local last
    last="$(ls -dt "$REC_ROOT"/*/ 2>/dev/null | head -1)"
    [[ -n "$last" && -f "$LOGF" ]] && cp "$LOGF" "${last%/}/stand-krot.log" || true
}

# --restart N (G-1 п.2): сброс ответил «не готов» → стенд гасится, поднимается заново, серия
# продолжается С ТОГО ЖЕ эпизода; не больше N перезапусков. Отчёт каждой части — свой файл
# (--out X → X, X.part2, X.part3 …), итог — строка «[loop] серия: …».
ARGS=("$@")
OUT=""
for (( i = 0; i < ${#ARGS[@]}; i++ )); do
    [[ "${ARGS[i]}" == "--out" ]] && OUT="${ARGS[i+1]:-}"
done
rc=0
part=1
first=1
used=0
while :; do
    extra=()
    if (( RESTARTS > 0 )); then
        extra=(--stop-on-fail --first "$first")
        [[ -n "$OUT" && $part -gt 1 ]] && extra+=(--out "$OUT.part$part")
    fi
    rc=0
    python3 "$SCRIPT_DIR/worm_episodes.py" "${ARGS[@]}" "${extra[@]}" || rc=$?
    keep_log
    (( rc == 4 && RESTARTS > 0 )) || break
    report="$OUT"; (( part > 1 )) && report="$OUT.part$part"
    stopped="$(sed -n 's/^stopped_at_episode: *//p' "$report" 2>/dev/null | head -1)"
    if [[ ! "$stopped" =~ ^[0-9]+$ ]]; then
        echo "[loop] «не готов», но номер эпизода в отчёте не найден ($report) — перезапуск невозможен" >&2
        break
    fi
    if (( used >= RESTARTS )); then
        echo "[loop] «не готов» на эпизоде $stopped, перезапуски исчерпаны ($RESTARTS)" >&2
        break
    fi
    used=$(( used + 1 )); part=$(( part + 1 )); first="$stopped"
    echo "[loop] «не готов» на эпизоде $stopped → перезапуск стенда $used/$RESTARTS, продолжаю с эпизода $first"
    bash "$SCRIPT_DIR/kill_sim_stack.sh" -s "$SESSION" || true
    sleep 3
    start_stand
done
(( RESTARTS > 0 )) && echo "[loop] серия: частей $part, перезапусков стенда $used, код последней части $rc"
exit "$rc"
