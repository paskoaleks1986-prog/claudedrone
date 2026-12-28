#!/usr/bin/env bash
# worm_loop.sh — одной командой: стенд --worm → серия эпизодов → гашение СВОЕГО стенда (B2-1).
#
#   worm_loop.sh [--keep] [-- аргументы worm_episodes.py]
#
# Стенд занят другим владельцем → launch.sh отказывает (exit 3), чужое не трогаем.
# --keep — не гасить стенд после серии. GUI: WORM_LOOP_LAUNCH_ARGS="--gui".
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(dirname "$SCRIPT_DIR")"
SESSION=worm
KEEP=0
[[ "${1:-}" == "--keep" ]] && { KEEP=1; shift; }
[[ "${1:-}" == "--" ]] && shift

# shellcheck disable=SC2086
bash "$SCRIPT_DIR/launch.sh" -s "$SESSION" -d -log --worm ${WORM_LOOP_LAUNCH_ARGS:---headless}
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
rc=0
python3 "$SCRIPT_DIR/worm_episodes.py" "$@" || rc=$?
# лог узлов стенда (сброс, команды, рекордер) — рядом с записями: иначе следующий запуск его
# перезапишет и отказ сброса разобрать нечем (ревью DESKTOP-1 2026-12-28)
REC_ROOT="${DRONE_MEDIA_ROOT:-/data/drone_media}/sim/worm_records"
LAST="$(ls -dt "$REC_ROOT"/*/ 2>/dev/null | head -1)"
LOGF="${LOG_DIR:-/data/drone_media/sim/_runtime_logs}/$SESSION-krot.log"
[[ -n "$LAST" && -f "$LOGF" ]] && cp "$LOGF" "${LAST%/}/stand-krot.log" || true
exit "$rc"
