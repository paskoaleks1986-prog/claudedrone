#!/usr/bin/env bash
# Стенд worm одной командой — для процесса обучения (G-1, TASK-175).
#
#   worm_stand.sh up|restart [-w МИР] [--gui]   поднять (restart — сперва погасить) и дождаться,
#                                               пока узел сброса и дальномеры отвечают
#   worm_stand.sh down                          погасить
#   worm_stand.sh status                        0 — стенд отвечает, 1 — нет
#
# Код возврата up/restart: 0 — стенд готов принимать сброс; 1 — не поднялся за WORM_STAND_WAIT с
# (по умолчанию 240). «Готов» здесь — узлы отвечают; годен ли сброс, скажет /worm/episode_ready.
# При «не готов» от сброса процесс обучения зовёт `worm_stand.sh restart` и повторяет сброс.
set -uo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(dirname "$SCRIPT_DIR")"
SESSION="${WORM_STAND_SESSION:-worm}"
WAIT="${WORM_STAND_WAIT:-240}"
cmd="${1:-}"; shift || true
ARGS=(--headless)
while [[ $# -gt 0 ]]; do
    case "$1" in
        -w) ARGS+=(-w "${2:?-w МИР}"); shift 2 ;;
        --gui) ARGS=("${ARGS[@]/--headless/--gui}"); shift ;;
        *) echo "worm_stand.sh: неизвестный аргумент $1" >&2; exit 2 ;;
    esac
done
ros_env() {
    set +u
    source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
    source "$SIM_DIR/install/setup.bash"
    set -u
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
    export ROS_AUTOMATIC_DISCOVERY_RANGE="${STAND_DISCOVERY_RANGE:-LOCALHOST}"
}
alive() {
    ros2 node list 2>/dev/null | grep -q "worm_reset_node" \
        && timeout 6 ros2 topic echo --once /worm/tof >/dev/null 2>&1 \
        && timeout 6 ros2 topic echo --once /mavros/state >/dev/null 2>&1
}
down() { bash "$SCRIPT_DIR/kill_sim_stack.sh" -s "$SESSION" >/dev/null 2>&1 || true; }
up() {
    bash "$SCRIPT_DIR/launch.sh" -s "$SESSION" -d -log --worm "${ARGS[@]}" || return 1
    ros_env
    local t0=$SECONDS
    while (( SECONDS - t0 < WAIT )); do
        alive && { echo "[worm_stand] стенд отвечает через $(( SECONDS - t0 )) с"; return 0; }
        sleep 3
    done
    echo "[worm_stand] стенд не поднялся за $WAIT с" >&2
    return 1
}
case "$cmd" in
    up)      up ;;
    restart) down; sleep 3; up ;;
    down)    down ;;
    status)  ros_env; alive ;;
    *) sed -n '2,12p' "${BASH_SOURCE[0]}" >&2; exit 2 ;;
esac
