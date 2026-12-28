#!/usr/bin/env bash
# worm_show.sh — показ полёта в Gazebo С ОКНОМ одной командой (слово Aleks 2026-12-28).
#
#   worm_show.sh [--keep] [--video ФАЙЛ.mp4] [--pilot 'команда раннера'] [--pilot-log ФАЙЛ.csv]
#                [--camera 'x y z yaw pitch']
#                [ПЛАН.yaml]
#
# Что делает:
#   1. поднимает стенд --worm с окном Gazebo (если стенд worm уже поднят этим же владельцем —
#      использует его);
#   2. ставит камеру окна на угол службой Gazebo (/gui/move_to/pose) — без мыши и клавиатуры;
#   3. --video: пишет ОКНО Gazebo по его идентификатору (не область экрана) в файл;
#   4. --pilot: запускает внешнего пилота (раннер) рядом со стендом, в окружении стенда;
#      --pilot-log: файл, который пилот пишет своим --log, — копируется в каталог записи как
#      stand_runner.csv;
#   5. гонит план эпизодов (по умолчанию worm_plans/show1_external.yaml: дрон на полу у угла,
#      управляет внешний пилот); запись эпизода — как у любой серии стенда;
#   6. гасит СВОЙ стенд (--keep — оставить).
#
# Проверка цепочки без раннера: worm_show.sh worm_plans/show1_check.yaml
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(dirname "$SCRIPT_DIR")"
SESSION=worm
KEEP=0
VIDEO=""
PILOT=""
# камера: в 2.2 м от точки старта показа 1, смотрит в юго-западный угол indoor_room
CAMERA="-5.6 -2.9 1.6 -2.453 0.349"
PLAN="$SCRIPT_DIR/worm_plans/show1_external.yaml"
while (( $# )); do
    case "$1" in
        --keep)   KEEP=1; shift ;;
        --video)  VIDEO="${2:?--video ФАЙЛ}"; shift 2 ;;
        --pilot)  PILOT="${2:?--pilot 'команда'}"; shift 2 ;;
        --pilot-log) PILOT_LOG="${2:?--pilot-log ФАЙЛ.csv}"; shift 2 ;;
        --camera) CAMERA="${2:?--camera 'x y z yaw pitch'}"; shift 2 ;;
        -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
        *)        PLAN="$1"; shift ;;
    esac
done
[[ -f "$PLAN" ]] || PLAN="$SCRIPT_DIR/$PLAN"
[[ -f "$PLAN" ]] || { echo "worm_show: план не найден: $PLAN" >&2; exit 2; }

export GZ_PARTITION="${GZ_PARTITION:-sim}"
LOG_DIR="${LOG_DIR:-/data/drone_media/sim/_runtime_logs}"
REC_ROOT="${DRONE_MEDIA_ROOT:-/data/drone_media}/sim/worm_records"

if tmux -L "stand-$SESSION" has-session -t "$SESSION" 2>/dev/null; then
    echo "[show] стенд $SESSION уже поднят — использую его"
else
    bash "$SCRIPT_DIR/launch.sh" -s "$SESSION" -d -log --worm --gui
fi

VIDEO_PID=""
PILOT_PID=""
cleanup() {
    [[ -n "$PILOT_PID" ]] && kill "$PILOT_PID" 2>/dev/null || true
    if [[ -n "$VIDEO_PID" ]]; then
        kill -INT "$VIDEO_PID" 2>/dev/null || true      # ffmpeg дописывает файл по SIGINT
        wait "$VIDEO_PID" 2>/dev/null || true
        echo "[show] видео: $VIDEO"
    fi
    (( KEEP )) || bash "$SCRIPT_DIR/kill_sim_stack.sh" -s "$SESSION" || true
}
trap cleanup EXIT

# ── камера окна: ждём службу окна Gazebo, ставим позу ──
read -r cx cy cz cyaw cpitch <<<"$CAMERA"
QUAT=$(python3 -c "
import math, sys
p, y = float(sys.argv[1]), float(sys.argv[2])
cp, sp, cy, sy = math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
print(f'x: {-sp * sy:.6f} y: {sp * cy:.6f} z: {cp * sy:.6f} w: {cp * cy:.6f}')" "$cpitch" "$cyaw")
# списки — в переменную: grep -q / awk exit в конвейере при pipefail дают 141 (SIGPIPE)
have_gui() { local l; l="$(gz service -l 2>/dev/null || true)"; grep -qx "/gui/move_to/pose" <<<"$l"; }
for _ in $(seq 1 90); do
    have_gui && break
    sleep 2
done
if have_gui; then
    sleep 3                                              # окну нужно дорисовать сцену
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean \
        --timeout 3000 --req "pose: {position: {x: $cx y: $cy z: $cz} orientation: {$QUAT}}" \
        >/dev/null 2>&1 || true
    echo "[show] камера окна: $CAMERA"
else
    echo "[show] ВНИМАНИЕ: окна Gazebo нет (службы /gui/move_to/pose) — стенд headless?" >&2
fi

# ── видео: окно Gazebo по идентификатору ──
if [[ -n "$VIDEO" ]]; then
    TREE="$(xwininfo -root -tree 2>/dev/null || true)"
    WID=$(awk '/"Gazebo Sim"/ && !f {print $1; f=1}' <<<"$TREE")
    if [[ -n "$WID" ]]; then
        mkdir -p "$(dirname "$VIDEO")"
        ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 20 -window_id "$WID" -i "${DISPLAY:-:0}" \
            -c:v libx264 -preset veryfast -pix_fmt yuv420p "$VIDEO" </dev/null &
        VIDEO_PID=$!
        echo "[show] запись окна $WID → $VIDEO"
    else
        echo "[show] ВНИМАНИЕ: окно «Gazebo Sim» не найдено — видео не пишется" >&2
    fi
fi

set +u
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "$SIM_DIR/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${STAND_DISCOVERY_RANGE:-LOCALHOST}"

if [[ -n "$PILOT" ]]; then
    mkdir -p "$LOG_DIR"
    bash -c "$PILOT" >"$LOG_DIR/$SESSION-pilot.log" 2>&1 &
    PILOT_PID=$!
    echo "[show] внешний пилот: $PILOT (лог $LOG_DIR/$SESSION-pilot.log)"
fi

rc=0
OUT="$LOG_DIR/$SESSION-show.yaml"
python3 "$SCRIPT_DIR/worm_episodes.py" --plan "$PLAN" --no-land --out "$OUT" || rc=$?
LAST="$(ls -dt "$REC_ROOT"/*/ 2>/dev/null | head -1)"
if [[ -n "$LAST" ]]; then
    cp "$OUT" "${LAST%/}/show.yaml" 2>/dev/null || true
    [[ -f "$LOG_DIR/$SESSION-krot.log" ]] && cp "$LOG_DIR/$SESSION-krot.log" "${LAST%/}/stand-krot.log" || true
    [[ -f "$LOG_DIR/$SESSION-pilot.log" ]] && cp "$LOG_DIR/$SESSION-pilot.log" "${LAST%/}/pilot.log" || true
    # лог самого пилота (что видел и что скомандовал) — рядом с записью, под постоянным именем:
    # по нему просмотрщик находит лог к записи (interface, hiha #587)
    if [[ -n "${PILOT_LOG:-}" ]]; then
        for _ in $(seq 20); do                       # пилот дописывает файл на выходе: ждём до 10 с
            [[ -n "${PILOT_PID:-}" ]] && kill -0 "$PILOT_PID" 2>/dev/null || break
            sleep 0.5
        done
        [[ -f "$PILOT_LOG" ]] && cp "$PILOT_LOG" "${LAST%/}/stand_runner.csv" \
            || echo "[show] лог пилота не найден: $PILOT_LOG" >&2
    fi
    echo "[show] записи: $LAST"
fi
exit "$rc"
