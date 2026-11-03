#!/usr/bin/env bash
# Connected metropolis; world = environment preview, norviz = mission without RViz.
# bash run_city_demo.sh [seed] [world|norviz]
set -eo pipefail
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh 2>/dev/null || true
SL="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SEED="${1:-0}"
MODE="${2:-demo}"
[[ "$SEED" == 0 ]] || { echo "사용자 비행 데모는 기존 metropolis_seed0 맵만 사용합니다."; exit 2; }
export GAZEBO_MODEL_DATABASE_URI="http://127.0.0.1:9"
export GAZEBO_MODEL_PATH="$HOME/.gazebo/models:${GAZEBO_MODEL_PATH:-}"
mkdir -p "$SL/logs" "$SL/frames" "$SL/worlds/generated"
export GAZEBO_LOG_PATH="${GAZEBO_LOG_PATH:-$SL/logs/gazebo}"
mkdir -p "$GAZEBO_LOG_PATH"
TS=$(date +%Y%m%d_%H%M%S)
LOG="$SL/logs/city_$TS.log"
WORLD="$SL/worlds/generated/metropolis_seed${SEED}.world"
MANIFEST="$SL/worlds/generated/metropolis_seed${SEED}.waypoints.json"
[[ -f "$WORLD" && -f "$MANIFEST" ]] || { echo "기존 맵/manifest가 없습니다. 자동 재생성하지 않습니다."; exit 2; }
export GLOBAL_PLANNER_WORLD="$WORLD"
export LOCAL_PLANNER_ALGORITHM="${LOCAL_PLANNER_ALGORITHM:-velocity_rollout}"
export LOCAL_PLANNER_MODE="${LOCAL_PLANNER_MODE:-multistep}"
export LOCAL_PLANNER_HORIZON="${LOCAL_PLANNER_HORIZON:-2}"
export LOCAL_PLANNER_LOG="${LOCAL_PLANNER_LOG:-$SL/logs/planner_$TS.jsonl}"
export FRAMES_DIR="$SL/frames/city_$TS"
mkdir -p "$FRAMES_DIR"
sha256sum "$WORLD" "$MANIFEST" > "$SL/logs/city_${TS}_map.sha256"
if [[ "$MODE" != world ]]; then
  export WAYPOINTS_FILE="$SL/logs/city_${TS}_route.json"
  DESTINATION="${CITY_DESTINATION:-mcdonalds_delivery}"
  python3 "$SL/eval/prepare_delivery_route.py" "$MANIFEST" "$DESTINATION" "$WAYPOINTS_FILE" --world "$WORLD" > "$LOG"
  read -r CITY_TARGET_X CITY_TARGET_Y CITY_SURFACE_Z < <(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(*d["target_xy"],d["surface_z_m"])' "$WAYPOINTS_FILE")
  export LANDING_TARGET_X="$CITY_TARGET_X" LANDING_TARGET_Y="$CITY_TARGET_Y" LANDING_SURFACE_Z="$CITY_SURFACE_Z"
  export LANDING_ORIGIN_CLEARANCE="${LANDING_ORIGIN_CLEARANCE:-0.35}"
fi

# Only processes started by this invocation are stopped on exit.
PIDS=()
cleanup() { if ((${#PIDS[@]})); then kill "${PIDS[@]}" 2>/dev/null || true; fi; }
trap cleanup EXIT
trap 'exit 130' INT TERM
# Check the selected master port, not unrelated validation servers on other ports.
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11345}"
if python3 - "$GAZEBO_MASTER_URI" <<'PROBE'
import socket
import sys
from urllib.parse import urlparse
uri = urlparse(sys.argv[1])
try:
    with socket.create_connection((uri.hostname or "127.0.0.1", uri.port or 11345), timeout=.5):
        pass
except OSError:
    sys.exit(1)
PROBE
then
  echo "Gazebo master가 이미 실행 중입니다: $GAZEBO_MASTER_URI"
  echo "기존 창을 종료하거나 다른 GAZEBO_MASTER_URI / ROS_DOMAIN_ID를 지정하세요."
  exit 1
fi

gazebo --verbose -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$WORLD" >> "$LOG" 2>&1 &
PIDS+=("$!")
echo "도시 미리보기: $WORLD"
echo "로그: $LOG"
if [[ "$MODE" == world ]]; then
  echo "환경만 실행합니다. 도심 · 공장 · 강 · 고가도로 · 산동네, 목적지 22곳."
  wait "${PIDS[0]}"
  exit
fi
sleep 18
kill -0 "${PIDS[0]}" 2>/dev/null || { echo "Gazebo 실행 실패: $LOG"; exit 1; }
( source "$HOME/venv_ros/bin/activate"; cd "$SL"; SAVE_FRAMES=1 exec python3 landing_detector.py ) >> "$LOG" 2>&1 &
PIDS+=("$!")
sleep 4
( cd "$SL"; exec python3 mission_controller.py ) >> "$LOG" 2>&1 &
PIDS+=("$!")
( cd "$SL"; exec python3 frame_saver.py ) >> "$LOG" 2>&1 &
PIDS+=("$!")
if [[ "$MODE" != norviz ]]; then
  rviz2 -d "$SL/demo.rviz" >> "$LOG" 2>&1 &
  PIDS+=("$!")
fi
echo "미션: 기존 도시 · A* 생성 경로 → $DESTINATION. 종료: Ctrl+C"
echo "지역 경로 계획: mode=$LOCAL_PLANNER_MODE horizon=$LOCAL_PLANNER_HORIZON 로그=$LOCAL_PLANNER_LOG"
echo "목적지 좌표와 구역 정보: $WAYPOINTS_FILE"
wait
