#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)";cd "$ROOT"
OUT="$ROOT/artifacts/dashboard_light_20261103/live_ground_v2"
[[ ! -e "$OUT" ]] || { echo 'Use a fresh live test directory';exit 2; };mkdir -p "$OUT"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh 2>/dev/null || true
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
export ROS_DOMAIN_ID=194 GAZEBO_MASTER_URI=http://127.0.0.1:11594 GAZEBO_MODEL_DATABASE_URI=http://127.0.0.1:9
export GAZEBO_MODEL_PATH="$HOME/.gazebo/models:${GAZEBO_MODEL_PATH:-}" GAZEBO_LOG_PATH="$OUT/gazebo" ROS_LOG_DIR="$OUT/ros"
export GROUND_ONLY_MODE=1 WAIT_FOR_DESTINATION=1 ENABLE_INTRUDER_DEMO=0 SAVE_FRAMES=0
export GLOBAL_PLANNER_WORLD="$ROOT/worlds/generated/metropolis_seed0.world" WAYPOINTS_FILE="$OUT/delivery_route.json"
export MISSION_START_X=-210 MISSION_START_Y=-88 LANDING_TARGET_X=172 LANDING_TARGET_Y=68 LANDING_SURFACE_Z=0 LANDING_ORIGIN_CLEARANCE=.35
export LOCAL_PLANNER_ALGORITHM=velocity_rollout LOCAL_PLANNER_HORIZON=2 LOCAL_PLANNER_LOG="$OUT/planner.jsonl" CONTROL_LOG="$OUT/control.jsonl"
python3 - <<'PY'
import socket
for port in (11594,18084):
 with socket.socket() as s:
  s.settimeout(.2)
  if s.connect_ex(('127.0.0.1',port))==0:raise SystemExit(f'Port {port} occupied; preserve existing process')
PY
sha256sum "$GLOBAL_PLANNER_WORLD" > "$OUT/map.sha256"
python3 eval/prepare_delivery_route.py worlds/generated/metropolis_seed0.waypoints.json mcdonalds_delivery "$WAYPOINTS_FILE" --world "$GLOBAL_PLANNER_WORLD" > "$OUT/route_preparation.log"
PIDS=();cleanup(){ if ((${#PIDS[@]})); then kill "${PIDS[@]}" 2>/dev/null || true; wait "${PIDS[@]}" 2>/dev/null || true; fi; };trap cleanup EXIT;trap 'exit 130' INT TERM
export GROUND_TEST_OUT="$OUT"
gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$GLOBAL_PLANNER_WORLD" > "$OUT/gazebo.log" 2>&1 & PIDS+=("$!")
python3 eval/camera_stream_guard.py --timeout 100 --start-x -210 --start-y -88 > "$OUT/camera_guard.log" 2>&1 & PIDS+=("$!")
for _ in $(seq 1 105);do grep -q CAMERA_STREAMS_READY "$OUT/camera_guard.log" && break;kill -0 "${PIDS[0]}";sleep 1;done
grep -q CAMERA_STREAMS_READY "$OUT/camera_guard.log"
"$HOME/venv_ros/bin/python" landing_detector.py > "$OUT/detector.log" 2>&1 & PIDS+=("$!")
for _ in $(seq 1 100);do grep -q '준비 완료' "$OUT/detector.log" && break;kill -0 "${PIDS[2]}";sleep 1;done
grep -q '준비 완료' "$OUT/detector.log"
python3 dashboard/dashboard_server.py --port 18084 > "$OUT/dashboard.log" 2>&1 & PIDS+=("$!")
python3 mission_controller.py > "$OUT/mission.log" 2>&1 & PIDS+=("$!")
PYTHONPATH="$HOME/.cache/safe_landing_browser_deps${PYTHONPATH:+:$PYTHONPATH}" python3 eval/check_ground_live.py "$OUT" > "$OUT/live_check.log" 2>&1
sha256sum -c "$OUT/map.sha256" > "$OUT/map_unchanged.log"
