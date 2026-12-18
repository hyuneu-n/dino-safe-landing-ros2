#!/usr/bin/env bash
# Research-PC local demo: real sensors, no public hosting or deployment.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)";cd "$ROOT"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh 2>/dev/null || true
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
PORT="${DASHBOARD_PORT:-8080}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-193}" GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11593}"
export GAZEBO_MODEL_DATABASE_URI=http://127.0.0.1:9 GAZEBO_MODEL_PATH="$HOME/.gazebo/models:${GAZEBO_MODEL_PATH:-}"
export GROUND_ONLY_MODE=1 WAIT_FOR_DESTINATION=1 ENABLE_INTRUDER_DEMO=0 SAVE_FRAMES=0
export GLOBAL_PLANNER_WORLD="$ROOT/worlds/generated/metropolis_seed0.world"
export MISSION_START_X=-210 MISSION_START_Y=-88 LANDING_TARGET_X=172 LANDING_TARGET_Y=68 LANDING_SURFACE_Z=0 LANDING_ORIGIN_CLEARANCE=.35
export LANDING_GOAL_RADIUS_M=6.0
export LOCAL_PLANNER_ALGORITHM=velocity_rollout LOCAL_PLANNER_HORIZON=2
python3 - "$PORT" "$GAZEBO_MASTER_URI" <<'PY'
import socket,sys,time
from urllib.parse import urlparse
u=urlparse(sys.argv[2])
ports=(int(sys.argv[1]),u.port)
for attempt in range(25):
 busy=[]
 for port in ports:
  with socket.socket() as sock:
   sock.settimeout(.2)
   if sock.connect_ex(('127.0.0.1',port))==0:busy.append(port)
 if not busy:break
 time.sleep(1)
else:raise SystemExit(f'Ports {busy} remain occupied; preserve their processes.')
PY
RUN="$ROOT/artifacts/dashboard_light_20261103/demo_$(date +%Y%m%d_%H%M%S)";mkdir -p "$RUN"
export WAYPOINTS_FILE="$RUN/delivery_route.json" GAZEBO_LOG_PATH="$RUN/gazebo" ROS_LOG_DIR="$RUN/ros"
export LOCAL_PLANNER_LOG="$RUN/planner.jsonl"
python3 eval/prepare_delivery_route.py worlds/generated/metropolis_seed0.waypoints.json mcdonalds_delivery "$WAYPOINTS_FILE" --world "$GLOBAL_PLANNER_WORLD" > "$RUN/route.log"
PIDS=();cleanup(){ if ((${#PIDS[@]}));then kill "${PIDS[@]}" 2>/dev/null || true;wait "${PIDS[@]}" 2>/dev/null || true;fi; };trap cleanup EXIT;trap 'exit 130' INT TERM
gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$GLOBAL_PLANNER_WORLD" > "$RUN/gazebo.log" 2>&1 & PIDS+=("$!")
python3 eval/camera_stream_guard.py --timeout 100 --start-x -210 --start-y -88 > "$RUN/camera_guard.log" 2>&1 & PIDS+=("$!")
for _ in $(seq 1 105);do grep -q CAMERA_STREAMS_READY "$RUN/camera_guard.log" && break;kill -0 "${PIDS[0]}";sleep 1;done
grep -q CAMERA_STREAMS_READY "$RUN/camera_guard.log"
"$HOME/venv_ros/bin/python" landing_detector.py > "$RUN/detector.log" 2>&1 & PIDS+=("$!")
for _ in $(seq 1 100);do grep -q '준비 완료' "$RUN/detector.log" && break;kill -0 "${PIDS[2]}";sleep 1;done
grep -q '준비 완료' "$RUN/detector.log"
python3 dashboard/dashboard_server.py --host 127.0.0.1 --port "$PORT" > "$RUN/dashboard.log" 2>&1 & PIDS+=("$!")
python3 mission_controller.py > "$RUN/mission.log" 2>&1 & PIDS+=("$!")
printf '{"launcher_pid":%s,"port":%s,"ros_domain":%s,"run":"%s"}\n' "$$" "$PORT" "$ROS_DOMAIN_ID" "$RUN" > "$ROOT/artifacts/dashboard_light_20261103/demo_running.json"
echo "Ready after sensor connection: http://127.0.0.1:$PORT | log $RUN"
while kill -0 "${PIDS[0]}" 2>/dev/null && kill -0 "${PIDS[2]}" 2>/dev/null && kill -0 "${PIDS[3]}" 2>/dev/null && kill -0 "${PIDS[4]}" 2>/dev/null;do sleep 3;done

