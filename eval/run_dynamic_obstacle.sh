#!/usr/bin/env bash
# First run without recording. Use "record" only after flight_check.json passes.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:?output directory required}"
MODE="${2:-check}"
if [[ "$MODE" == record ]]; then
  VERIFIED="${3:?recording requires a passed flight_check.json}"
  python3 -c 'import json,sys; assert json.load(open(sys.argv[1])).get("passed") is True, "Flight check must pass before recording"' "$VERIFIED"
elif [[ "$MODE" != check ]]; then
  echo "Mode must be check or record" >&2
  exit 2
fi
mkdir -p "$OUT/gazebo"
OUT="$(cd "$OUT" && pwd)"
if [[ -e "$OUT/flight_check.json" ]]; then
  echo "Use a fresh output directory to preserve previous evidence." >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh 2>/dev/null || true
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
export ROS_DOMAIN_ID=188
export GAZEBO_MASTER_URI=http://127.0.0.1:11588
export GAZEBO_MODEL_DATABASE_URI=http://127.0.0.1:9
export GAZEBO_MODEL_PATH="$HOME/.gazebo/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_LOG_PATH="$OUT/gazebo"
export WAYPOINTS_FILE="" LOCAL_PLANNER_MODE=multistep LOCAL_PLANNER_HORIZON=2
export LOCAL_PLANNER_LOG="$OUT/planner.jsonl"
export LANDING_TARGET_X=150 LANDING_TARGET_Y=0 ENABLE_INTRUDER_DEMO=0 SAVE_FRAMES=0
export ROS_LOG_DIR="$OUT/ros"
PIDS=()
cleanup(){
  if ((${#PIDS[@]})); then kill "${PIDS[@]}" 2>/dev/null || true; wait "${PIDS[@]}" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$ROOT/worlds/residential_delivery.world" >"$OUT/gazebo.log" 2>&1 &
PIDS+=("$!")
python3 "$ROOT/eval/camera_stream_guard.py" --timeout 80 >"$OUT/camera.log" 2>&1 &
PIDS+=("$!")
for _ in $(seq 1 85); do
  rg -q CAMERA_STREAMS_READY "$OUT/camera.log" && break
  kill -0 "${PIDS[0]}"; kill -0 "${PIDS[1]}"
  sleep 1
done
rg -q CAMERA_STREAMS_READY "$OUT/camera.log"
(source "$HOME/venv_ros/bin/activate"; cd "$ROOT"; exec python3 landing_detector.py) >"$OUT/landing.log" 2>&1 &
PIDS+=("$!")
for _ in $(seq 1 100); do
  rg -q '준비 완료' "$OUT/landing.log" && break
  kill -0 "${PIDS[2]}"
  sleep 1
done
rg -q '준비 완료' "$OUT/landing.log"
python3 "$ROOT/dashboard/dashboard_server.py" --port 18081 >"$OUT/dashboard.log" 2>&1 &
PIDS+=("$!")
sleep 2
if [[ "$MODE" == record ]]; then
  "$HOME/venv_ros/bin/python" "$ROOT/eval/record_autonomous_delivery.py" --out "$OUT/dynamic_obstacle_delivery.mp4" --destination "Live obstacle injection / H2" --timeout 220 --fps 15 >"$OUT/recorder.log" 2>&1 &
  RECORD_PID=$!
  PIDS+=("$RECORD_PID")
fi
(cd "$ROOT"; exec python3 mission_controller.py) >"$OUT/mission.log" 2>&1 &
PIDS+=("$!")
python3 "$ROOT/eval/check_dynamic_obstacle.py" --out "$OUT" --timeout 210 >"$OUT/check.log" 2>&1
python3 "$ROOT/eval/audit_full_flight.py" "$OUT" >"$OUT/full_audit.log"
if [[ "$MODE" == record ]]; then
  wait "$RECORD_PID"
  ffprobe -v error -show_entries format=duration,size -show_entries stream=width,height,r_frame_rate -of json "$OUT/dynamic_obstacle_delivery.mp4" >"$OUT/video_probe.json"
  ffmpeg -v error -i "$OUT/dynamic_obstacle_delivery.mp4" -f null - 2>"$OUT/video_decode.log"
fi
python3 "$ROOT/eval/summarize_planner_log.py" "$OUT/planner.jsonl" --world "$OUT/audit_world.world" --json "$OUT/planner_summary.json" --markdown "$OUT/planner_summary.md" >"$OUT/summary.log"
echo "PASS: $OUT/flight_check.json"
