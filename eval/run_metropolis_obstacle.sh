#!/usr/bin/env bash
# Requested demo: unchanged user metropolis map, depot -> McDonald's.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:?fresh output directory required}"
MODE="${2:-check}"
EVIDENCE="${VIDEO_EVIDENCE:-0}"
WORLD="$ROOT/worlds/generated/metropolis_seed0.world"
MANIFEST="$ROOT/worlds/generated/metropolis_seed0.waypoints.json"
if [[ "$MODE" == record ]]; then
  VERIFIED="${3:?record requires passed city flight_check.json}"
  python3 -c 'import json,sys; from pathlib import Path; d=json.load(open(sys.argv[1])); a=json.load(open(Path(sys.argv[1]).parent/"full_flight_audit.json")); assert d.get("passed") is True and d.get("world")==sys.argv[2] and a.get("collision_free") is True, "Pass the requested city map and full altitude audit first"' "$VERIFIED" "$WORLD"
elif [[ "$MODE" != check ]]; then exit 2; fi
mkdir -p "$OUT/gazebo"
OUT="$(cd "$OUT" && pwd)"
[[ ! -e "$OUT/flight_check.json" ]] || { echo 'Use a fresh output directory'; exit 2; }
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh 2>/dev/null || true
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
export ROS_DOMAIN_ID=189 GAZEBO_MASTER_URI=http://127.0.0.1:11589
export GAZEBO_MODEL_DATABASE_URI=http://127.0.0.1:9
export GAZEBO_MODEL_PATH="$HOME/.gazebo/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_LOG_PATH="$OUT/gazebo" ROS_LOG_DIR="$OUT/ros"
export LOCAL_PLANNER_MODE=multistep LOCAL_PLANNER_HORIZON="${LOCAL_PLANNER_HORIZON:-2}" LOCAL_PLANNER_LOG="$OUT/planner.jsonl"
export ENABLE_INTRUDER_DEMO=0 SAVE_FRAMES=0 WAIT_FOR_DESTINATION="${DASHBOARD_WAIT_FOR_DESTINATION:-0}"
sha256sum "$WORLD" "$MANIFEST" >"$OUT/map.sha256"
sha256sum "$ROOT/mission_controller.py" "$ROOT/local_path_planner.py" "$ROOT/geometric_global_planner.py" "$ROOT/geometric_rollout_planner.py" "$ROOT/landing_detector.py" "$ROOT/landing_geometry.py" "$ROOT/landing_policy.py" "$ROOT/landing_surface_policy.py" >"$OUT/flight_code.sha256"
python3 "$ROOT/eval/prepare_delivery_route.py" "$MANIFEST" "${VALIDATION_DESTINATION:-mcdonalds_delivery}" "$OUT/delivery_route.json" --world "$WORLD" >"$OUT/destination.json"
read -r TARGET_X TARGET_Y SURFACE_Z < <(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(*d["target_xy"],d["surface_z_m"])' "$OUT/delivery_route.json")
export WAYPOINTS_FILE="$OUT/delivery_route.json" LANDING_TARGET_X="$TARGET_X" LANDING_TARGET_Y="$TARGET_Y"
export LANDING_SURFACE_Z="$SURFACE_Z" GLOBAL_PLANNER_WORLD="$WORLD"
export LOCAL_PLANNER_ALGORITHM="${LOCAL_PLANNER_ALGORITHM:-velocity_rollout}"
export LANDING_ORIGIN_CLEARANCE="${LANDING_ORIGIN_CLEARANCE:-0.35}"
python3 -c 'import json,os; from dataclasses import asdict; from local_path_planner import PlannerConfig; d=json.loads(os.environ.get("LOCAL_PLANNER_CONFIG_JSON","{}")); d.setdefault("horizon",int(os.environ["LOCAL_PLANNER_HORIZON"])); print(json.dumps(asdict(PlannerConfig(**d)),indent=2))' >"$OUT/planner_config.json"
PIDS=()
cleanup(){ if ((${#PIDS[@]})); then kill "${PIDS[@]}" 2>/dev/null || true; wait "${PIDS[@]}" 2>/dev/null || true; fi; }
trap cleanup EXIT
trap 'exit 130' INT TERM
if [[ "${VALIDATION_DOWN_DEPTH_FAILURE:-0}" == 1 ]]; then
  python3 "$ROOT/eval/depth_fault_relay.py" "$OUT/depth_fault_hold.json" --down >"$OUT/depth_fault_relay.log" 2>&1 &
  RELAY_PID=$!; PIDS+=("$RELAY_PID")
elif [[ "${VALIDATION_INJECT_DEPTH_FAILURES:-0}" == 1 ]]; then
  python3 "$ROOT/eval/depth_fault_relay.py" "$OUT/depth_fault_hold.json" >"$OUT/depth_fault_relay.log" 2>&1 &
  RELAY_PID=$!; PIDS+=("$RELAY_PID")
fi
gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$WORLD" >"$OUT/gazebo.log" 2>&1 &
PIDS+=("$!")
if [[ "$EVIDENCE" == 1 ]]; then
  python3 "$ROOT/eval/flight_view_camera.py" >"$OUT/flight_view.log" 2>&1 &
  PIDS+=("$!")
fi
python3 "$ROOT/eval/camera_stream_guard.py" --timeout 100 --start-x -210 --start-y -88 >"$OUT/camera.log" 2>&1 &
PIDS+=("$!")
GUARD_PID=$!
for _ in $(seq 1 105); do
  rg -q CAMERA_STREAMS_READY "$OUT/camera.log" && break
  kill -0 "${PIDS[0]}"; kill -0 "$GUARD_PID"; sleep 1
done
rg -q CAMERA_STREAMS_READY "$OUT/camera.log"
python3 "$ROOT/eval/record_depth_health.py" "$OUT/depth_health.jsonl" >"$OUT/depth_health.log" 2>&1 &
PIDS+=("$!")
if [[ "${VALIDATION_DOWN_DEPTH_FAILURE:-0}" == 1 ]]; then
  (source "$HOME/venv_ros/bin/activate"; cd "$ROOT"; exec python3 landing_detector.py --ros-args -r /drone/down_depth/depth/image_raw:=/drone/down_depth_policy_test) >"$OUT/landing.log" 2>&1 &
else
  (source "$HOME/venv_ros/bin/activate"; cd "$ROOT"; exec python3 landing_detector.py) >"$OUT/landing.log" 2>&1 &
fi
PIDS+=("$!")
DETECTOR_PID=$!
for _ in $(seq 1 100); do
  rg -q '준비 완료' "$OUT/landing.log" && break
  kill -0 "$DETECTOR_PID"; sleep 1
done
rg -q '준비 완료' "$OUT/landing.log"
python3 "$ROOT/dashboard/dashboard_server.py" --manifest "$MANIFEST" --port 18082 >"$OUT/dashboard.log" 2>&1 &
PIDS+=("$!")
sleep 2
if [[ "$MODE" == record ]]; then
  if [[ "$EVIDENCE" == 1 ]]; then
    VIDEO_PATH="$OUT/metropolis_planning_evidence.mp4"
    "$HOME/venv_ros/bin/python" "$ROOT/eval/record_planner_delivery.py" --out "$VIDEO_PATH" --timeout 260 --fps 30 >"$OUT/recorder.log" 2>&1 &
  else
    VIDEO_PATH="$OUT/metropolis_mcdonalds_delivery.mp4"
    "$HOME/venv_ros/bin/python" "$ROOT/eval/record_autonomous_delivery.py" --out "$VIDEO_PATH" --destination "Metropolis / McDonald's / live obstacle" --timeout 260 --fps 15 >"$OUT/recorder.log" 2>&1 &
  fi
  RECORD_PID=$!; PIDS+=("$RECORD_PID")
  if [[ "$EVIDENCE" == 1 ]]; then
    for _ in $(seq 1 30); do
      rg -q EVIDENCE_RECORDER_READY "$OUT/recorder.log" && break
      kill -0 "$RECORD_PID"; sleep 1
    done
    rg -q EVIDENCE_RECORDER_READY "$OUT/recorder.log"
  fi
fi
if [[ "${VALIDATION_INJECT_DEPTH_FAILURES:-0}" == 1 ]]; then
  (cd "$ROOT"; exec python3 mission_controller.py --ros-args -r /drone/front_depth/depth/image_raw:=/drone/front_depth_policy_test) >"$OUT/mission.log" 2>&1 &
else
  (cd "$ROOT"; exec python3 mission_controller.py) >"$OUT/mission.log" 2>&1 &
fi
PIDS+=("$!")
set +e
python3 "$ROOT/eval/check_dynamic_obstacle.py" --out "$OUT" --base http://127.0.0.1:18082 --world "$WORLD" --target-x "$TARGET_X" --target-y "$TARGET_Y" --timeout 240 --obstacle-ahead "${VALIDATION_OBSTACLE_AHEAD:-22}" --obstacle-lateral "${VALIDATION_OBSTACLE_LATERAL:-0}" --arrival-tolerance "${VALIDATION_ARRIVAL_TOLERANCE:-10}" >"$OUT/check.log" 2>&1
CHECK_STATUS=$?
python3 "$ROOT/eval/audit_full_flight.py" "$OUT" >"$OUT/full_audit.log"
AUDIT_STATUS=$?
FAULT_STATUS=0
if [[ "${VALIDATION_INJECT_DEPTH_FAILURES:-0}" == 1 || "${VALIDATION_DOWN_DEPTH_FAILURE:-0}" == 1 ]]; then
  wait "$RELAY_PID"
  FAULT_STATUS=$?
fi
set -e
if [[ -f "$OUT/flight_check.json" && -f "$OUT/full_flight_audit.json" ]]; then
  python3 "$ROOT/eval/summarize_flight_run.py" "$OUT" >"$OUT/result.log"
fi
if ((CHECK_STATUS != 0 || AUDIT_STATUS != 0 || FAULT_STATUS != 0)); then
  echo "FAIL: flight=$CHECK_STATUS audit=$AUDIT_STATUS faults=$FAULT_STATUS; evidence retained in $OUT"
  exit 1
fi
if [[ "$MODE" == record ]]; then
  wait "$RECORD_PID"
  ffprobe -v error -show_entries format=duration,size -show_entries stream=width,height,r_frame_rate -of json "$VIDEO_PATH" >"$OUT/video_probe.json"
  ffmpeg -v error -i "$VIDEO_PATH" -f null - 2>"$OUT/video_decode.log"
fi
python3 "$ROOT/eval/summarize_planner_log.py" "$OUT/planner.jsonl" --world "$OUT/audit_world.world" --json "$OUT/planner_summary.json" --markdown "$OUT/planner_summary.md" >"$OUT/summary.log"
sha256sum -c "$OUT/map.sha256" >"$OUT/map_unchanged.log"
echo "PASS: $OUT/flight_check.json"
