#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:?fresh output path}"
[[ ! -e "$OUT" ]] || { echo 'Use a new directory'; exit 2; }
mkdir -p "$OUT"; OUT="$(cd "$OUT" && pwd)"; cd "$ROOT"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh 2>/dev/null || true
export ROS_DOMAIN_ID=192 GAZEBO_MASTER_URI=http://127.0.0.1:11589
export GAZEBO_MODEL_DATABASE_URI=http://127.0.0.1:9
export GAZEBO_MODEL_PATH="$HOME/.gazebo/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_LOG_PATH="$OUT/gazebo" ROS_LOG_DIR="$OUT/ros" SAVE_FRAMES=0
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
python3 - <<'PROBE'
import socket
for port in (11589,18092):
    with socket.socket() as s:
        s.settimeout(.2)
        if s.connect_ex(('127.0.0.1',port))==0:raise SystemExit(f'Existing port {port}; preserve its processes')
PROBE
WORLD="$ROOT/worlds/generated/metropolis_seed0.world"
sha256sum "$WORLD" > "$OUT/map.sha256"
PIDS=()
cleanup(){ if ((${#PIDS[@]})); then kill "${PIDS[@]}" 2>/dev/null || true; wait "${PIDS[@]}" 2>/dev/null || true; fi; }
trap cleanup EXIT
trap 'exit 130' INT TERM
gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$WORLD" >"$OUT/gazebo.log" 2>&1 & PIDS+=("$!")
python3 eval/camera_stream_guard.py --timeout 100 --start-x -210 --start-y -88 >"$OUT/camera.log" 2>&1 & PIDS+=("$!")
for _ in $(seq 1 105); do
  grep -q CAMERA_STREAMS_READY "$OUT/camera.log" && break
  kill -0 "${PIDS[0]}"; sleep 1
done
grep -q CAMERA_STREAMS_READY "$OUT/camera.log"
"$HOME/venv_ros/bin/python" landing_detector.py >"$OUT/detector.log" 2>&1 & DETECTOR_PID=$!; PIDS+=("$DETECTOR_PID")
python3 dashboard/dashboard_server.py --port 18092 >"$OUT/dashboard.log" 2>&1 & PIDS+=("$!")
PYTHONPATH="$HOME/.cache/safe_landing_browser_deps${PYTHONPATH:+:$PYTHONPATH}" python3 eval/check_dashboard_camera_live.py "$OUT" --detector-pid "$DETECTOR_PID" >"$OUT/camera_browser.log" 2>&1 &
CHECK_PID=$!; PIDS+=("$CHECK_PID")
while kill -0 "$CHECK_PID" 2>/dev/null; do
  printf '# 마지막 실제 센서 검사\n\n- 진행: 실제 DINO overlay 수신/시각/단절/재시작 검증 (정지, 비행 아님)\n- PID: Gazebo %s, Detector %s, Dashboard %s, Checker %s (실행 namespace 기준)\n- 로그: %s/camera_browser.log\n- 학교 녹화는 campus_record_v2/validation_summary.json 합격, 영상 디코딩 종료0\n' "${PIDS[0]}" "$DETECTOR_PID" "${PIDS[3]}" "$CHECK_PID" "$OUT" > "$ROOT/artifacts/dashboard_finalization_20261102/progress.md"
  sleep 5
done
wait "$CHECK_PID"
sha256sum -c "$OUT/map.sha256" >"$OUT/map_unchanged.log"
