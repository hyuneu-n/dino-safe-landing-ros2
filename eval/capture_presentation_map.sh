#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export GAZEBO_MASTER_URI=http://127.0.0.1:11478
export ROS_DOMAIN_ID=178
export GAZEBO_MODEL_DATABASE_URI=http://127.0.0.1:9
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
TASK_ROOT=/home/hyuneun/safe_landing
MAP_OUT="$TASK_ROOT/artifacts/presentation_overhead_20261014"
mkdir -p "$MAP_OUT"
python3 "$TASK_ROOT/eval/capture_presentation_map.py" --out "$MAP_OUT" --prepare
gzserver --verbose -s libgazebo_ros_init.so -s libgazebo_ros_factory.so "$MAP_OUT/overhead.world" > "$MAP_OUT/gazebo.log" 2>&1 &
MAP_SERVER_PID=$!
cleanup(){
  kill "$MAP_SERVER_PID" 2>/dev/null || true
  for ((attempt=0; attempt<10; attempt++)); do
    kill -0 "$MAP_SERVER_PID" 2>/dev/null || break
    sleep 1
  done
  kill -KILL "$MAP_SERVER_PID" 2>/dev/null || true
  wait "$MAP_SERVER_PID" 2>/dev/null || true
}
trap cleanup EXIT
timeout 180 /home/hyuneun/venv_ros/bin/python "$TASK_ROOT/eval/capture_presentation_map.py" --out "$MAP_OUT" > "$MAP_OUT/capture.log" 2>&1
