#!/usr/bin/env bash
# Repeat H1/H2/H3 at three initial lateral offsets in the same blocked corridor.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$ROOT/docs/results/path_planning_20261006}"
DURATION="${2:-45}"
mkdir -p "$OUT"
for horizon in 1 2 3; do
  for start_y in -3 0 3; do
    label="m3"
    [[ "$start_y" == "0" ]] && label="0"
    [[ "$start_y" == "3" ]] && label="p3"
    run="$OUT/h${horizon}_y${label}"
    echo "[matrix] horizon=$horizon start_y=$start_y"
    completed=0
    for attempt in 1 2 3; do
      echo "[matrix] attempt=$attempt"
      y_index=0
      [[ "$start_y" == "0" ]] && y_index=1
      [[ "$start_y" == "3" ]] && y_index=2
      trial_index=$((horizon * 20 + y_index * 4 + attempt))
      export PLANNER_GAZEBO_MASTER_URI="http://127.0.0.1:$((11600 + trial_index))"
      export PLANNER_ROS_DOMAIN_ID="$((100 + trial_index))"
      if bash "$ROOT/eval/run_local_planner_gazebo.sh" "$run" "$horizon" "$DURATION" "$start_y"; then
        completed=1
        break
      fi
      sleep 3
    done
    [[ "$completed" == "1" ]] || { echo "trial failed after 3 attempts" >&2; exit 1; }
    sleep 2
  done
done
python3 "$ROOT/eval/summarize_planner_matrix.py" "$OUT"
