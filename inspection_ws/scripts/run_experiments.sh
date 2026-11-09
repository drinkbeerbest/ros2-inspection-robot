#!/bin/bash

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/.cache/inspection_ws/install/setup.bash"
export ROS_LOG_DIR="$HOME/.cache/ros_log"

RAW="$ROOT/results/raw"
mkdir -p "$RAW"

run_one() {
  local tag="$1"
  shift
  bash "$ROOT/scripts/stop_all.sh"
  rm -rf "$RAW/$tag"
  mkdir -p "$RAW/$tag"
  ros2 launch inspection_bringup inspection.launch.py \
    log_dir:="$RAW/$tag" gui:=false rviz:=false "$@" \
    > "$RAW/$tag/launch.out" 2>&1 &
  local i
  for i in $(seq 1 100); do
    if ls "$RAW/$tag"/*_summary.json >/dev/null 2>&1; then
      break
    fi
    sleep 5
  done
  sleep 3
  bash "$ROOT/scripts/stop_all.sh"
}

run_one fixed_s1 strategy:=fixed goal_timeout:=90.0 auto_block_task:=B auto_block_name:=door_b auto_clear_after:=45
run_one rule_s1 strategy:=rule goal_timeout:=90.0 auto_block_task:=B auto_block_name:=door_b auto_clear_after:=45
run_one learned_s1 strategy:=learned goal_timeout:=90.0 auto_block_task:=B auto_block_name:=door_b auto_clear_after:=45

run_one fixed_s2 strategy:=fixed goal_timeout:=150.0 auto_block_at:=15.0 auto_block_name:=door_a auto_clear_at:=180.0
run_one rule_s2 strategy:=rule goal_timeout:=150.0 auto_block_at:=15.0 auto_block_name:=door_a auto_clear_at:=180.0
run_one learned_s2 strategy:=learned goal_timeout:=150.0 auto_block_at:=15.0 auto_block_name:=door_a auto_clear_at:=180.0

python3 "$ROOT/src/inspection_scheduler/inspection_scheduler/plot_results.py" \
  --dir "$RAW" --out "$ROOT/results/comparison.png" || true
