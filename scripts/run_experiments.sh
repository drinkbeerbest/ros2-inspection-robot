#!/bin/bash
set -e

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  source "$HOME/ros2_ws/install/setup.bash"
fi
if [ -f "$ROOT/install/setup.bash" ]; then
  source "$ROOT/install/setup.bash"
elif [ -f "$HOME/.cache/inspection_ws/install/setup.bash" ]; then
  source "$HOME/.cache/inspection_ws/install/setup.bash"
fi
export ROS_LOG_DIR="$HOME/.cache/ros_log"
export PYTHONDONTWRITEBYTECODE=1

RAW="$ROOT/results/lab_experiments"
mkdir -p "$RAW"

LAUNCH_PREFIX=()
if [ -z "${DISPLAY:-}" ] && command -v xvfb-run >/dev/null 2>&1; then
  export LIBGL_ALWAYS_SOFTWARE=1
  LAUNCH_PREFIX=(xvfb-run -a)
fi

run_one() {
  local tag="$1"
  shift
  echo "=== Running $tag ($*) ==="
  bash "$ROOT/scripts/stop_all.sh"
  rm -rf "$RAW/$tag"
  mkdir -p "$RAW/$tag"
  "${LAUNCH_PREFIX[@]}" ros2 launch inspection_bringup lab_inspection.launch.py \
    log_dir:="$RAW/$tag" gui:=false rviz:=false "$@" \
    > "$RAW/$tag/launch.out" 2>&1 &
  local i
  for i in $(seq 1 120); do
    if ls "$RAW/$tag"/*_summary.json >/dev/null 2>&1; then
      echo "=== Finished $tag ==="
      break
    fi
    sleep 5
  done
  sleep 3
  bash "$ROOT/scripts/stop_all.sh"
}

run_one fixed_crossing scenario:=crossing strategy:=fixed
run_one rule_crossing scenario:=crossing strategy:=rule
run_one learned_crossing scenario:=crossing strategy:=learned

run_one fixed_maintenance scenario:=maintenance strategy:=fixed
run_one rule_maintenance scenario:=maintenance strategy:=rule
run_one learned_maintenance scenario:=maintenance strategy:=learned
