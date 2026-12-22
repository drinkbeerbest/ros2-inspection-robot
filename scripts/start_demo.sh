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

if [ "$#" -eq 0 ]; then
  set -- scenario:=maintenance strategy:=learned gui:=false rviz:=true
fi

bash "$ROOT/scripts/stop_all.sh"

LOG_DIR="$ROOT/results/raw/demo_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

exec ros2 launch inspection_bringup lab_inspection.launch.py \
  log_dir:="$LOG_DIR" "$@"
