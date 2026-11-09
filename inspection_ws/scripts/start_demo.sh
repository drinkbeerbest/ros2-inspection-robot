#!/bin/bash

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/.cache/inspection_ws/install/setup.bash"

export ROS_LOG_DIR="$HOME/.cache/ros_log"
export PYTHONDONTWRITEBYTECODE=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.cache/fastdds_udp.xml"

if [ "$#" -eq 0 ]; then
  set -- strategy:=learned gui:=true rviz:=true
fi

bash "$ROOT/scripts/stop_all.sh"

LOG_DIR="$ROOT/results/raw/demo_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

exec ros2 launch inspection_bringup inspection.launch.py \
  log_dir:="$LOG_DIR" goal_timeout:=150.0 "$@"
