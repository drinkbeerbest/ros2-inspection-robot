#!/bin/bash

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/.cache/inspection_ws/install/setup.bash"
export ROS_LOG_DIR="$HOME/.cache/ros_log"

MAP="$ROOT/src/inspection_bringup/maps/inspection_map.yaml"
TASKS="$ROOT/src/inspection_bringup/config/inspection_tasks.yaml"
DATA="$ROOT/results/dataset/nav_dataset.csv"
MODEL="$ROOT/src/inspection_scheduler/models/cost_model.json"
REPORT="$ROOT/src/inspection_scheduler/models/model_report.json"

TRIALS="${1:-16}"

mkdir -p "$(dirname "$DATA")" "$(dirname "$MODEL")"
bash "$ROOT/scripts/stop_all.sh"

ros2 launch inspection_bringup navigation.launch.py gui:=false rviz:=false \
  > "$ROOT/results/dataset/navigation.out" 2>&1 &
sleep 22

ros2 run inspection_scheduler collect_dataset --ros-args \
  -p map_yaml:="$MAP" \
  -p output_csv:="$DATA" \
  -p task_config:="$TASKS" \
  -p trials:="$TRIALS" \
  -p timeout:=70.0 \
  -p obstacle_prob:=0.45

bash "$ROOT/scripts/stop_all.sh"
sleep 2

python3 "$ROOT/src/inspection_scheduler/inspection_scheduler/train_model.py" \
  --csv "$DATA" --out "$MODEL" --report "$REPORT"

cd "$HOME/.cache/inspection_ws" && colcon build --packages-select inspection_scheduler
