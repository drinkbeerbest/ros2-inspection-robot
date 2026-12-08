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

WORLD="$ROOT/src/inspection_bringup/worlds/lab_inspection.world"
MAP="$ROOT/src/inspection_bringup/maps/lab_inspection.yaml"
TASKS="$ROOT/src/inspection_bringup/config/lab_tasks.yaml"
DATA="$ROOT/results/dataset/lab_nav_dataset.csv"
MODEL="$ROOT/src/inspection_scheduler/models/cost_model.json"
REPORT="$ROOT/src/inspection_scheduler/models/model_report.json"

TRIALS="${1:-30}"

mkdir -p "$(dirname "$DATA")" "$(dirname "$MODEL")"
bash "$ROOT/scripts/stop_all.sh"

LAUNCH_PREFIX=()
if [ -z "${DISPLAY:-}" ] && command -v xvfb-run >/dev/null 2>&1; then
  export LIBGL_ALWAYS_SOFTWARE=1
  LAUNCH_PREFIX=(xvfb-run -a)
fi

"${LAUNCH_PREFIX[@]}" ros2 launch inspection_bringup navigation.launch.py \
  world:="$WORLD" map:="$MAP" lab_robot:=false gui:=false rviz:=false \
  > "$ROOT/results/dataset/navigation.out" 2>&1 &
sleep 22

ros2 run inspection_scheduler collect_dataset --ros-args \
  -p use_sim_time:=true \
  -p map_yaml:="$MAP" \
  -p output_csv:="$DATA" \
  -p task_config:="$TASKS" \
  -p trials:="$TRIALS" \
  -p timeout:=60.0 \
  -p obstacle_prob:=0.25 \
  -p min_goal_clearance:=0.60

bash "$ROOT/scripts/stop_all.sh"
sleep 2

python3 "$ROOT/src/inspection_scheduler/inspection_scheduler/train_model.py" \
  --csv "$DATA" --out "$MODEL" --report "$REPORT"

cd "$ROOT" && colcon build --base-paths src --symlink-install --packages-select inspection_scheduler
