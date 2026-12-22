#!/bin/bash

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DOOR="${1:-door_a}"
HOLD="${2:-120}"
WAIT="${3:-180}"

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/.cache/inspection_ws/install/setup.bash"
export ROS_LOG_DIR="$HOME/.cache/ros_log"
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.cache/fastdds_udp.xml"
export PYTHONDONTWRITEBYTECODE=1

publish() {
  ros2 topic pub --once /inspection/scenario std_msgs/msg/String "{data: '$1'}" >/dev/null 2>&1
}

subscribers() {
  ros2 topic info /inspection/scenario 2>/dev/null | awk '/Subscription count/ {print $3}'
}

MARKER=""
if [ "$(subscribers)" != "1" ]; then
  echo "未检测到运行中的仿真，正在启动完整链路..."
  MARKER=$(mktemp)
  bash "$ROOT/scripts/start_demo.sh" strategy:=learned gui:=true rviz:=true \
    > /tmp/demo_scenario_launch.out 2>&1 &
  for _ in $(seq 1 60); do
    sleep 1
    if [ "$(subscribers)" = "1" ]; then
      break
    fi
  done
fi

CSV=""
for _ in $(seq 1 90); do
  CAND=$(ls -t "$ROOT"/results/raw/*/run_*.csv 2>/dev/null | head -1)
  if [ -n "$CAND" ]; then
    if [ -z "$MARKER" ] || [ "$CAND" -nt "$MARKER" ]; then
      CSV="$CAND"
      break
    fi
  fi
  sleep 1
done

if [ -n "$CSV" ]; then
  echo "决策日志: $CSV"
  tail -n 0 -F "$CSV" | awk -F, '$4=="select" || $4=="suspend" || $4=="recovered" || $4=="arrive" || $4=="fail" || $4=="retry" || $4=="sensor_lost" || $4=="sensor_recovered" || $4=="localization_lost" || $4=="localization_recovered" || $4=="recover_scheduled" || $4=="revive" {printf "  t=%6.1fs  %s  %-9s  %s\n", $2, $3, $4, $12; fflush()}' &
  WATCH=$!
fi

echo ""
echo "==== 演示开始 ===="
echo "接下来依次执行：加障 -> 观察 ${HOLD}s -> 撤障 -> 等待恢复"
echo "观察点 1：Gazebo 东门出现橙色箱子，机器人在门外停住"
echo "观察点 2：日志出现 suspend，机器人转去其他巡检点"
echo ""

sleep 3
echo "[$(date +%H:%M:%S)] 加障: $DOOR"
publish "block:$DOOR"
sleep "$HOLD"

echo "[$(date +%H:%M:%S)] 撤障: $DOOR"
publish "clear:$DOOR"
echo "观察点 3：机器人完成其他点后返回，日志出现 recovered"

if [ -n "$CSV" ]; then
  for _ in $(seq 1 "$WAIT"); do
    if grep -q ",recovered," "$CSV"; then
      break
    fi
    sleep 1
  done
fi

echo ""
if [ -n "$CSV" ]; then
  echo "==== 演示结束 ===="
  echo "suspend 次数: $(grep -c ',suspend,' "$CSV")"
  echo "recovered 次数: $(grep -c ',recovered,' "$CSV")"
fi

if [ -n "$WATCH" ]; then
  kill "$WATCH" 2>/dev/null
fi
