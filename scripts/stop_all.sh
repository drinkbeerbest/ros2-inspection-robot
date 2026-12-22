#!/bin/bash
PIDS=$(ps -eo pid=,comm=,args= | awk '
  $2 ~ /^(gzserver|gzclient|amcl|map_server|controller_serv|planner_server|bt_navigator|behavior_server|velocity_smooth|smoother_server|waypoint_follow|lifecycle_manag|task_state_node|scheduler_node|scenario_manage|robot_state_pub|spawn_entity|async_slam_toolb|sync_slam_toolb|collect_dataset|train_model|plot_results|rviz2)$/ {print $1; next}
  ($2 == "python3" || $2 == "ros2") && ($0 ~ /inspection_scheduler/ || $0 ~ /inspection_bringup/ || $0 ~ /ros2 run inspection_scheduler/) {print $1}
')
if [ -n "$PIDS" ]; then
  kill -9 $PIDS 2>/dev/null
fi
sleep 1
rm -f /dev/shm/fastrtps_port* /dev/shm/fastrtps_* /dev/shm/fast_datachannel_* 2>/dev/null
exit 0
