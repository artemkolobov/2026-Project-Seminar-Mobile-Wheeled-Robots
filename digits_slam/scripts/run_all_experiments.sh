#!/bin/bash
set -u
EXPERIMENTS=(
  "slam_config:=default encoder_noise:=0.0"
  "slam_config:=default encoder_noise:=0.02"
  "slam_config:=default encoder_noise:=0.1"
  "slam_config:=tuned encoder_noise:=0.0"
)
PATTERN='webots_ros2_driver|webots-controller|webots_tcp_client|static_transform_publisher|robot_state_publisher|slam_toolbox|map_server|lifecycle_manager|digits_slam/lap_monitor|bin/ros2 topic pub|bin/ros2 bag'

cleanup() {
  pkill -INT -f "$PATTERN" 2>/dev/null
  sleep 3
  pkill -9 -f "$PATTERN" 2>/dev/null
  sleep 7
}

cleanup
for i in "${!EXPERIMENTS[@]}"; do
  if (( i + 1 < ${START:-1} )); then continue; fi
  args=${EXPERIMENTS[$i]}
  echo "=== [$((i + 1))/4] ros2 launch digits_slam slam_experiment.launch.py $args $*"
  ros2 launch digits_slam slam_experiment.launch.py $args "$@"
  cleanup
done
