#!/bin/bash
set -u
EXPERIMENTS=(
  "localization_mode:=initial init_error:=small particles:=small"
  "localization_mode:=initial init_error:=small particles:=large"
  "localization_mode:=initial init_error:=large particles:=small"
  "localization_mode:=initial init_error:=large particles:=large"
  "localization_mode:=global particles:=small"
  "localization_mode:=global particles:=large"
)

cleanup() {
  pkill -INT -f 'webots_ros2_driver|webots-controller|static_transform_publisher|robot_state_publisher|nav2_|lifecycle_manager|digits_localization/collector|bin/ros2 topic pub' 2>/dev/null
  sleep 3
  pkill -9 -f 'webots_ros2_driver|webots-controller|static_transform_publisher|robot_state_publisher|nav2_|lifecycle_manager|digits_localization/collector|bin/ros2 topic pub' 2>/dev/null
  sleep 7
}

cleanup
for i in "${!EXPERIMENTS[@]}"; do
  if (( i + 1 < ${START:-1} )); then continue; fi
  args=${EXPERIMENTS[$i]}
  echo "=== [$((i + 1))/6] ros2 launch digits_localization localization.launch.py $args $*"
  ros2 launch digits_localization localization.launch.py use_rviz:=false $args "$@"
  cleanup
done
