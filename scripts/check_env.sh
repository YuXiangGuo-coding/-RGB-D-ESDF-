#!/usr/bin/env bash
set -euo pipefail
if [[ "${ROS_DISTRO:-}" != humble ]]; then
  echo "Source ROS 2 Humble and the Isaac ROS/project overlays first." >&2
  exit 2
fi
for pkg in rgbd_esdf_nav nvblox_ros nvblox_msgs nvblox_nav2 nav2_bringup \
  nav2_navfn_planner nav2_regulated_pure_pursuit_controller rosbag2; do
  ros2 pkg prefix "$pkg" >/dev/null || { echo "Missing ROS package: $pkg" >&2; exit 2; }
done
python3 -c 'import numpy, rclpy; from nvblox_msgs.msg import DistanceMapSlice'
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv
echo "ROS packages and NVIDIA driver detected. Run the synthetic benchmark to validate CUDA and Nav2."
