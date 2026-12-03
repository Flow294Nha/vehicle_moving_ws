#!/usr/bin/env bash
# Stage 0 One-Click Static TF + Param Snapshot + 4-Layer Rosbag Recorder (Ubuntu 22.04 Humble / 24.04 Jazzy)
#
# Usage:
#   bash record_stage0_short_bag.sh <run_name> [dx_m] [dy_m] [z_m]
# Example:
#   bash record_stage0_short_bag.sh short_test_01 0.0 0.0 0.085

set -e

RUN_NAME="${1:-short_test_01}"
DX="${2:-0.0}"
DY="${3:-0.0}"
DZ="${4:-0.085}"

if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
elif [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
else
  echo "ERROR: Neither ROS 2 Humble nor Jazzy found under /opt/ros/"
  exit 1
fi

OUT_DIR="./runs/${RUN_NAME}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUT_DIR}"

echo "============================================================"
echo " Stage 0 Recording -> ${OUT_DIR}"
echo " Static TF: base_link -> unilidar_lidar (dx=${DX}, dy=${DY}, z=${DZ})"
echo "============================================================"

# 1. Start static TF bridging base_link -> unilidar_lidar (robot.urdf.xacro uses laser_link)
ros2 run tf2_ros static_transform_publisher \
  --x "${DX}" --y "${DY}" --z "${DZ}" \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_link --child-frame-id unilidar_lidar &
TF_PID=$!
trap 'echo "Stopping static TF (PID ${TF_PID})..."; kill ${TF_PID} 2>/dev/null || true' EXIT

sleep 0.8

# 2. Save runtime parameter snapshots (never assume defaults!)
ros2 param dump /unitree_lidar_ros2_node > "${OUT_DIR}/runtime_lidar_params.yaml" 2>/dev/null || \
  echo "# WARNING: /unitree_lidar_ros2_node not responding to param dump" > "${OUT_DIR}/runtime_lidar_params.yaml"
ros2 param dump /stage0_slice_and_track_node > "${OUT_DIR}/runtime_slicer_tracker_params.yaml" 2>/dev/null || \
  echo "# WARNING: /stage0_slice_and_track_node not responding to param dump" > "${OUT_DIR}/runtime_slicer_tracker_params.yaml"
ros2 topic list > "${OUT_DIR}/runtime_topics.txt" 2>/dev/null || true

echo "Params saved. Starting ros2 bag record (Ctrl+C after ~20s action)..."
echo "  Action: 0-5s empty background -> 5-15s target on M01 -> 15-20s withdraw target"

ros2 bag record -o "${OUT_DIR}/${RUN_NAME}" \
  /unilidar/cloud \
  /unilidar/imu \
  /scan \
  /tracker/confirm_events \
  /tf /tf_static \
  /stage0/mark_event
