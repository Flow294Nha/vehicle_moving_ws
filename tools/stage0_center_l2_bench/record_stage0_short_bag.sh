#!/usr/bin/env bash
# Stage 0 One-Click Static TF (Tilt-Aware) + Param Snapshot + 4-Layer Rosbag Recorder
# Supports Ubuntu 22.04 (ROS 2 Humble) and Ubuntu 24.04 (ROS 2 Jazzy).
#
# Publishes clean two-stage static TF so raw 3D cloud AND level-corrected 2D /scan both
# resolve accurately to base_link without double-rotating:
#   1) base_link -> unilidar_lidar_level  (translation dx, dy, dz; zero rotation)
#   2) unilidar_lidar_level -> unilidar_lidar (zero translation; roll, pitch, yaw)
#
# Usage:
#   bash record_stage0_short_bag.sh <run_name> [dx_m] [dy_m] [z_m] [pitch_deg] [roll_deg]
# Example (front-mounted L2 tilted 10 deg nose-down, 0.20 m above ground):
#   bash record_stage0_short_bag.sh short_test_01 0.80 0.0 0.20 10.0 0.0

set -e

RUN_NAME="${1:-short_test_01}"
DX="${2:-0.80}"
DY="${3:-0.0}"
DZ="${4:-0.20}"
PITCH_DEG="${5:-10.0}"
ROLL_DEG="${6:-0.0}"

PITCH_RAD="$(python3 -c "import math; print(f'{math.radians(float(\"${PITCH_DEG}\")):.6f}')")"
ROLL_RAD="$(python3 -c "import math; print(f'{math.radians(float(\"${ROLL_DEG}\")):.6f}')")"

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
echo " Static TF 1: base_link -> unilidar_lidar_level (dx=${DX}, dy=${DY}, z=${DZ})"
echo " Static TF 2: unilidar_lidar_level -> unilidar_lidar (pitch=${PITCH_DEG} deg = ${PITCH_RAD} rad, roll=${ROLL_DEG} deg)"
echo "============================================================"

# 1a. Pure translation to horizontal level frame at LiDAR origin (used by /scan & tracker)
ros2 run tf2_ros static_transform_publisher \
  --x "${DX}" --y "${DY}" --z "${DZ}" \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_link --child-frame-id unilidar_lidar_level &
TF_LVL_PID=$!

# 1b. Pure mount tilt from horizontal level frame to tilted physical sensor frame (used by /unilidar/cloud)
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 \
  --roll "${ROLL_RAD}" --pitch "${PITCH_RAD}" --yaw 0 \
  --frame-id unilidar_lidar_level --child-frame-id unilidar_lidar &
TF_TILT_PID=$!

trap 'echo "Stopping static TFs..."; kill ${TF_LVL_PID} ${TF_TILT_PID} 2>/dev/null || true' EXIT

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
