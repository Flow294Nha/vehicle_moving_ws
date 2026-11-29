#!/usr/bin/env bash
# 通过 ssh 在 Jetson 上触发 colcon build。
#
# 用法：
#   bash scripts/remote_build.sh                      # 编全部
#   bash scripts/remote_build.sh robot_bringup robot_utils   # 只编指定包
#
# 环境变量：
#   JETSON_HOST  默认 jetson@192.168.1.50
#   JETSON_DEST  默认 ~/robot_ws
#   ROS_DISTRO   默认 humble
set -euo pipefail

JETSON="${JETSON_HOST:-jetson@192.168.1.50}"
DEST="${JETSON_DEST:-~/robot_ws}"
DISTRO="${ROS_DISTRO:-humble}"

BUILD_CMD="source /opt/ros/${DISTRO}/setup.bash && cd ${DEST}/ros2_ws && colcon build --symlink-install --event-handlers console_direct+"

if [ "$#" -gt 0 ]; then
  BUILD_CMD="$BUILD_CMD --packages-select $*"
fi

echo ">>> $JETSON:$DEST  (ROS_DISTRO=$DISTRO)"
# -t: 分配 tty，让 colcon 的彩色输出和进度条正常显示
ssh -t "$JETSON" "bash -lc '${BUILD_CMD}'"
