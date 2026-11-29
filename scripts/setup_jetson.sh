#!/usr/bin/env bash
# Jetson 侧一次性环境安装。幂等，可以重复跑。
# 用法（在 Jetson 上）：bash scripts/setup_jetson.sh
# 假设仓库已同步到 ~/robot_ws
set -euo pipefail

if [ "$(uname -s)" != "Linux" ]; then
  echo "这个脚本只能在 Jetson/Linux 上跑。" >&2
  exit 1
fi

SUDO=""
if [ "$(id -u)" -ne 0 ]; then
  SUDO="sudo"
fi

echo ">>> [1/6] apt 更新"
$SUDO apt-get update

echo ">>> [2/6] 基础工具"
$SUDO apt-get install -y --no-install-recommends \
  build-essential cmake git curl \
  python3-pip python3-dev python3-pytest \
  python3-colcon-common-extensions python3-rosdep \
  chrony can-utils v4l-utils rsync

echo ">>> [3/6] rosdep 初始化（已初始化则跳过）"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  $SUDO rosdep init
fi
# rosdep update 不要用 sudo，会写到 root 家目录
rosdep update || echo "  (rosdep update 失败，检查网络后重试)"

echo ">>> [4/6] 用户组：串口 / USB / 视频"
TARGET_USER="${SUDO_USER:-$USER}"
for grp in dialout plugdev video; do
  if getent group "$grp" >/dev/null; then
    $SUDO usermod -aG "$grp" "$TARGET_USER"
    echo "  $TARGET_USER -> $grp"
  fi
done

echo ">>> [5/6] chrony 对时（Jetson 无 RTC，时间错会让 TF 全崩）"
$SUDO systemctl enable --now chrony 2>/dev/null || $SUDO systemctl enable --now chronyd 2>/dev/null || true
chronyc tracking 2>/dev/null | head -n 3 || true

echo ">>> [6/6] udev 规则占位"
RULE_FILE=/etc/udev/rules.d/99-robot.rules
if [ ! -f "$RULE_FILE" ]; then
  $SUDO tee "$RULE_FILE" >/dev/null <<'EOF'
# 机器人外设固定设备名。把 idVendor/idProduct 换成你实际的：
#   lsusb                     找 VID:PID
#   udevadm info -a -n /dev/ttyUSB0 | grep -E 'idVendor|idProduct|serial'
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="robot_base", MODE="0666"
EOF
  $SUDO udevadm control --reload-rules && $SUDO udevadm trigger
  echo "  已创建 $RULE_FILE （示例规则，务必改成实际 VID/PID）"
else
  echo "  $RULE_FILE 已存在，跳过"
fi

cat <<'EOF'

=========================================================
  完成。接下来：
  1. 重新登录（让 dialout 组生效），或直接 reboot
  2. 确认 ROS2 已装：ls /opt/ros/
     若没有，apt install ros-<distro>-ros-base ros-dev-tools
  3. cd ~/robot_ws/ros2_ws && colcon build --symlink-install
=========================================================
EOF
