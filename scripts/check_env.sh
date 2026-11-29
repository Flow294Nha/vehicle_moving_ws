#!/usr/bin/env bash
# 探测 Jetson 的 JetPack / Ubuntu / ROS2 版本，输出应采用的 ROS_DISTRO。
# 在 Windows 上跑没有意义，只在设备上跑。
set -uo pipefail

echo "== 架构 =="
uname -m
echo

echo "== Ubuntu =="
CODENAME=""
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  CODENAME="${VERSION_CODENAME:-}"
  echo "${PRETTY_NAME:-unknown}  (codename=${CODENAME:-unknown})"
else
  echo "找不到 /etc/os-release"
fi
echo

echo "== Jetson / L4T =="
if [ -r /etc/nv_tegra_release ]; then
  head -n 1 /etc/nv_tegra_release
elif [ -r /etc/nv_boot_control.conf ]; then
  grep -E 'TNSPEC|TEGRA_CHIPID' /etc/nv_boot_control.conf 2>/dev/null | head -n 3
else
  echo "未检测到 L4T —— 这台机器可能不是 Jetson"
fi
dpkg-query -W -f='nvidia-l4t-core  ${Version}\n' nvidia-l4t-core 2>/dev/null || true
echo

echo "== 已装 ROS2 =="
if [ -d /opt/ros ]; then
  ls -1 /opt/ros
else
  echo "未安装"
fi
[ -n "${ROS_DISTRO:-}" ] && echo "当前 shell: ROS_DISTRO=$ROS_DISTRO"
echo

echo "== 内核 / 内存 / 供电模式 =="
uname -r
free -h | head -n 2
command -v nvpmodel >/dev/null && nvpmodel -q 2>/dev/null | head -n 3
echo

echo "== 建议 =="
case "$CODENAME" in
  jammy) echo "Ubuntu 22.04  ->  ROS_DISTRO=humble" ;;
  focal) echo "Ubuntu 20.04  ->  ROS_DISTRO=foxy   (或 docker 里跑 humble)" ;;
  noble) echo "Ubuntu 24.04  ->  ROS_DISTRO=jazzy  (Jetson 支持尚不完整，谨慎)" ;;
  *)     echo "未知版本，手动确认 ROS2 发行版：https://docs.ros.org" ;;
esac
