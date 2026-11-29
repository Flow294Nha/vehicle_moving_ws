# Jetson 上机清单

按顺序做一遍，每步都有可验证的输出。**做完一项再进下一项**，出问题时定位范围小。

## 0. 设备信息存档

```bash
bash scripts/check_env.sh | tee ~/env-snapshot.txt
```

把 `env-snapshot.txt` 贴进本文件底部「本机存档」，以后所有报错都能先对齐版本。

## 1. 刷机

- 用 NVIDIA SDK Manager（宿主机需 Ubuntu 20.04/22.04，Windows 上跑不了）。
- 选 JetPack 版本时**按你要用的 ROS 版本反推**，不是按最新。
- 装完先 `sudo apt update && sudo apt full-upgrade`，再 `sudo reboot`。
- 记录：`cat /etc/nv_tegra_release`。

## 2. 基础环境

```bash
bash scripts/setup_jetson.sh
```

它做这些事（幂等，可重复跑）：

- 装 `build-essential cmake git python3-colcon-common-extensions python3-rosdep chrony can-utils`
- `rosdep init` / `rosdep update`
- 把当前用户加入 `dialout` / `plugdev`（串口与 USB 设备）
- 启用 chrony（Jetson 无 RTC，时间对不上会让 TF 全线报错）
- 打开 `install/` 需要的目录

> 注意：`dialout` 组要**重新登录**才生效。

## 3. ROS2

```bash
# 版本按 check_env.sh 的建议
sudo apt install ros-humble-ros-base ros-dev-tools
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
```

装完验证：

```bash
source /opt/ros/humble/setup.bash
ros2 run demo_nodes_cpp talker     # 另开一个终端跑 listener
```

## 4. 首次部署

在 **Windows** 侧：

```bash
export JETSON_HOST=jetson@192.168.1.50
bash scripts/sync_to_jetson.sh
bash scripts/remote_build.sh
```

Jetson 侧：

```bash
cd ~/robot_ws/ros2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch robot_bringup robot.launch.py
```

预期：`robot_state_publisher` 起来，`ros2 topic list` 能看到 `/robot_description`。

## 5. 网络与 DDS

- 固定 IP（路由器 DHCP 绑定，或 `nmcli` 静态配置），别让 `JETSON_HOST` 每天变。
- 建议开主机名解析：Windows 侧 `ssh jetson@jetson.local`。
- Wi-Fi 下默认 DDS 多播不可靠。上真机后切 CycloneDDS：

```bash
sudo apt install ros-humble-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# CYCLONEDDS_URI 指向一个 XML，把网卡名钉死
```

## 6. 硬件外设

| 外设 | 挂载点 | 需要的组 / 规则 |
|---|---|---|
| 底盘串口 | `/dev/ttyUSB0` 或 `/dev/ttyTHS1` | `dialout` |
| CAN（若用） | `can0` | udev 规则 + `ip link set can0 up type can bitrate 500000` |
| USB 相机 | `/dev/video0` | `video` 组 |
| CSI 相机 | `nvarguscamerasrc` | 走 JetPack 原生 GStreamer |

**一定要写 udev 规则固定设备名**，否则重启后 `ttyUSB0` 变成 `ttyUSB1`，半夜的 bug 就是这么来的：

```bash
# /etc/udev/rules.d/99-robot.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="robot_base"
```

然后在参数里用 `/dev/robot_base`。

## 7. 性能与温度

```bash
sudo nvpmodel -q          # 当前功耗模式
sudo jetson_clocks        # 锁最高频（benchmark 用，长期跑要评估散热）
tegrastats                # 实时看 CPU/GPU/温度/内存
```

机器人上默认用 `nvpmodel -m 0`（最大性能）前，先确认散热方案撑得住。

---

## 本机存档

```
（把 check_env.sh 的输出贴在这里）
```
