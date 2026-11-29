# robot_ws

Jetson ROS2 机器人的唯一源码仓库。

**一句话原则：Windows 只驻留源码与设计，Jetson 只负责构建与运行，代码经 git 收敛、经 rsync 单向流到设备。**

不在 Jetson 上裸改代码，不做 aarch64 交叉编译（ROS2 的 sysroot 依赖链不值得，原生 `colcon build` 才是正路）。

## 环境基线

默认按 **JetPack 6.x / Ubuntu 22.04 / ROS2 Humble** 搭建。

| JetPack | Ubuntu | ROS2 | 备注 |
|---|---|---|---|
| 6.x | 22.04 jammy | **Humble** | 推荐，Isaac ROS 生态最全 |
| 5.1.x | 20.04 focal | Foxy | 老设备；或容器里跑 Humble |

设备到手后先跑 `bash scripts/check_env.sh`，它会打印实际版本和建议的 `ROS_DISTRO`。

## 目录

```
robot_ws/
├─ docs/                    # 架构、上机清单
├─ ros2_ws/src/             # colcon 工作空间的源码区
│  ├─ robot_msgs/           # 接口层：自定义 msg/srv/action
│  ├─ agv_interfaces/       # canonical 控制、反馈与质量接口
│  ├─ agv_arbiter/          # 控制权仲裁与安全切换
│  ├─ missionmanager/       # 任务行为树与模式管理
│  ├─ agv_execution/        # 旧执行分发层，已不再进入正式启动链
│  ├─ robot_description/    # URDF/xacro + launch
│  ├─ robot_bringup/        # 顶层 launch、参数
│  ├─ robot_gazebo/         # Gazebo Classic 接触物理与 sim driver
│  ├─ robot_nmpc/           # NMPC ROS 2 适配层
│  ├─ motion_controller/    # DWB `/cmd_vel` 适配器
│  ├─ robot_utils/          # 纯逻辑，x86 可单测
│  └─ agv_perimeter_*/      # 外围任务和 sim-to-sim 实验
├─ firmware/                # 底盘 MCU 固件（STM32/ESP32）
├─ scripts/                 # 同步 / 远程构建 / 环境安装
└─ docker/                  # x86 开发容器
```

## 三层分层（决定你在哪写代码）

| 档 | 内容 | 能在哪跑 |
|---|---|---|
| **A** | msgs、utils、纯算法 | Windows 直接 pytest / WSL2 / x86 容器 |
| **B** | hardware、control | 只能在 Jetson（要真总线、真传感器） |
| **C** | perception | 只能在 Jetson，且锁 JetPack 版本（TensorRT） |

分清楚之后，日常 80% 的迭代不用连设备。

## 系统架构与数据流

### 模块分层

| 层 | 模块 | 职责 |
| --- | --- | --- |
| 任务层 | `missionmanager` | 行为树管理 IDLE / MANUAL / CRUISING / TASK / EXECUTING |
| 控制源层 | `motion_controller`、`robot_nmpc` | DWB 与 NMPC 各自输出统一 `WheelCommand` |
| 仲裁层 | `agv_arbiter` | 控制权选择、校验、限幅、超时和切换 |
| 执行层 | `robot_gazebo`、未来 STM32 Driver | 将统一命令施加到仿真或真实底盘，并回传反馈 |
| 契约层 | `agv_interfaces` | 统一定义消息、服务和控制语义 |

### 总数据流

```mermaid
flowchart LR
    USER["APP / 手柄 / Ubuntu 终端"]
    TARGET["任务目标输入"]
    MM["mission_manager<br/>行为树"]
    NAV2["Nav2 / DWB"]
    DWB["dwb_motion_adapter"]
    NMPC["nmpc_sim_node"]
    ARB["agv_arbiter"]
    DRIVER["sim_chassis_driver"]
    GAZEBO["Gazebo"]

    USER -->|"Trigger: enter_*"| MM
    TARGET -->|"PoseStamped"| MM

    MM -->|"SetControlMode"| ARB
    MM -->|"TargetPose"| NMPC
    NMPC -->|"Bool: /nmpc/reached"| MM

    NAV2 -->|"Twist: /cmd_vel"| DWB
    DWB -->|"WheelCommand: /control/nav_command"| ARB
    NMPC -->|"WheelCommand: /control/nmpc_command"| ARB

    ARB -->|"WheelCommand: /control/command"| DRIVER
    ARB -->|"ControllerStatus"| DWB
    ARB -->|"ControllerStatus"| NMPC
    ARB -->|"ControllerStatus"| MM

    DRIVER -->|"cmd_drive / steering_target"| GAZEBO
    GAZEBO -->|"model_states / joint_states"| DRIVER
    DRIVER -->|"ChassisFeedback"| NMPC
    DRIVER -->|"Odometry"| NAV2
    DRIVER -->|"Odometry"| NMPC
    DRIVER -->|"Odometry"| MM
```

### 关键 Topic

| Topic | 类型 | 生产者 | 消费者 |
| --- | --- | --- | --- |
| `/mission/target_pose` | `geometry_msgs/msg/PoseStamped` | 外部任务输入 | Mission Manager |
| `/control/set_control_mode` | `agv_interfaces/srv/SetControlMode` | Mission Manager | Arbiter |
| `/control/nav_command` | `agv_interfaces/msg/WheelCommand` | DWB adapter | Arbiter |
| `/control/nmpc_command` | `agv_interfaces/msg/WheelCommand` | NMPC | Arbiter |
| `/control/manual_command` | `agv_interfaces/msg/WheelCommand` | 未来手动 adapter | Arbiter |
| `/control/command` | `agv_interfaces/msg/WheelCommand` | Arbiter | Sim/STM32 Driver |
| `/control/active_controller` | `agv_interfaces/msg/ControllerStatus` | Arbiter | DWB、NMPC、Mission Manager |
| `/control/target_pose` | `agv_interfaces/msg/TargetPose` | Mission Manager | NMPC |
| `/nmpc/reached` | `std_msgs/msg/Bool` | NMPC | Mission Manager |
| `/nmpc/solver_status` | `std_msgs/msg/String` | NMPC | 监控与任务 |
| `/chassis/feedback` | `agv_interfaces/msg/ChassisFeedback` | Driver | NMPC、监控 |
| `/control/odom` | `nav_msgs/msg/Odometry` | Driver | Nav2、NMPC、Mission Manager |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2/DWB | DWB adapter |

### 关键 Service 和 Action

| 接口 | 类型 | 用途 |
| --- | --- | --- |
| `/mission/enter_idle` | `std_srvs/srv/Trigger` | 进入 IDLE |
| `/mission/enter_manual` | `std_srvs/srv/Trigger` | 进入 MANUAL |
| `/mission/enter_cruising` | `std_srvs/srv/Trigger` | 进入 CRUISING |
| `/mission/enter_task` | `std_srvs/srv/Trigger` | 进入 TASK |
| `/control/set_control_mode` | `agv_interfaces/srv/SetControlMode` | 设置 STOP/MANUAL/NAV/NMPC |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Mission Manager 请求导航 |
| `/nmpc/reset` | `std_srvs/srv/Trigger` | 复位 NMPC episode 状态 |

### 核心节点

| 节点 | 包 | 职责 |
| --- | --- | --- |
| `mission_manager` | `missionmanager` | 行为树主循环、模式服务和任务编排 |
| `agv_arbiter` | `agv_arbiter` | 唯一控制权所有者 |
| `dwb_motion_adapter` | `motion_controller` | Twist 到 WheelCommand |
| `nmpc_sim_node` | `robot_nmpc` | NMPC 到 WheelCommand，并报告到达状态 |
| `sim_chassis_driver` | `robot_gazebo` | WheelCommand 到 Gazebo，并发布反馈与里程计 |

### 控制器所有权机制

1. Mission Manager 根据行为树请求 `SetControlMode`。
2. Arbiter 进入 `TRANSITIONING`，旧控制器命令被拒绝，输出零速命令。
3. Arbiter 增加 `switch_id`，确认切换保持时间后进入 `ACTIVE`。
4. DWB、NMPC、手动 adapter 只有匹配 `active_controller` 和 `switch_id`
   才发布 `WheelCommand`。
5. 控制器超时或命令无效时，Arbiter 自动输出停止命令。

### 任务行为树优先级

```text
MANUAL > EXECUTING > TASK > CRUISING > IDLE
```

- IDLE：开机默认，底盘无运动。
- MANUAL：人工控制，可打断自动任务。
- CRUISING：Nav2/DWB 自动驾驶到指定地点。
- TASK：DWB 巡航接近目标车辆；满足停稳条件后进入 EXECUTING。
- EXECUTING：NMPC 精确对位；当前版本完成后返回 CRUISING。

### 当前边界

- MANUAL 模式入口已建立，但手动命令生产者尚未接入。
- 夹爪和举升命令尚未定义。
- `agv_execution` 源码保留，但不再进入正式启动链。
- STM32 通信超时和硬件急停必须独立实现。

## 一次典型迭代

```bash
# 1. 在 Windows 上改代码（Git Bash 或 WSL）
bash scripts/sync_to_jetson.sh

# 2. 远程构建（--symlink-install，改 py/yaml/launch 免重编）
bash scripts/remote_build.sh
bash scripts/remote_build.sh robot_bringup      # 只编某个包

# 3. 上机跑
ssh jetson@192.168.1.50
cd ~/robot_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch robot_bringup robot.launch.py
```

Windows 原生（不开 WSL/Git Bash）用 PowerShell 版：

```powershell
.\scripts\sync_to_jetson.ps1
```

先设好目标机，三个脚本都认这两个环境变量：

```bash
export JETSON_HOST=jetson@192.168.1.50
export JETSON_DEST='~/robot_ws'
```

## 本地跑测试（不碰 ROS）

`robot_utils` 是纯标准库实现，Windows 上直接：

```powershell
python -m pytest ros2_ws/src/robot_utils/test -q
```

## Gazebo 仿真

完整仿真模型、启动方式和控制接口见
[docs/gazebo-simulation.md](docs/gazebo-simulation.md)：

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-up-to robot_bringup
source install/setup.bash
ros2 launch robot_bringup robot.launch.py use_gazebo:=true
```

该命令启动 Gazebo 接触物理仿真，默认由 DWB 接收 `/cmd_vel`，并经过唯一执行链路：

```text
DWB -> WheelCommand -> Arbiter -> /control/command
    -> Gazebo sim driver -> wheel/ground contact
```

`/cmd_vel` 只作为 DWB 的输入，不再直接驱动 Gazebo；旧 `/cmd_wheel` 已从接触物理仿真中移除。
运行环境与控制源是两个独立维度。DWB 和 NMPC 节点默认加载，但不会同时拥有底盘。
控制权由 Mission Manager 通过 Arbiter 按任务阶段切换。

切换任务模式：

```bash
ros2 service call /mission/enter_cruising std_srvs/srv/Trigger
ros2 service call /mission/enter_task std_srvs/srv/Trigger
ros2 service call /mission/enter_idle std_srvs/srv/Trigger
```

x86 容器里编全工作空间：

```bash
docker build -t robot-dev:x86 docker/ -f docker/Dockerfile.x86-dev
docker run --rm -it -v "$PWD":/ws robot-dev:x86
# 容器内:
cd /ws/ros2_ws && source /opt/ros/humble/setup.bash && colcon build
```

## Git 约定

- `build/ install/ log/` 永不提交，也永不同步。
- 所有文本文件 LF（`.gitattributes` 已兜住）。
- 新增 `.sh` 后补可执行位：`git update-index --chmod=+x scripts/xxx.sh`
  （Windows 上 `chmod` 对 git 无效，只有 index 里的 mode 算数）
- 接口（`robot_msgs`）改动优先级最高：先冻结接口，再写实现，否则每个包都要跟着重编。

## 别踩的坑

| 现象 | 原因 / 处理 |
|---|---|
| 脚本在 Jetson 上报 `bad interpreter: /bin/bash^M` | CRLF。`git add --renormalize .`，并确认 `.gitattributes` 生效 |
| `install/` 同步过去后链接全断 | 架构不匹配，`install/` 必须排除（脚本已排除） |
| 串口打不开 | `sudo usermod -aG dialout $USER`，重登；`setup_jetson.sh` 已含 |
| TF 报 "extrapolation into the future"、时间戳乱 | Jetson 无 RTC，装 chrony 对时（`setup_jetson.sh` 已含） |
| 无线网下话题看不到/丢包 | 默认 DDS 多播不稳，改 CycloneDDS 并指定网卡 |
| 多机互相看见对方话题 | 统一 `ROS_DOMAIN_ID`，不同机器人用不同域 |
