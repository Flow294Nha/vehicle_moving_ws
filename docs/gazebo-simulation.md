# Gazebo Classic 接触物理仿真

当前仿真使用 ROS 2 Humble、Gazebo Classic 11 和单一 canonical 执行链路。

## 机构参数

| 参数 | 当前值 |
| --- | --- |
| AGV 外形 | 1.500 m x 1.288 m |
| 驱动轮半径 | 0.040 m |
| 驱动轮宽度 | 0.080 m |
| 驱动轮中心距 | 0.270 m |
| 驱动轮外缘跨度 | 0.350 m |
| 转向中心纵向偏置 | 0.150 m（临时值） |
| 舵角范围 | 连续旋转 |

底盘由两个驱动轮和四个万向轮支撑。AGV 平面运动只来自轮胎与地面的接触力；
不再使用 `gazebo_ros_planar_move`。

纯舵向时，仿真插件临时保持底盘平面位姿并降低驱动轮摩擦，使轮组绕舵轴转动。
轮速命令变为非零后，保持约束立即释放并恢复轮胎摩擦。

## 启动

```bash
source /opt/ros/humble/setup.bash
cd /media/sxl/Data/vehicle_moving_ws/ros2_ws
colcon build --symlink-install --packages-up-to robot_bringup
source install/setup.bash
ros2 launch robot_bringup robot.launch.py use_gazebo:=true
```

无界面启动：

```bash
ros2 launch robot_bringup robot.launch.py use_gazebo:=true gui:=false
```

默认控制源是 DWB。NMPC 节点默认仍会加载，以便运行时切换，但不参与默认控制。
需要以 NMPC 作为初始控制源时显式指定：

```bash
ros2 launch robot_bringup robot.launch.py \
  use_gazebo:=true active_controller:=nmpc
```

只启动 Gazebo 和 NMPC 包：

```bash
ros2 launch robot_gazebo physics.launch.py \
  gui:=true nmpc:=true auto_reset:=false active_controller:=nmpc
```

## 唯一控制链路

```text
DWB /cmd_vel
    -> dwb_motion_adapter
    -> /control/nav_command

NMPC
    -> /control/nmpc_command

两路 MotionCommand
    -> agv_motion_selector
    -> /control/command
    -> agv_chassis_kinematics
    -> /chassis/wheel_command
    -> agv_command_dispatcher
    -> /sim/chassis/wheel_command
    -> sim_chassis_driver
    -> cmd_drive + steering_target
    -> Gazebo wheel/ground contact
```

NMPC 通过 `MotionCommand.steering_override_valid` 保留独立舵角目标。
DWB 不设置该字段，舵角由 Chassis Kinematics 从车体速度反算。

仿真反馈：

```text
/sim/chassis/feedback + /sim/control/odom
    -> agv_feedback_selector
    -> /chassis/feedback + /control/odom
```

`/cmd_wheel` 不再是接触物理仿真的控制入口。

## 接口

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | DWB/Nav2 车体速度输入 |
| `/control/nav_command` | `agv_interfaces/msg/MotionCommand` | DWB 提案 |
| `/control/nmpc_command` | `agv_interfaces/msg/MotionCommand` | NMPC 提案 |
| `/control/command` | `agv_interfaces/msg/MotionCommand` | 唯一选中的控制提案 |
| `/chassis/wheel_command` | `agv_interfaces/msg/WheelCommand` | canonical 轮组命令 |
| `/sim/chassis/wheel_command` | `agv_interfaces/msg/WheelCommand` | Gazebo 分支命令 |
| `/sim/chassis/feedback` | `agv_interfaces/msg/ChassisFeedback` | Gazebo 关节反馈 |
| `/sim/control/odom` | `nav_msgs/msg/Odometry` | 仿真车体里程计 |
| `/chassis/feedback` | `agv_interfaces/msg/ChassisFeedback` | 已选择反馈 |
| `/control/odom` | `nav_msgs/msg/Odometry` | 已选择里程计 |

canonical 反馈坐标系为 `base_link`。Gazebo 原始 `base_footprint` 由
`sim_chassis_driver` 适配，导航 TF 仍保持
`odom -> base_footprint -> base_link`。

## 手动横移示例

先切换到 DWB，再通过 `/cmd_vel` 发出车体速度：

```bash
ros2 service call /control/select_dwb std_srvs/srv/Trigger '{}'
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.10, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

不要直接向 `/control/command` 或 `/chassis/wheel_command` 注入命令，否则会绕过
控制源仲裁、`switch_id`、TTL 和安全检查。

## 手动舵角

手动舵角由 Gazebo 驱动层接管，进入手动模式时同时锁定驱动轮。消息单位为
弧度，正负号表示相反方向；输入会按最短角规整到 `[-pi, pi]`：

```bash
ros2 topic pub --once /sim/manual_steering/target \
  std_msgs/msg/Float64 "{data: 1.0}"
```

该目标会持续保持。恢复自动控制：

```bash
ros2 service call /sim/manual_steering/disable std_srvs/srv/Trigger "{}"
```

## 当前边界

- 质量、惯量、摩擦和转向偏置 `a=0.15 m` 仍然是待标定值。
- 万向轮换向瞬态未完全建模。
- 仿真里程计使用 Gazebo 地面真值，不含编码器漂移和噪声。
- 真实 STM32 分支尚未实现；当前只验证 sim 分支。
