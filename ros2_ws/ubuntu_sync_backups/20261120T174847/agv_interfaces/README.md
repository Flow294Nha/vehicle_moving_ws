# agv_interfaces

当前“外围 DWB 导航 -> 轮胎中心稳定交接 -> NMPC 精确对位”链路的精简
ROS 2 接口包。版本 `0.3.0`。

## 控制与任务接口

| 接口 | 用途 |
| --- | --- |
| `RunMission.action` | Mission Manager 的一次完整可取消任务 |
| `AlignToPose.action` | NMPC 的一次可取消精确对位 |
| `AlignmentTarget.msg` | 目标位姿和轮胎中心稳定性 |
| `MotionControlState.msg` | 当前运动源、切换代次和交接阶段 |
| `MotionCommand.msg` | DWB 与 NMPC 共用的运动提议 |
| `DriveCommand.msg` | MotionController 输出给底盘驱动器的唯一命令 |

当前不增加自定义 Service。

## 运动控制链

```text
Nav2 + DWB
    -> DWB 适配层
    -> MotionCommand(source=DWB) --+
                                   +-> MotionController -> DriveCommand -> Driver
NMPC -> MotionCommand(source=NMPC) +
```

`MotionController` 是 DWB 和 NMPC 的共同上级和唯一运动源仲裁者。

`MotionControlState.msg` 向两个运动源和 Mission Manager 发布当前
`active_controller`、`switch_id` 和 `state`。DWB 适配层与 NMPC 只有在状态匹配
时才发布 MotionCommand。

### `MotionCommand.msg`

DWB 适配层和 NMPC 输出相同的三个运动量：

```text
left_wheel_velocity   # rad/s
right_wheel_velocity  # rad/s
steering_rate         # rad/s
```

命令还包含：

- `source_controller`：`SOURCE_DWB` 或 `SOURCE_NMPC`；
- `switch_id`：当前运动源切换代次；
- `sequence`：来源实例内的单调序号；
- `valid_until`：绝对失效时间。

DWB 车体速度的适配关系为：

```text
left_wheel_velocity  = (vx - wz * wheel_track / 2) / wheel_radius
right_wheel_velocity = (vx + wz * wheel_track / 2) / wheel_radius
```

外围导航阶段保持轮组转向角接近零。DWB 适配层根据实际转向角产生回中所需的
`steering_rate`。

### `DriveCommand.msg`

MotionController 只发布一种驱动器命令：

```text
left_wheel_velocity
right_wheel_velocity
steering_angle_target
steering_velocity_limit
```

`source_motion_sequence` 用于追踪最终驱动命令来自哪一条 MotionCommand。
`switch_id` 和 `valid_until` 用于拒绝旧代次和过期命令。

MotionController 根据实际转向反馈和 `dt`，把 NMPC 的 `steering_rate` 积分成
`steering_angle_target`。

## DWB 到 NMPC 的交接条件

必须同时满足：

1. Nav2 已进入允许交接的末端区域；
2. 轮胎中心目标存在且时间戳新鲜；
3. 轮胎中心在配置时间内保持稳定；
4. AGV 已停止或低于交接速度阈值；
5. NMPC 已准备完成；
6. MotionController 当前没有进行其他切换。

`AlignmentTarget.msg` 的 `tire_center_stable` 只表示识别稳定性，不表示概率或
置信度。平稳但位于错误区域的目标不能触发切换。

切换时 MotionController 必须：

1. 停止接受旧来源命令；
2. 输出零速 DriveCommand；
3. 确认停稳；
4. 增加 `switch_id`；
5. 只接受新来源且携带新 `switch_id` 的命令。

## 任务接口

`RunMission.action` 表示一次完整 Mission：

- Goal：任务 ID 和目标车辆位姿；
- Feedback：校验、外围导航、切换、精确对位、收尾阶段；
- Result：成功、校验/导航/切换/对位失败、取消或内部错误。

`AlignToPose.action` 表示一次 NMPC 精确对位：

- Goal：目标位姿、位置/朝向容差、正数超时；
- Feedback：等待控制权、跟踪、停稳确认及当前误差；
- Result：成功、非法目标、控制不可用、定位无效、不可达、求解失败、
  超时、取消或内部错误。

## 复用标准接口

- Nav2 外围导航使用 `nav2_msgs/action/NavigateToPose`；
- 目标车辆位姿和目标位姿使用 `geometry_msgs/PoseStamped`；
- 停稳判断使用 `nav_msgs/Odometry`；
- 时间使用 `builtin_interfaces/Time` 或 `builtin_interfaces/Duration`。

## 当前不包含

- 安全接口；
- 夹取和举升接口；
- 轮胎检测置信度；
- 双 AGV 协同；
- 任务调度和多任务队列。

## 构建与检查

```bash
cd /media/sxl/Data/vehicle_moving_ws/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select agv_interfaces
source install/setup.bash
ros2 interface show agv_interfaces/msg/MotionCommand
ros2 interface show agv_interfaces/msg/DriveCommand
ros2 interface show agv_interfaces/msg/AlignmentTarget
ros2 interface show agv_interfaces/msg/MotionControlState
ros2 interface show agv_interfaces/action/RunMission
ros2 interface show agv_interfaces/action/AlignToPose
```
