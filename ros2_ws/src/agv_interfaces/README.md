# agv_interfaces

这是 AGV 系统的 ROS 2 消息契约包。它固定感知、定位、控制器、运动选择、底盘运动学、硬件驱动和安全模块之间的数据边界，使各模块可以独立开发和测试。

当前版本为 `0.4.0`，尚未冻结为 `1.0.0`。

## 控制数据流

```text
Nav2 + DWB -> /control/nav_command  (WheelCommand) --+
                                                     |
NMPC ------> /control/nmpc_command (WheelCommand) --+--> Arbiter
                                                            |
                                                            v
                                                     /control/command
                                                        WheelCommand
                                                            |
                                                            v
                                                    Gazebo or STM32 Driver
                                                            |
                                            +---------------+---------------+
                                            |                               |
                                            v                               v
                                    /chassis/feedback                /control/odom
                                    ChassisFeedback                nav_msgs/Odometry
```

控制层级不能混合：

- `MotionCommand` 只表达底盘应该怎样运动，不包含左右轮或舵机目标。
- `WheelCommand` 只表达底盘运动学解算后的机械执行目标。
- `ChassisFeedback` 只表达电机、舵机和使能状态的实际执行结果。
- STM32 驱动不得直接消费 `MotionCommand`。

## 接口总览

| Topic | 类型 | 生产者 | 消费者 | 优先级 |
| --- | --- | --- | --- | --- |
| `/perception/wheel_detections` | `WheelDetectionArray` | 感知 | 定位 | P0 |
| `/localization/vehicle_pose` | `VehiclePose` | 定位 | 任务管理、监控 | P0 |
| `/control/target_pose` | `TargetPose` | 任务管理 | NMPC | P0 |
| `/control/reference_trajectory` | `ReferenceTrajectory` | 轨迹规划或任务管理 | NMPC | P0 |
| `/control/nav_command` | `WheelCommand` | DWB 适配器 | Arbiter | P0 |
| `/control/nmpc_command` | `WheelCommand` | NMPC | Arbiter | P0 |
| `/control/command` | `WheelCommand` | Arbiter | Gazebo、STM32 驱动 | P0 |
| `/control/active_controller` | `ControllerStatus` | Arbiter | 监控、任务管理 | P1 |
| `/control/set_control_mode` | `SetControlMode` | Mission Manager | Arbiter | P0 |
| `/chassis/feedback` | `ChassisFeedback` | Gazebo、STM32 驱动 | 运动学、NMPC、Selector | P0 |
| `/control/odom` | `nav_msgs/msg/Odometry` | 底盘驱动 | NMPC、Nav2 | P0 |
| `/control/active_controller` | `ControllerStatus` | Motion Selector | 监控、任务管理 | P1 |
| `/lifting/status` | `LiftingStatus` | 举升驱动 | 任务管理、安全 | P1 |
| `/safety/status` | `SafetyStatus` | 安全模块 | 全系统 | P0 |

消息类型的前缀均为 `agv_interfaces/msg/`。机器可读的 topic、QoS、失败策略和质量策略定义在 `config/topic_contract.yaml`。

## 坐标、单位和时间

- 坐标遵循 REP-103：`x` 向前、`y` 向左、`z` 向上，右手系。
- 长度单位为米，角度为弧度，速度为 m/s 或 rad/s，负载为 kg。
- `header.stamp` 是数据源的实际采集或生成时间，不是收到消息的时间。不传数据年龄，消费者使用 `now - stamp` 判断新鲜度。
- `header.frame_id` 必须非空。位姿表达在 `header.frame_id` 中，车辆 velocity/twist 表达在车体 frame 中。
- `MotionCommand` 的 frame 必须是车体系，通常为 `base_link`；`vx`、`vy`、`wz` 表达在该 frame。
- 所有 `sequence` 在同一生产者实例内单调递增，用于发现丢帧、乱序和旧消息。进程重启后可以从零重新开始。
- 所有 `valid_until` 都是绝对时间。零值不表示永久有效，过期消息必须拒绝。
- 不存储或传输“数据年龄”，因为消息排队期间年龄会继续增长。

## MotionCommand 和控制器仲裁

`MotionCommand` 只包含：

```text
header
sequence
switch_id
valid_until
motion_mode
vx, vy, wz
source_controller
```

DWB 只能发布 `/control/nav_command`，NMPC 只能发布 `/control/nmpc_command`。Motion Selector 是 `/control/command` 的唯一发布者，不能允许两个控制器同时向最终 topic 发布。

`motion_mode` 当前定义：

- `MOTION_MODE_STOP`：安全停止。
- `MOTION_MODE_NORMAL_NAVIGATION`：普通导航。
- `MOTION_MODE_PRECISE_ALIGNMENT`：精确对准。

控制器切换不是简单改变订阅关系。Motion Selector 必须执行以下状态转换：

1. 发布 `ControllerStatus.state=TRANSITIONING`，并发布零速度、`MOTION_MODE_STOP` 的最终命令。
2. 增加 `switch_id`，并确认所有携带旧 `switch_id` 的控制器提议立即失效。
3. 等待新控制器取得最新 `/control/odom`、`/chassis/feedback` 和 `/safety/status`。
4. 等待新控制器完成状态初始化，并检查新提议与当前底盘状态的速度差是否在配置阈值内。
5. 确认新控制器使用当前 `switch_id` 持续输出，再发布 `ControllerStatus.state=ACTIVE` 并开始转发。
6. 如果超时、输入过期或连续性检查失败，保持停止并发布 `STATE_FAULT`。

`MotionCommand.sequence` 只表达单个生产者内部的丢帧和乱序，不能表达控制权代次。Motion Selector 必须只接受 `source_controller == target_controller` 且 `MotionCommand.switch_id == ControllerStatus.switch_id` 的提议。每次切换都递增 `switch_id`，旧代次命令即使尚未过期也不得再次进入选择器。

`ControllerStatus` 明确记录 `active_controller`、`target_controller`、`previous_controller`、`state`、`switch_id` 和切换开始时间。切换过程中 `active_controller` 应为 `CONTROLLER_NONE`，目标控制器放在 `target_controller`。监控和任务管理不能把 `TRANSITIONING` 当作新控制器已经生效。

`vy` 是否可执行由底盘运动学判断。DWB 用于标准差速导航时通常必须满足 `vy == 0`；NMPC 可以提出横向运动需求，但运动学模块发现不可实现时不得伪造轮速，应拒绝该命令并触发停止或重规划。

## 底盘运动学和执行反馈

`WheelCommand` 是 Chassis Kinematics 的输出，交给 Gazebo Driver 或 STM32 Driver：

```text
header
sequence
switch_id
source_motion_sequence
valid_until
kinematics_status
left_wheel_velocity
right_wheel_velocity
steering_angle
max_steering_velocity
```

- 左右轮速度单位统一为 `rad/s`，正方向表示推动车辆向前。
- `steering_angle` 和 `max_steering_velocity` 的单位分别为 `rad` 和 `rad/s`。
- `max_steering_velocity` 是本次执行允许的最大舵机角速度，不是期望舵机角速度。
- 转向角相对于经过标定的机械零位。机械零位和左右轮正方向必须在硬件标定文档中唯一确定。
- Chassis Kinematics 不拥有执行器使能权限，`WheelCommand` 不再包含任何 enable 字段。驱动节点结合安全许可、自身故障、命令有效期和 `kinematics_status` 决定是否使能。

`MotionCommand` 的 `steering_override_valid=true` 时，
`steering_angle_target` 是绝对舵角目标，`steering_velocity_limit` 是该目标
允许的最大执行角速度。NMPC 使用此字段保留独立舵机控制通道；DWB 将该字段
保持为 false，由 Chassis Kinematics 从车体速度反算轮组方向。
- 命令过期、轮速符号未知、运动学不可实现或 frame 不匹配时，驱动必须进入安全停止。

运动学结果语义：

- `KINEMATICS_OK`：当前机械命令能够实现请求底盘运动。
- `KINEMATICS_LIMITED`：运动方向可行，但轮速、舵角或舵速达到配置上限；命令标记为降级，上层不得把实际响应误认为原始请求。
- `KINEMATICS_UNREACHABLE`：不存在安全可执行解。执行目标必须置零，驱动必须失败关闭，不能把不可实现的 `(vx, vy, wz)` 任意近似后执行。

`switch_id` 和 `source_motion_sequence` 使执行层命令可以追溯到产生它的控制器代次和最终运动命令；运动学模块不得跨代次复用旧命令。

`ChassisFeedback` 提供 Gazebo 和真实 STM32 共用的执行反馈契约：

```text
header
sequence
drive_sample_stamp
steering_sample_stamp
drive_feedback_valid
left_wheel_velocity
right_wheel_velocity
left_wheel_position
right_wheel_position
steering_feedback_valid
steering_angle
steering_velocity
drive_enabled
steering_enabled
fault_code
quality
```

轮子位置是驱动启动以来的累计弧度，不截断到 `2*pi`。`header.stamp` 是反馈快照的发布时间，`drive_sample_stamp` 和 `steering_sample_stamp` 分别是编码器与舵机的实际采样时间，二者必须使用 ROS 时钟域。

`feedback.max_sample_skew_s` 定义两组反馈允许的最大采样时间差。超过该值时，发布者必须设置 `DataQuality.status=DEGRADED` 和 `FLAG_TIME_SKEW`；依赖闭环执行状态的模块必须停止闭环运动，不能把时间错位的数据拼成“同一时刻”状态。

`/control/odom` 使用 ROS 2 标准 `nav_msgs/msg/Odometry`，不再自定义重复结构。坐标约定固定为 `header.frame_id=odom`、`child_frame_id=base_link`，因此 pose 表示 AGV 在 `odom` 中的位姿，twist 表示 AGV 在 `base_link` 中的速度。

Gazebo 可以从仿真世界状态生成 odometry，STM32 可以从编码器和舵机反馈结合底盘运动学生成 odometry，但两者必须输出完全相同的 frame、单位、方向和消息类型。`/control/odom` 与 `/chassis/feedback` 应使用同一时钟域；不能用一个时间戳的运动状态去配另一个时间的执行状态。

## 底盘运动学参数

机械约束是底盘配置，不属于实时 `WheelCommand`。`config/chassis_kinematics.yaml` 提供统一参数契约，包含：

- 轮半径、轮距和转向旋转中心相对 `base_link` 的位置。
- 左右驱动轮方向符号、最大角速度、比例和偏移标定。
- 舵机机械零位、角度范围、最大角速度和位置容差。
- 底盘最大线速度、横向速度和角速度。
- 反馈超时、采样时间差上限和命令有效期范围。

当前文件中的 `null` 是强制待标定值。底盘运动学节点收到不完整配置时必须拒绝启动或拒绝生成命令，不能静默填默认值。实车参数应通过机械测量和标定确定，不能把示例值当作真值。

## 参考轨迹

`ReferenceTrajectory` 必须原子发布整条轨迹。每个 `ReferenceTrajectoryPoint` 包含：

```text
time_from_start
pose
vx, vy, wz
```

约束如下：

1. 第一个点的 `time_from_start` 必须为零。
2. 所有点的 `time_from_start` 必须严格递增。
3. `ReferenceTrajectory.header.stamp` 是整条轨迹的绝对起始时间；第 `i` 点的绝对执行时间为 `header.stamp + points[i].time_from_start`。
4. pose 使用 `ReferenceTrajectory.header.frame_id`，速度使用 `target_frame_id`。
5. 每个轨迹携带单调递增的 `sequence` 和绝对 `valid_until`。
6. NMPC 可以在相邻时间点之间插值，但必须保持原绝对时间轴，不能通过重新起算时间戳来掩盖延迟。
7. 新轨迹通过校验后原子替换旧轨迹。无效的新轨迹被拒绝；如果没有仍然有效的旧轨迹，NMPC 必须停止跟踪。
8. 如果当前时间晚于 `header.stamp` 但仍在轨迹覆盖范围内，NMPC 从当前时刻对应的插值点开始跟踪，不执行已经过去的参考点。
9. 当前时间超过最后一个轨迹点、超过 `valid_until`、轨迹为空、时间倒退或 frame 不一致时，NMPC 必须停止跟踪。
10. 生产者可以是独立路径规划器；任务管理器不是唯一合法的轨迹生产者。

`TargetPose` 表达最终任务目标，`ReferenceTrajectory` 表达控制器当前应跟踪的时序参考，两者职责不能混用。

## 数据质量

`DataQuality` 不只描述“有没有数据”，还描述数据能否安全地用于控制：

| 字段 | 用途 |
| --- | --- |
| `status` | `GOOD`、`DEGRADED`、`INVALID`、`STALE` 或 `UNKNOWN` |
| `confidence` | 生产者的归一化质量评分，不是未经校准的概率 |
| `completeness` | 实际观测元素数 / 期望元素数，范围 0 到 1 |
| `flags` | 低置信度、缺失、超时、传感器故障、时钟偏差等位标志 |
| `valid_until` | 该结果允许被消费的截止时间 |
| `source` | 稳定的生产者标识 |
| `reason` | 降级、无效或故障的具体原因 |

`confidence=0.95` 只表示生产者评分为 0.95，不表示结果有 95% 的统计概率正确，除非模型已经经过明确校准和验证。

每个消费者必须定义自己的质量处理策略。建议基线已写入 `topic_contract.yaml`：

- 任务管理：`GOOD` 正常推进；`DEGRADED` 等待或降低任务范围；无效或过期时不推进相关任务。
- 定位：`GOOD` 正常更新；`DEGRADED` 降低权重并标记位姿降级；无效或过期时拒绝测量。
- NMPC：`GOOD` 正常跟踪；`DEGRADED` 降速或请求重新观测；无效或过期时停止依赖该输入的运动。
- DWB：`GOOD` 正常导航；`DEGRADED` 降低速度和间隙；无法建立安全结论时停止。

协方差只有在 `covariance_valid=true` 时才可使用，并且必须是有限、对称、半正定的数值，不能包含 `NaN`、无穷大或负方差。消费者不能只检查数组是否非空。

## 安全和 QoS

建议 QoS：

| 数据 | Reliability | Durability | Depth |
| --- | --- | --- | --- |
| 感知 | Best effort | Volatile | 1 |
| 定位、里程计、目标、轨迹 | Reliable | Volatile | 1 |
| 控制器提议、最终运动命令、轮组命令 | Reliable | Volatile | 1 |
| 底盘反馈 | Reliable | Volatile | 1 |
| 控制器状态、举升状态 | Reliable | Transient local | 1 |
| 安全状态 | Reliable | Volatile | 1 |

安全策略是失败关闭：

- 缺失、超时、未知或无效的 `/safety/status` 都视为禁止运动。
- 只有 `motion_permitted == true`、`emergency_stop == false`、`emergency_stop_latched == false` 且 `reset_required == false` 才允许运动。
- `/safety/status` 使用 `Volatile`，新启动节点不能收到历史安全许可，必须等待当前安全模块发布新的有效状态。
- 急停条件必须锁存。即使导致急停的故障已经消失，也不能自动恢复 `motion_permitted`。
- `reset_required=true` 时只允许由 Safety Supervisor 或明确授权的物理复位链路解除锁存；普通控制器、任务管理和监控节点无权清除。
- 复位通过后先报告 `STATE_RESET_IN_PROGRESS`，相关控制器和执行器重新初始化，再由安全模块发布新的 `STATE_NORMAL` 状态。
- 软件安全 topic 不能替代独立的硬件急停链路。真实急停必须由硬件或安全控制器直接切断动力。
- `/chassis/feedback` 或 `/control/odom` 过期时，闭环运动必须停止，不能继续执行最后一条有效命令。

## 多 AGV 扩展

单台 AGV 的 `VehiclePose` 不能表示被共同搬运的汽车。双 AGV 阶段应由 Coordination Manager 新增 `/coordination/vehicle_state`，分别表达汽车位姿、前 AGV 状态、后 AGV 状态、相对位姿、运输状态和协同质量。

该接口在当前版本中只保留概念，不作为 P0 契约实现，避免在需求尚未稳定时提前冻结字段。

## 构建和检查

```bash
cd /home/sxl/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select agv_interfaces
source install/setup.bash
ros2 interface show agv_interfaces/msg/MotionCommand
ros2 interface show agv_interfaces/msg/WheelCommand
ros2 interface show agv_interfaces/msg/ChassisFeedback
ros2 interface show nav_msgs/msg/Odometry
```

## 演进规则

- 当前契约版本记录在 `package.xml` 和 `topic_contract.yaml`，所有生产者与消费者应锁定一致版本。
- 不重用已有字段和枚举数值，不改变已存在字段的单位、坐标系或含义。
- 新增字段必须具有安全的零值语义，并在 README 和 topic contract 中说明。
- 删除字段、修改类型、改变数组含义或改变枚举数值属于破坏性变更，需要升级接口主版本。
