# 2026-11-22 同源控制与双执行分支调整日志

## 1. 本轮目标

建立一套决策与控制栈，同时服务 Gazebo 仿真和 STM32 实车执行：

- 决策、控制器仲裁和底盘运动学只运行一套。
- 在同一机械命令边界上同时向 sim 和 real 驱动分发。
- 仿真与实车驱动只负责平台相关的协议转换。
- 控制器只接收一个明确的反馈源，禁止 sim/real 状态无仲裁混用。

## 2. 确定的数据流

```text
/control/nav_command ----+
                         +--> MotionSelector
/control/nmpc_command ---+         |
                                   v
                            /control/command
                                   |
                                   v
                          ChassisKinematics
                                   |
                                   v
                        /chassis/wheel_command
                                   |
                         CommandDispatcher
                          /             \
                         v               v
              /sim/chassis/...     /real/chassis/...
                     |                   |
               GazeboDriver         Stm32Driver
                     |                   |
          /sim/chassis/feedback   /real/chassis/feedback
          /sim/control/odom       /real/control/odom
                     \                   /
                      FeedbackSelector
                              |
                    /chassis/feedback
                    /control/odom
```

`WheelCommand` 是 sim/real 的同源执行边界。`/cmd_vel` 和
`/cmd_vel_smoothed` 只保留为 Nav2 内部或独立仿真兼容链路，不作为正式双驱动契约。

## 3. 新增执行模式

| 模式 | 命令分支 | 控制反馈 | 用途 |
| --- | --- | --- | --- |
| `sim_only` | sim | sim | 纯仿真 |
| `real_only` | real | real | 实车 |
| `shadow` | sim + real | 必须显式选择一个 | 实车运行、仿真影子对比 |

`shadow` 模式只共享命令，不共享反馈。控制闭环只能使用
`active_feedback_source` 指定的单一来源。

## 4. 新增和修改内容

### 新增 `agv_execution`

- `MotionSelector`
  - 订阅 `/control/nav_command`、`/control/nmpc_command`。
  - 发布 `/control/command` 和 `/control/active_controller`。
  - 提供 `/control/select_dwb`、`/control/select_nmpc` 服务。
- `ChassisKinematics`
  - 将 `MotionCommand` 转换为唯一的 `WheelCommand`。
  - 使用实测轮组几何：半径 `0.04 m`、轮距 `0.27 m`。
- `CommandDispatcher`
  - 校验 frame、时间戳、TTL、有限数值和运动学状态。
  - 支持 sim/real 单分支或 shadow 双分支。
  - 可选接入 `SafetyStatus`，生产模式要求设置 `require_safety:=true`。
- `FeedbackSelector`
  - 只选择一个 sim/real 的 `ChassisFeedback` 和 `Odometry` 来源。
  - 严格检查 `base_link`、`odom -> base_link` frame。
- `dual_driver.launch.py`
  - 一条 launch 启动上述四个节点。

### 接口契约

- `agv_interfaces/config/topic_contract.yaml` 新增 `execution_contract`。
- 新增 namespaced 执行话题：
  - `/sim/chassis/wheel_command`
  - `/real/chassis/wheel_command`
  - `/sim/chassis/feedback`
  - `/real/chassis/feedback`
  - `/sim/control/odom`
  - `/real/control/odom`
- 底盘实测几何同步到 `chassis_kinematics.yaml`。

### DWB 适配层

- `dwb_motion_adapter` 改为发布当前契约要求的
  `/control/nav_command` `MotionCommand`。
- 车体速度直接写入 `vx/vy/wz`，不再在 DWB 适配层错误生成轮速。
- 控制器状态改为当前契约的 `ControllerStatus`。

## 5. 验证结果

### 构建

以下包构建成功：

```text
agv_interfaces
agv_execution
motion_controller
```

### 自动测试

```text
agv_interfaces: 6 passed
agv_execution: 5 passed
```

验证覆盖：

- 三个执行模式的分支选择。
- sim/real 单一反馈源约束。
- 前向运动轮速计算。
- 原地偏航差速轮速计算。
- 接口契约中的 canonical command 和单一反馈策略。

### Shadow 分发实测

向 `/chassis/wheel_command` 发布同一条命令后，两个分支收到完全相同的数据：

```text
received {'sim': 1, 'real': 1}
values {'sim': (1.25, 1.75, 0.1),
        'real': (1.25, 1.75, 0.1)}
```

## 6. 当前限制

- Gazebo 驱动尚未改为消费 `/sim/chassis/wheel_command`。
- Gazebo 驱动尚未发布 `/sim/chassis/feedback` 和 `/sim/control/odom`。
- STM32 驱动尚未实现，需要串口/CAN 帧协议、校验方式和反馈字段。
- 旧 `motion_controller_node` 仍引用已废弃的 `DriveCommand` 和
  `MotionControlState`，应由 `agv_execution` 的 selector/kinematics 替代，
  不应继续进入正式链路。
- `shadow` 命令会同时进入 real 分支。实车启用前必须确认 real driver 的
  硬件使能、安全状态、TTL 和物理急停均独立有效。
- 接触物理仿真中的轮地滑移、舵机摩擦和低精度末端定位仍需继续标定。

## 7. 启动命令

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch agv_execution dual_driver.launch.py \
  execution_mode:=sim_only \
  active_feedback_source:=sim \
  active_controller:=dwb \
  use_sim_time:=true
```

Shadow 模式：

```bash
ros2 launch agv_execution dual_driver.launch.py \
  execution_mode:=shadow \
  active_feedback_source:=real \
  active_controller:=dwb
```

## 8. 下一步

1. 将 Gazebo 驱动迁移到 `/sim/chassis/wheel_command` 输入。
2. 让 Gazebo 驱动发布 `/sim/chassis/feedback` 和 `/sim/control/odom`。
3. 按 STM32 协议实现 real driver。
4. 将主 launch 切换到 `MotionSelector -> ChassisKinematics -> Dispatcher`。
5. 增加 sim/real 影子误差记录和发布。
6. 启用 SafetyStatus 强制校验并完成硬件急停联锁测试。
