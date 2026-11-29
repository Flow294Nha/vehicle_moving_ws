# 2026-11-28 Mission Manager 与 Arbiter 架构日志

## 目标

- 恢复 Mission Manager，并以行为树管理 IDLE / MANUAL / CRUISING / TASK /
  EXECUTING 流程。
- 将控制权仲裁独立为 `agv_arbiter`。
- DWB、NMPC 各自把算法输出转换成 `WheelCommand`。
- 停止在正式启动链中使用 `agv_execution` 的 MotionSelector 和
  ChassisKinematics。

## 新增

### `agv_arbiter`

- C++ 独立节点，负责：
  - `SetControlMode` 模式请求；
  - NAV / NMPC / MANUAL / STOP 控制权选择；
  - `switch_id` 切换；
  - 输入 `WheelCommand` 有效性检查；
  - 轮速和舵角限制；
  - 控制器超时停止；
  - 发布 `/control/command` 和 `/control/active_controller`。

### `missionmanager`

- 内置轻量行为树运行时，不依赖外部行为树库；
- 使用 `ReactiveSelector` 支持 IDLE / MANUAL / CRUISING / TASK /
  EXECUTING 优先级切换；
- 通过标准 `std_srvs/Trigger` 提供模式入口：
  - `/mission/enter_idle`
  - `/mission/enter_manual`
  - `/mission/enter_cruising`
  - `/mission/enter_task`
- 通过 `/mission/target_pose` 接收目标；
- 通过 `SetControlMode` 请求 Arbiter 切换控制权；
- 通过 `/control/target_pose` 向 NMPC 下发任务目标；
- 通过 `/nmpc/reached` 和 `/control/odom` 判断任务完成。

### `agv_interfaces`

- `ControllerStatus.msg` 增加 `CONTROLLER_MANUAL`；
- 新增 `SetControlMode.srv`；
- 接口版本升级到 `0.4.0`。

## 修改

- DWB adapter 由输出 `MotionCommand` 改为输出 `WheelCommand`。
- NMPC 由输出 `MotionCommand` 改为输出 `WheelCommand`。
- `robot_gazebo/sim_chassis_driver.py` 直接消费 `/control/command`，
  并直接发布 `/chassis/feedback` 和 `/control/odom`。
- `robot_gazebo/launch/physics.launch.py` 不再启动 `agv_execution`，
  改为启动 `agv_arbiter` 和 `mission_manager`。

## 当前控制链

```text
Mission Manager
    |
    | SetControlMode
    v
agv_arbiter
    |
    | /control/command
    v
sim_chassis_driver
    |
    v
Gazebo
```

DWB 和 NMPC 都直接输出 `WheelCommand`：

```text
Nav2 /cmd_vel
  -> DWB adapter
  -> /control/nav_command

NMPC
  -> /control/nmpc_command

Manual Twist
  -> /control/manual_command（暂未接入生产者）
```

Arbiter 只放行当前模式对应的输入。

## 验证

- `agv_interfaces`：6 个契约测试通过；
- `agv_arbiter`：2 个 gtest 测试通过；
- `missionmanager`：2 个行为树测试通过；
- `motion_controller`、`robot_nmpc`、`missionmanager`、`agv_arbiter`
  均完成构建。
- 运行级烟雾测试确认 `/control/set_control_mode` 可正常切换，NAV 请求返回
  新 `switch_id`；
- 修正了 STOP 模式确认条件，Mission Manager 不再重复请求 STOP。

## 尚未完成

- MANUAL 模式尚未接入具体手动输入节点。
- CRUISING/TASK 的完整 Nav2 实际导航联调尚未执行。
- 夹爪和举升命令尚未接入。
- `agv_execution` 源码暂保留，但已不在正式启动链中。
- STM32 通信超时和硬件急停仍需独立实现。
