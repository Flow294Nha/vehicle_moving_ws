# 2026-11-22 系统控制链清理记录

## 目标

- 删除无法启动、重复或已被替代的控制路径。
- 让 sim 与 real 共享同一套 MotionCommand/WheelCommand 契约。
- 保持 Gazebo 运动来自轮胎接触力。
- 保留独立的外围任务、定位和 sim-to-sim 工具。

## 新增或接通

- 新增 `robot_gazebo/sim_chassis_driver.py`：
  - 消费 `/sim/chassis/wheel_command`
  - 发布 `cmd_drive` 和 `steering_target`
  - 发布 `/sim/chassis/feedback`
  - 发布 `/sim/control/odom`
- `MotionCommand` 增加 NMPC 舵角覆盖字段：
  - `steering_override_valid`
  - `steering_angle_target`
  - `steering_velocity_limit`
- `agv_execution` 补全控制器状态心跳和跨模式反馈源校验。
- `CommandDispatcher` 在输入超时或无效时发布 fail-closed 停止命令。
- 修复倒车斜向的轮组方向符号错误。
- `robot_bringup/robot.launch.py` 改为启动 canonical contact-physics 链路。
- `perimeter_sim_to_sim.launch.py` 改为通过 DWB adapter 和 agv_execution 进入 Gazebo。

## 删除

- `motion_controller_node`、`controller_core` 及其测试。
- 旧 `DriveCommand` Gazebo 桥。
- 旧 `physics_bridge.py`。
- `missionmanager` 和 `mission_integration.launch.py`。
- 空的 `robot_control`、`robot_navigation`、`robot_perception`、`robot_hardware` 包。
- 依赖已删除消息的 `AlignmentTarget` 发布器和旧接口契约。
- NMPC legacy `/cmd_wheel` 发布路径。

删除前备份：

```text
/tmp/agv_cleanup_backup_20261122_1842.tar.gz
/tmp/agv_cleanup_empty_packages_20261122_1845.tar.gz
/tmp/agv_stale_install_20261122_1849/
/tmp/agv_perimeter_nmpc_stale_20261122_1848/
```

## 验证

- `agv_interfaces`、`agv_execution`、`robot_nmpc`、`agv_perimeter_nmpc`
  单元测试通过。
- Gazebo canonical 闭环从 `(4.35, 0.0)` 到达 `(3.6, 0.0)`：
  - 位置误差约 1.88 cm
  - 朝向误差约 0.004 rad
  - NMPC 单步求解约 17-45 ms
- `auto_reset=false` 时到达后保持停止，不再被 episode timeout 重置。
- 运行时 `/cmd_wheel` 不存在，`/cmd_vel` 只进入 DWB adapter。

## 仍需完成

- 实现真实 STM32 驱动和 `/real/chassis/*` 分支。
- 增加 launch-test 级端到端回归。
- 标定 `a=0.15 m`、质量、惯量和接触摩擦。
- 对 `base_footprint/base_link` 在外部 Nav2 配置中的引用做进一步统一。
