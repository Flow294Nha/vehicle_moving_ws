# Perception, Localization, Manual Control, Chassis Driver & Nav2 Integration (`feat/perception-nav-integration`)

This branch completes the end-to-end software loop from 2D LiDAR tire detection through vehicle pose estimation, two-stage corridor-safe underbody docking, Nav2/NMPC mission orchestration, manual teleop takeover, `agv_arbiter` command gating, and a mockable STM32 chassis driver + safety supervisor.

## Added / Updated Components

| Package | Component | Purpose |
| :--- | :--- | :--- |
| `agv_wheel_perception` | `wheel_detector_node` | 2D LiDAR tire-circle detector with AGV self-footprint exclusion box (`enable_self_filter`), publishing `/perception/wheel_detections` (`WheelDetectionArray`, `best_effort/volatile/depth=1`) and optional `/control/target_pose` |
| `agv_wheel_perception` | `vehicle_pose_estimator` | Subscribes `/perception/wheel_detections` + `/control/odom`, publishes `/localization/vehicle_pose` (`VehiclePose`, `reliable/volatile/depth=1`) and optional `/mission/target_pose` (`PoseStamped`) for `mission_manager` |
| `agv_wheel_perception` | `docking_stages.py` | Two-stage underbody docking planner (`PRE_ALIGN` outside tires -> `FINAL_INSERT` straight down axle centerline with corridor lateral/yaw drift abort) for the tight 4.6 cm-per-side tire gap |
| `agv_chassis_driver` | `stm32_chassis_driver` | Mockable STM32 driver + `SafetySupervisor` + CRC-16/MODBUS binary serial codec; consumes `/control/command`, publishes `/chassis/feedback`, `/control/odom`, `/safety/status` (with latched e-stop & authorized reset), and `/lifting/status` |
| `motion_controller` | `manual_motion_adapter` | Converts `/manual/cmd_vel` (`Twist`) into `/control/manual_command` (`WheelCommand`) with deadband, velocity clamping, timeout clearing, and `switch_id` gating |
| `missionmanager` | `mission_node.py` | Replaced blocking `rclpy.spin_once()` inside `_on_timer` with non-blocking `NavigateToPose` goal future polling; guarded `SetControlMode` client calls with `service_is_ready()` + 1.0 s timeout retry; avoided spamming duplicate mode requests during `STATE_TRANSITIONING`; cleared `nmpc_reached` on step reset; populated `DataQuality.STATUS_GOOD` on `/control/target_pose` |
| `agv_arbiter` | `arbiter_node.cpp` | Configured `/control/active_controller` with `transient_local` QoS per `topic_contract.yaml`, added periodic 10 Hz status heartbeat (`status_publish_period_s`), and made duplicate `SetControlMode` requests for the already-in-progress target mode idempotent (fixes `STATE_TRANSITIONING` livelock) |
| `robot_gazebo` | `physics.launch.py` | Fixed string `"true"` -> bool `True` for `mission_manager` `use_sim_time` and added `use_sim_time: True` to `agv_arbiter` so sim-clock `valid_until` validation matches |
| `robot_nmpc` | `nmpc_sim_node.py` | Reused pre-solve `switch_id` when publishing solved wheel commands so valid solves taking > 0.5 s are not silently dropped |
| `sci_dwb_msgs` / `sci_dwb_critics` | `SpatiotemporalObstacleCritic` | C++ Nav2 `dwb_core::TrajectoryCritic` plugin with OBB collision clearance & occlusion braking envelope (plus full-scale AGV config snippet) |

## Live Gazebo 3D Engineering Findings for Hardware / Control Alignment

1. **URDF / Real-Robot LiDAR Placement**: In `robot_description/urdf/robot_physics.urdf.xacro`, `laser_link` at `(0, 0)` shares the same height as `servo_housing_link` at `(+0.15, 0)` (`r=0.055 m`), casting a `±21.5°` forward blind shadow. On the physical AGV, mount the 2D LiDAR elevated above or forward of the steering servo housing.
2. **Tight Tire-Corridor Clearance**: A standard sedan front axle leaves `~1.38 m` clear inner gap for our `1.288 m`-wide AGV (`~4.6 cm` per side). Use two-stage pre-alignment (`DockingStagePlanner`) or explicit tire-corridor constraints in NMPC before final straight-in underbody insertion.

## Build & Verify (ROS 2 Humble)

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  agv_interfaces agv_arbiter motion_controller missionmanager robot_nmpc \
  agv_wheel_perception agv_chassis_driver sci_dwb_msgs sci_dwb_critics
source install/setup.bash
colcon test --packages-select \
  agv_interfaces agv_arbiter motion_controller missionmanager robot_nmpc \
  agv_wheel_perception agv_chassis_driver sci_dwb_critics
colcon test-result --all
```

## Launch Commands

```bash
# 1. Perception + vehicle localization (and optionally feed /mission/target_pose)
ros2 launch agv_wheel_perception wheel_perception.launch.py publish_mission_target:=true standoff_distance_m:=0.40

# 2. Manual teleop adapter (active only after /mission/enter_manual)
ros2 run motion_controller manual_motion_adapter

# 3. Mock STM32 chassis driver & safety supervisor (x86/WSL development mode)
ros2 launch agv_chassis_driver chassis_driver.launch.py transport_mode:=mock
```
