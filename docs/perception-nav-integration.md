# Perception, Localization, Manual Control & Nav2 Integration (`feat/perception-nav-integration`)

This branch completes the end-to-end software loop from 2D LiDAR tire detection through vehicle pose estimation, Nav2/NMPC mission orchestration, manual teleop takeover, and `agv_arbiter` command gating.

## Added / Updated Components

| Package | Component | Purpose |
| :--- | :--- | :--- |
| `agv_wheel_perception` | `wheel_detector_node` | 2D LiDAR tire-circle detector producing `/perception/wheel_detections` (`WheelDetectionArray`, `best_effort/volatile/depth=1`) and optional `/control/target_pose` |
| `agv_wheel_perception` | `vehicle_pose_estimator` | Subscribes `/perception/wheel_detections` + `/control/odom`, publishes `/localization/vehicle_pose` (`VehiclePose`, `reliable/volatile/depth=1`) and optional `/mission/target_pose` (`PoseStamped`) for `mission_manager` |
| `motion_controller` | `manual_motion_adapter` | Converts `/manual/cmd_vel` (`Twist`) into `/control/manual_command` (`WheelCommand`) with deadband, velocity clamping, timeout clearing, and `switch_id` gating |
| `missionmanager` | `mission_node.py` | Replaced blocking `rclpy.spin_once()` inside `_on_timer` with non-blocking `NavigateToPose` goal future polling; guarded `SetControlMode` client calls with `service_is_ready()` + 1.0 s timeout retry (fixes startup race wedge); cleared `nmpc_reached` on step reset; populated `DataQuality.STATUS_GOOD` on `/control/target_pose` |
| `agv_arbiter` | `arbiter_node.cpp` | Configured `/control/active_controller` with `transient_local` QoS per `topic_contract.yaml`, added periodic 10 Hz status heartbeat (`status_publish_period_s`) so `mission_manager` never spuriously times out after 0.5 s, and made duplicate `SetControlMode` requests for the already-in-progress target mode idempotent (fixes `STATE_TRANSITIONING` livelock when `mission_manager` ticks at 0.10 s == `switch_hold_s`) |
| `sci_dwb_msgs` / `sci_dwb_critics` | `SpatiotemporalObstacleCritic` | C++ Nav2 `dwb_core::TrajectoryCritic` plugin with OBB collision clearance & occlusion braking envelope (plus full-scale AGV config snippet) |

## Build & Verify (ROS 2 Humble)

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  agv_interfaces agv_arbiter motion_controller missionmanager \
  agv_wheel_perception sci_dwb_msgs sci_dwb_critics
source install/setup.bash
colcon test --packages-select \
  agv_interfaces agv_arbiter motion_controller missionmanager \
  agv_wheel_perception sci_dwb_critics
colcon test-result --all
```

The test suite includes an end-to-end 6-node ROS 2 integration test (`agv_wheel_perception/test/test_e2e_pipeline_ros2.py`) that exercises the live C++ `agv_arbiter`, `WheelDetectorNode`, `VehiclePoseEstimatorNode`, `MissionManagerNode`, `DwbMotionAdapter`, and `ManualMotionAdapter` across `IDLE -> TASK (Nav2/DWB) -> EXECUTING (NMPC) -> CRUISING -> MANUAL`.

## Launch Commands

```bash
# 1. Perception + vehicle localization (and optionally feed /mission/target_pose)
ros2 launch agv_wheel_perception wheel_perception.launch.py publish_mission_target:=true standoff_distance_m:=0.40

# 2. Manual teleop adapter (active only after /mission/enter_manual)
ros2 run motion_controller manual_motion_adapter
```
