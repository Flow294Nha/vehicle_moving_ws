# Perception & Dynamic DWB Integration (`feat/perception-nav-integration`)

This branch adds perception and dynamic-obstacle navigation packages to `ros2_ws/src/` without modifying any existing packages on `main`.

## Added Packages

| Package | Type | Purpose |
| :--- | :--- | :--- |
| `agv_wheel_perception` | `ament_python` | 2D LiDAR tire-circle detector & static axle midpoint tracker conforming to `agv_interfaces v0.4.0` and `topic_contract.yaml` |
| `sci_dwb_msgs` | `ament_cmake` | ROS 2 message definitions (`PredictedObstacle`, `PredictedObstacleArray`) for dynamic/occluded obstacle trajectories |
| `sci_dwb_critics` | `ament_cmake` | C++ Nav2 `dwb_core::TrajectoryCritic` plugin (`sci_dwb_critics::SpatiotemporalObstacleCritic`) with OBB clearance & occlusion braking envelope |

## Contract Alignment (`agv_interfaces v0.4.0`)

`agv_wheel_perception` fills the `/perception/wheel_detections` producer slot defined in `ros2_ws/src/agv_interfaces/config/topic_contract.yaml`:

- **Subscribes**:
  - `/scan` (`sensor_msgs/msg/LaserScan`, `best_effort / volatile / depth=1`)
  - `/control/odom` (`nav_msgs/msg/Odometry`, `reliable / volatile / depth=1`)
- **Publishes**:
  - `/perception/wheel_detections` (`agv_interfaces/msg/WheelDetectionArray`, `best_effort / volatile / depth=1`, `frame_id: base_link`)
  - `/control/target_pose` (`agv_interfaces/msg/TargetPose`, `reliable / volatile / depth=1`, `frame_id: odom`, `target_frame_id: base_link`) — **optional**, controlled by `publish_target_pose` (default `false` so it does not collide with `task_manager` or `alignment_target_sim`; set `publish_target_pose:=true` to replace `alignment_target_sim` with live LiDAR axle locking).
- **Service**:
  - `/perception/reset_axle_lock` (`std_srvs/srv/Trigger`) to clear the locked odom-frame axle target.

## Build & Verify (ROS 2 Humble)

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  agv_interfaces agv_wheel_perception sci_dwb_msgs sci_dwb_critics
source install/setup.bash
colcon test --packages-select agv_interfaces agv_wheel_perception sci_dwb_critics
colcon test-result --all
```

## Launch Wheel Perception

```bash
# Contract mode: publish /perception/wheel_detections only
ros2 launch agv_wheel_perception wheel_perception.launch.py

# Standalone NMPC docking mode: also publish /control/target_pose (replaces alignment_target_sim)
ros2 launch agv_wheel_perception wheel_perception.launch.py publish_target_pose:=true
```

## Using `SpatiotemporalObstacleCritic` in Nav2 DWB

Merge `ros2_ws/src/sci_dwb_critics/config/agv_spatiotemporal_critic.yaml` into your Nav2 controller configuration and add `"SpatiotemporalObstacle"` to `FollowPath.critics`.
