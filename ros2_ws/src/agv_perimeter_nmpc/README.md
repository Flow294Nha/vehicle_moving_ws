# Perimeter to NMPC integration

This package runs the exterior staging task on the existing ROS 2 Humble and
Gazebo Classic NMPC stack. It keeps the NMPC controller as the only actuator
owner and does not start the Jazzy Nav2 environment.

## Control flow

```text
perimeter geometry
    -> /perimeter/staging_markers
    -> /control/target_pose (TargetPose)
    -> nmpc_sim_node
    -> /control/nmpc_command (MotionCommand)
    -> Motion Selector + Chassis Kinematics
    -> /chassis/wheel_command
    -> Gazebo Classic / STM32 driver
    -> /nmpc/reached
    -> report.json + RESULT
```

The task publishes a `TargetPose` with an explicit expiry and quality status.
It refreshes the target while waiting for completion. NMPC consumes
`/control/odom` and `/chassis/feedback` when available and publishes body
velocities in `MotionCommand`; it no longer owns wheel or steering execution.
If IPOPT reports an unacceptable solver status, the integration launch
publishes zero commands and the task fails instead of continuing with the
previous command.

Gazebo execution uses the canonical `WheelCommand` path through
`agv_execution`. Legacy `/cmd_wheel` is not used by the current simulator.

## Build

```bash
cd /media/sxl/Data/vehicle_moving_ws/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to agv_perimeter_nmpc
source install/local_setup.bash
```

## Run the verified front-staging scene

```bash
ros2 launch agv_perimeter_nmpc perimeter_nmpc_demo.launch.py \
  gui:=true run_task:=true side:=front
```

## Interactive drag-and-drive test

Start the scene without an initial target, drag the AGV in Gazebo, then select
the parked vehicle's front or rear staging pose:

```bash
ros2 launch agv_perimeter_nmpc perimeter_interactive.launch.py gui:=true
ros2 service call /perimeter/select_front std_srvs/srv/Trigger "{}"
# or
ros2 service call /perimeter/select_rear std_srvs/srv/Trigger "{}"
```

The selected target is published continuously to `/control/target_pose`.
After the AGV settles, drag it again and select either service. Clear an active
target and stop NMPC with:

```bash
ros2 service call /perimeter/clear_target std_srvs/srv/Trigger "{}"
```

## Run without NMPC

The Humble/Gazebo Classic adapter uses the perimeter geometry, a local planar
A* planner, a staged path follower, and a dedicated final yaw-alignment phase.
It never starts NMPC and controls the existing Gazebo bridge directly.

```bash
cd /media/sxl/Data/vehicle_moving_ws/ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch agv_perimeter_nmpc perimeter_classic.launch.py \
  gui:=true side:=front
```

The task stores its plan and result under `~/.ros/agv_perimeter_classic/`.
The staged controller first aligns to the path, follows it at reduced speed,
then stops translation and rotates to the vehicle heading. Acceptance requires
position error at most `0.15 m`, heading error at most `0.10 rad`, and a
confirmed stop.

The AGV starts near the NMPC-proven pose `(4.35, 0.55, -2.75)`. The parked
vehicle center is `(-0.888, 0.0)` and its front staging point is `(3.0, 0.0)`.
The scene marker positions use the current AGV dimensions `1.50 x 1.28 m`,
vehicle dimensions `4.676 x 1.848 m`, and a `0.80 m` staging gap.

The parked vehicle is a static car-shaped mockup with a suspended lower body,
front and rear axles, and four tires using the supplied reference dimensions:
radius `0.34 m`, width `0.22 m`, and hub radius `0.19 m`. The lower body starts
at `z=0.52 m`; four short struts connect it to the tire hubs so the underbody
clearance is explicit.

Headless verification:

```bash
ros2 launch agv_perimeter_nmpc perimeter_nmpc_demo.launch.py \
  gui:=false run_task:=true side:=front
```

## Rear staging

The rear staging target is geometrically generated at `(-4.776, 0.0)`. Start
the AGV behind the vehicle and pointing roughly toward the parking point:

```bash
ros2 launch agv_perimeter_nmpc perimeter_nmpc_demo.launch.py \
  gui:=true run_task:=true side:=rear \
  spawn_x:=-7.0 spawn_y:=0.55 spawn_yaw:=0.0
```

This rear pose is available for experimentation. The verified end-to-end test
for this first integration is the front scene.

## Outputs

Each task writes:

- terminal `RESULT: {...}` JSON
- `~/.ros/agv_perimeter_nmpc/<run>/report.json`
- `/perimeter/staging_markers` visualization marker

Accepted examples include position error below `0.15 m`, heading error below
`0.10 rad`, fresh odometry, and a confirmed stop. The current scope is planar
geometry plus NMPC/Gazebo integration. NavFn global planning, CfC dynamic
prediction, and hardware validation are still separate follow-up stages.
