# robot_nmpc

ROS 2 adapter for the project NMPC controller.

## Interface

The primary interface follows the current `agv_interfaces` contract:

| Direction | Topic | Type |
| --- | --- | --- |
| Subscribe | `/control/target_pose` | `agv_interfaces/msg/TargetPose` |
| Subscribe | `/control/odom` | `nav_msgs/msg/Odometry` |
| Subscribe | `/chassis/feedback` | `agv_interfaces/msg/ChassisFeedback` |
| Subscribe | `/control/active_controller` | `agv_interfaces/msg/ControllerStatus` |
| Publish | `/control/nmpc_command` | `agv_interfaces/msg/MotionCommand` |

`MotionCommand` contains body velocities (`vx`, `vy`, `wz`) and an explicit
steering override carrying the NMPC steering target for the next control step.
Chassis Kinematics and the Motion Selector remain downstream; NMPC never
publishes the legacy `/cmd_wheel` topic.

The default configuration requires Motion Selector authorization and consumes
only canonical `/control/odom` and `/chassis/feedback`.
