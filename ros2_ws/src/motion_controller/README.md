# motion_controller

Navigation-controller adapters.

## Active node

`dwb_motion_adapter` converts DWB/Nav2 `/cmd_vel`
(`geometry_msgs/msg/Twist`) into `/control/nav_command`
(`agv_interfaces/msg/WheelCommand`).

Controller arbitration belongs to `agv_arbiter`. Chassis kinematics has been
moved into this adapter and the NMPC output boundary. The former
`motion_controller_node`, `DriveCommand`, and `MotionControlState` path was
removed because it duplicated the canonical execution stack and depended on
obsolete interfaces.
