# agv_execution

This package implements the single-source control and execution split:

```text
/control/nav_command ----+
                         +--> agv_motion_selector --> /control/command
/control/nmpc_command ---+
                                      |
                                      v
                           agv_chassis_kinematics
                                      |
                                      v
                          /chassis/wheel_command
```

Then one canonical mechanical command is fanned out:

```text
/chassis/wheel_command
        |
        v
agv_command_dispatcher
        |
        +--> /sim/chassis/wheel_command
        |
        +--> /real/chassis/wheel_command
```

The sim and real drivers must consume the same `WheelCommand` semantics.
Gazebo and STM32 are implementation adapters below this boundary.

The Gazebo adapter is `robot_gazebo/sim_chassis_driver.py`. It consumes
`/sim/chassis/wheel_command`, drives Gazebo only through wheel-ground contact,
and publishes `/sim/chassis/feedback` plus `/sim/control/odom`.

NMPC preserves its independent steering channel through
`MotionCommand.steering_override_valid`, `steering_angle_target`, and
`steering_velocity_limit`. DWB leaves the override invalid and lets Chassis
Kinematics derive steering from the body twist.

Feedback is deliberately not shared between both drivers:

```text
/sim/chassis/feedback ----+
                           +--> agv_feedback_selector --> /chassis/feedback
/real/chassis/feedback ----+

/sim/control/odom ---------+
                           +--> agv_feedback_selector --> /control/odom
/real/control/odom --------+
```

Execution modes:

- `sim_only`: commands go only to the sim driver; sim feedback is selected.
- `real_only`: commands go only to the real driver; real feedback is selected.
- `shadow`: identical commands go to both; exactly one feedback source is
  selected. Use `active_feedback_source:=real` for a real vehicle with a
  simulation shadow.

Run:

```bash
ros2 launch agv_execution dual_driver.launch.py \
  execution_mode:=sim_only active_feedback_source:=sim
```

Production must set `require_safety:=true` after the SafetyStatus producer is
available. The physical emergency stop remains outside ROS and must not depend
on this dispatcher.
