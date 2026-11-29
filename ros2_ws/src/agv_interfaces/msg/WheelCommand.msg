# Mechanical target produced by chassis kinematics from a MotionCommand.
#
# left_wheel_velocity and right_wheel_velocity are angular velocities in rad/s.
# Positive wheel velocity drives the vehicle forward. steering_angle and
# max_steering_velocity are in rad and rad/s relative to the calibrated
# mechanical zero. max_steering_velocity is an execution limit, not a desired
# steering rate. Wheel positions in ChassisFeedback use the same sign convention.
# OK: the requested vehicle motion is realized by this command.
# LIMITED: the motion is feasible but required saturation within configured
#          mechanical limits. Upstream must treat the response as degraded.
# UNREACHABLE: no valid command exists. Actuator targets must be zero and the
#              driver must fail closed; it must not approximate the motion.
uint8 KINEMATICS_OK=0
uint8 KINEMATICS_LIMITED=1
uint8 KINEMATICS_UNREACHABLE=2

# header.frame_id must be base_link.
std_msgs/Header header
uint64 sequence

# Correlates this mechanical command with the selected controller generation.
uint64 switch_id
uint64 source_motion_sequence

builtin_interfaces/Time valid_until

uint8 kinematics_status
float64 left_wheel_velocity
float64 right_wheel_velocity
float64 steering_angle
float64 max_steering_velocity

# Actuator enable authority is not part of WheelCommand. The driver combines
# SafetyStatus, its own hardware fault state, command validity, and
# kinematics_status before enabling the drive or steering actuator.
