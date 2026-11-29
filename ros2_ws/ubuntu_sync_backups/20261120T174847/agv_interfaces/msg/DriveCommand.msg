# The single actuator-facing command produced by MotionController.
#
# source_motion_sequence identifies the selected MotionCommand. The driver must
# reject expired commands, unknown sources, and stale switch generations.
std_msgs/Header header
uint64 sequence
uint64 switch_id
uint64 source_motion_sequence
builtin_interfaces/Time valid_until

uint8 SOURCE_DWB=1
uint8 SOURCE_NMPC=2
uint8 source_controller

# Wheel angular velocities in rad/s.
float64 left_wheel_velocity
float64 right_wheel_velocity

# Absolute steering target in rad and the allowed steering speed in rad/s.
float64 steering_angle_target
float64 steering_velocity_limit
