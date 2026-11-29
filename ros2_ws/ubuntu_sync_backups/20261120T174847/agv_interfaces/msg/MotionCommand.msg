# One controller proposal in the shared DWB/NMPC motion-command channel.
#
# The active source must match the MotionController's current source_controller.
# sequence is monotonic per source instance. switch_id is the MotionController
# generation and rejects commands produced before the latest source switch.
std_msgs/Header header
uint64 sequence
uint64 switch_id
builtin_interfaces/Time valid_until

uint8 SOURCE_DWB=1
uint8 SOURCE_NMPC=2
uint8 source_controller

# Wheel angular velocities in rad/s and steering angle rate in rad/s.
float64 left_wheel_velocity
float64 right_wheel_velocity
float64 steering_rate
