# Low-level execution feedback from the Gazebo driver or STM32 driver.
#
# This is intentionally separate from /control/odom: odometry describes the
# vehicle, while this message describes the actual drive and steering hardware.
# Wheel velocities are angular velocities in rad/s. Steering angle and velocity
# are in rad and rad/s relative to the calibrated mechanical zero. Wheel
# positions are cumulative rad from driver start and are not wrapped to 2*pi.
#
# header.stamp is the time at which this feedback snapshot was produced and
# must not be earlier than either sample stamp. If the two sample stamps differ
# by more than feedback.max_sample_skew_s from chassis_kinematics.yaml, the
# producer must report DEGRADED quality with FLAG_TIME_SKEW.
#
# header.frame_id must be base_link.
std_msgs/Header header
uint64 sequence

# Actual encoder and steering sample times in the ROS clock domain.
builtin_interfaces/Time drive_sample_stamp
builtin_interfaces/Time steering_sample_stamp

bool drive_feedback_valid
float64 left_wheel_velocity
float64 right_wheel_velocity
float64 left_wheel_position
float64 right_wheel_position

bool steering_feedback_valid
float64 steering_angle
float64 steering_velocity

# Actual hardware enable states, not requested command states.
bool drive_enabled
bool steering_enabled

# Zero means that no active chassis fault is reported.
uint32 fault_code
DataQuality quality
