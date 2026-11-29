# Current target for the motion controller.
#
# target_pose.pose is expressed in header.frame_id and points at the desired
# origin/orientation of target_frame_id. desired_twist is expressed in
# target_frame_id. Use ReferenceTrajectory when timing and look-ahead matter.
std_msgs/Header header
string target_frame_id
uint64 sequence
builtin_interfaces/Time valid_until
geometry_msgs/PoseWithCovariance target_pose
geometry_msgs/Twist desired_twist
bool covariance_valid
DataQuality quality
