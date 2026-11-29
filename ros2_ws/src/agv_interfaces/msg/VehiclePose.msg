# Vehicle pose expressed in header.frame_id, with child_frame_id identifying
# the vehicle frame. Pose follows REP-103: x forward, y left, z up.
std_msgs/Header header
string child_frame_id
uint64 sequence
geometry_msgs/PoseWithCovariance pose

# Covariance is row-major [x, y, z, roll, pitch, yaw]. If false, ignore it.
bool covariance_valid
DataQuality quality
