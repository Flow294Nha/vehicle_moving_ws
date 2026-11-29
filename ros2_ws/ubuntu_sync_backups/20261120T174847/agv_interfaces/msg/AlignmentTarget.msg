# Stable alignment target derived from tire-center observations.
#
# tire_center_stable means the detector considers the target stable for its
# configured hold interval. It is not a probability or confidence value.
# target_pose.header supplies the target frame and source timestamp.
geometry_msgs/PoseStamped target_pose
uint64 sequence
bool tire_center_stable
