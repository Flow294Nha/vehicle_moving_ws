# One MPC reference sample. time_from_start must be relative to the first point,
# whose value is zero. All samples in one trajectory must share a reference
# frame; pose uses ReferenceTrajectory.header.frame_id.
builtin_interfaces/Duration time_from_start
geometry_msgs/Pose pose

# Desired body velocity in ReferenceTrajectory.target_frame_id.
# vx is forward, vy is left, and positive wz is counter-clockwise.
float64 vx
float64 vy
float64 wz
