# Single tracked dynamic obstacle with time-indexed predicted trajectory and occlusion state.
uint32 track_id

# Elapsed seconds since last direct LiDAR/sensor observation (0.0 when directly observed).
float64 age_s

# True when directly observed in the latest sensor scan; false when coasting in occlusion.
bool observed

# Last directly observed center pose (x, y, theta) and velocity (vx, vy, 0) in header.frame_id.
geometry_msgs/Pose2D last_obs_pose
geometry_msgs/Vector3 last_obs_vel

# Oriented bounding box half-extents (meters) — YAML/tracker parameterized for sim & real robot.
float64 half_length_m
float64 half_width_m

# Assumed worst-case longitudinal braking deceleration inside occlusion (m/s^2).
float64 max_brake_decel_mps2

# Prediction horizon timestamps relative to header.stamp (pred_origin_time), in seconds.
float64[] pred_times_s

# Predicted obstacle center poses (x, y, theta) aligned 1:1 with pred_times_s.
geometry_msgs/Pose2D[] pred_poses

# Optional calibrated uncertainty radius (meters) aligned 1:1 with pred_times_s (Round 2).
float64[] pred_sigmas_m
