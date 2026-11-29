# Atomic timed reference trajectory.
#
# The producer can be a path planner or task manager, but it must publish the
# entire trajectory in one message. header.stamp is the absolute trajectory
# start time. The absolute time of a point is
# header.stamp + point.time_from_start. The first offset is zero and offsets are
# strictly increasing. Poses use header.frame_id and velocities use
# target_frame_id. Stale trajectories must not be tracked after valid_until.
std_msgs/Header header
string target_frame_id
uint64 sequence
builtin_interfaces/Time valid_until
ReferenceTrajectoryPoint[] points
DataQuality quality
