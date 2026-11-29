# One complete perception frame. header.stamp is the measurement acquisition
# time, not the time at which this ROS message was generated.
std_msgs/Header header

# Monotonically increasing output sequence; gaps indicate dropped frames.
uint64 sequence
WheelDetection[] detections

# Aggregate quality for the frame. Each detection also has its own quality.
DataQuality quality
