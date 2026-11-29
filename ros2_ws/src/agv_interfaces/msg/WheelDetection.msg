# One wheel-center observation.
#
# center is expressed in WheelDetectionArray.header.frame_id. Units are meters.
# Consumers that need chassis coordinates must transform using TF; producers
# must not silently change the interpretation of this field.
WheelIdentity wheel
geometry_msgs/Point center

# 3x3 row-major covariance of center [x, y, z], in m^2.
# covariance_valid distinguishes "not estimated" from a genuinely exact point.
float64[9] position_covariance
bool covariance_valid

# Detected wheel radius in meters. Zero means that the radius is unavailable.
float64 radius

DataQuality quality
