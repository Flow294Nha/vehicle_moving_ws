# Validity of one measurement or one producer result.
#
# status is the primary fail-closed decision. Each consumer must define how it
# handles every level. confidence and completeness are normalized to
# [0.0, 1.0] and must not be used as substitutes for status.
uint8 STATUS_UNKNOWN=0
uint8 STATUS_GOOD=1
uint8 STATUS_DEGRADED=2
uint8 STATUS_INVALID=3
uint8 STATUS_STALE=4
uint8 status

# Producer quality score in [0.0, 1.0]. This is not a calibrated probability
# unless the producer explicitly documents model calibration and validation.
# Zero does not mean invalid by itself.
float32 confidence

# Observed required elements divided by expected required elements.
float32 completeness

# Bit mask; consumers should preserve unknown bits for forward compatibility.
uint16 FLAG_NONE=0
uint16 FLAG_LOW_CONFIDENCE=1
uint16 FLAG_INCOMPLETE=2
uint16 FLAG_OUT_OF_RANGE=4
uint16 FLAG_TIMEOUT=8
uint16 FLAG_SENSOR_FAULT=16
uint16 FLAG_CLOCK_SKEW=32
uint16 FLAG_CALIBRATION_INVALID=64
uint16 FLAG_TIME_SKEW=128
uint16 flags

# Producer timestamp after which this result must not be consumed.
# A zero time means that no producer-specific deadline is supplied; consumers
# must still apply their own staleness policy based on the measurement stamp.
builtin_interfaces/Time valid_until

# Stable producer identifier, for example "front_camera" or "chassis_driver".
string source

# Empty when no additional explanation is required.
string reason
