# System-level safety snapshot.
#
# A missing, stale, invalid, or unlatched SafetyStatus must be treated as
# permission denied by every motion-producing and motion-consuming node.
uint8 STATE_UNKNOWN=0
uint8 STATE_NORMAL=1
uint8 STATE_WARNING=2
uint8 STATE_EMERGENCY_STOP_LATCHED=3
uint8 STATE_FAULT=4
uint8 STATE_RESET_IN_PROGRESS=5

std_msgs/Header header
uint64 sequence

# safety_state is the supervisory state. emergency_stop is the immediate stop
# condition; emergency_stop_latched records that the stop condition was latched.
uint8 safety_state
bool emergency_stop
bool emergency_stop_latched

# Explicit authorization to move. This cannot override a latched emergency stop.
bool motion_permitted

# True when a latched stop or non-recoverable fault requires an authorized
# reset. Clearing the underlying fault alone must not clear this flag.
bool reset_required

# Zero means that no top-level active safety fault is reported. Individual
# active_faults entries remain available when multiple faults coexist.
uint32 fault_code

SafetyFault[] active_faults
DataQuality quality
