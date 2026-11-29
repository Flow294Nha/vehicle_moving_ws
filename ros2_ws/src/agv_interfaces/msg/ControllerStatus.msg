# Motion Selector state and controller hand-over status.
#
# The selector is the only producer of /control/command and this status topic.
# Consumers must use switch_id and state to distinguish an active controller
# from one that is still transitioning.
uint8 CONTROLLER_UNKNOWN=0
uint8 CONTROLLER_NONE=1
uint8 CONTROLLER_DWB=2
uint8 CONTROLLER_NMPC=3
uint8 CONTROLLER_MANUAL=4

uint8 STATE_UNKNOWN=0
uint8 STATE_STOPPED=1
uint8 STATE_TRANSITIONING=2
uint8 STATE_ACTIVE=3
uint8 STATE_FAULT=4

std_msgs/Header header
uint64 sequence
uint64 switch_id

# Currently authorized controller. Use CONTROLLER_NONE while transitioning.
uint8 active_controller

# Controller that the selector is switching to, or the same value as
# active_controller while stable.
uint8 target_controller
uint8 previous_controller
uint8 state

# Same numeric values as MotionCommand.motion_mode.
uint8 motion_mode
builtin_interfaces/Time switched_at
string reason
DataQuality quality
