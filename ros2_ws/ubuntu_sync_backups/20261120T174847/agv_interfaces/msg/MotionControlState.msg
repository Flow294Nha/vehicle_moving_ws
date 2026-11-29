# Current MotionController ownership and handoff state.
#
# DWB and NMPC publish MotionCommand proposals only when active_controller and
# switch_id match this state.
std_msgs/Header header
uint64 sequence
uint64 switch_id

uint8 SOURCE_NONE=0
uint8 SOURCE_DWB=1
uint8 SOURCE_NMPC=2
uint8 active_controller

uint8 STATE_NAV=1
uint8 STATE_PREPARING_PRECISION=2
uint8 STATE_PRECISION=3
uint8 STATE_STOPPED=4
uint8 state
