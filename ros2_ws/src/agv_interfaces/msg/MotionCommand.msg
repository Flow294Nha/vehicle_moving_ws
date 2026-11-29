# Desired vehicle-body motion before chassis kinematics.
#
# This type is used for controller output (/control/nav_command and
# /control/nmpc_command) and for the Motion Selector's single arbitrated output
# (/control/command). The chassis driver must consume WheelCommand instead.
#
# header.frame_id must identify the vehicle body frame, normally base_link.
# vx, vy, and wz are expressed in that frame. vx is forward, vy is left, and
# positive wz is counter-clockwise around +z.
uint8 MOTION_MODE_STOP=0
uint8 MOTION_MODE_NORMAL_NAVIGATION=1
uint8 MOTION_MODE_PRECISE_ALIGNMENT=2

std_msgs/Header header
uint64 sequence

# Incremented by the Motion Selector for every controller hand-over. Controller
# proposals must carry the selector's current switch_id. The selector rejects
# proposals with a stale value, even if their sequence or valid_until is valid.
uint64 switch_id

# Absolute expiry time. Consumers must reject the command when now >= this
# time. An enabled motion command must never use a zero expiry.
builtin_interfaces/Time valid_until

uint8 motion_mode
float64 vx
float64 vy
float64 wz

# Controller instance that produced this proposal. The final /control/command
# may be republished by the Motion Selector with this value preserved.
string source_controller

# Optional absolute steering target supplied by controllers that own the
# steering channel directly (for example NMPC). DWB leaves this false and lets
# Chassis Kinematics derive the wheel-group direction from vx/vy/wz.
bool steering_override_valid
float64 steering_angle_target
float64 steering_velocity_limit
