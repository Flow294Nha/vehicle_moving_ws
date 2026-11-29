# Lifting mechanism state from the STM32 driver.
std_msgs/Header header
uint64 sequence

uint8 STATE_UNKNOWN=0
uint8 STATE_IDLE=1
uint8 STATE_LIFTING=2
uint8 STATE_LOWERING=3
uint8 STATE_HOLDING=4
uint8 STATE_FAULT=5
uint8 state

bool height_valid
float64 height

bool target_height_valid
float64 target_height

bool load_valid
float64 load

bool limits_valid
float64 lower_limit
float64 upper_limit
bool at_lower_limit
bool at_upper_limit

# Zero when no active mechanism fault is reported.
uint32 fault_code
DataQuality quality
