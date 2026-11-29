uint8 SEVERITY_UNKNOWN=0
uint8 SEVERITY_INFO=1
uint8 SEVERITY_WARNING=2
uint8 SEVERITY_CRITICAL=3

# fault_code is allocated by the safety module and must remain stable.
uint32 fault_code
uint8 severity

# Stable component identifier, for example "front_lidar" or "lifting_driver".
string source
string description
