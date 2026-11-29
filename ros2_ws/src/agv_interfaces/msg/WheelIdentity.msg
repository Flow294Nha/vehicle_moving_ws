# Stable identity shared by detection, state, and command messages.
#
# axle_index is zero-based from front to rear: 0 is the front axle.
# lateral_index is -1 for left, 0 for center, and 1 for right.
# Additional axles use increasing axle_index values.
string instance_id
uint8 axle_index
int8 lateral_index
