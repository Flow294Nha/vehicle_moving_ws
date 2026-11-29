# 底盘执行器速度指令，对应 NMPC 控制量 U = [w_L, w_R, u_delta]。
# 单位均为 rad/s，符号遵循车体坐标系：X 向前、Y 向左、Z 向上。
std_msgs/Header header

float64 left_wheel_rad_s
float64 right_wheel_rad_s
float64 steering_rad_s
