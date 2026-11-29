# 底盘/机器人状态汇总。发布者：robot_hardware
std_msgs/Header header

# 是否处于可运动状态（急停、故障时为 false）
bool armed

# 电池
float32 battery_voltage      # V
float32 battery_percent      # 0.0 ~ 1.0

# 当前控制模式：idle / teleop / nav / estop
string mode

# 故障码，空字符串表示无故障
string[] faults
