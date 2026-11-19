# 装甲板信息
std_msgs/Header header
int32 can_fire
float32 yaw
float32 pitch
float32 yaw_rate    # 前馈角速度，度/秒，与 yaw 同符号
float32 yaw_accel   # 前馈角加速度，度/秒^2，为 yaw_rate 的微分
