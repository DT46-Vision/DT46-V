# ArmorInfo.msg
int32 armor_id     # 装甲板类别 ID
float32 dx
float32 dy
float32 dz

float32 yaw

# 4 light-bar corners in camera optical frame (x right, y down, z forward), mm.
# Order: left-up, left-down, right-up, right-down.
float32[12] corners
