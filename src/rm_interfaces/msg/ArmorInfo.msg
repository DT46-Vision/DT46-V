# ArmorInfo.msg
int32 armor_id     # 装甲板类别 ID
float32 dx
float32 dy
float32 dz

float32 yaw           # 下游真正用的 yaw（阶段一 == yaw_raw）
float32 yaw_raw       # PnP 原始解出的相机系 yaw（度，正对=0）
float32 yaw_refined   # 固定 roll/pitch 下网格重投影最优的相机系 yaw（度）
float32 reproj_error  # yaw_refined 对应的 4 角点重投影像素误差之和
bool    refine_valid  # 精修是否成功（无 IMU/超时/误差超阈/未启用 -> false）
