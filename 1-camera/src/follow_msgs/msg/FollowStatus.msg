# 跟随系统状态
builtin_interfaces/Time stamp

# IDLE / FOLLOWING / AVOIDING / STOPPED_ALERT
string state

# 锁定目标 track_id；未锁定为 0
uint64 locked_id

# 估计距离 (m)；无效为 -1
float32 distance_m

# 当前发布的速度指令摘要
float32 linear_x
float32 angular_z

# 最近一次告警事件名（空表示无）
string last_alert

string detail

# 相机光轴深度及水平角。方位为相机坐标系，右正左负。
float32 bearing_deg
bool range_valid
float32 depth_valid_ratio
string range_state
string range_frame_id

# ---------------- 距离趋势与可信度（新增） ----------------
# 距离变化率 (m/s)，EMA 平滑。负值=靠近，正值=远离
float32 distance_rate_mps

# 距离趋势：APPROACHING / RECEDING / STATIC
string distance_trend

# 距离可信度分级
#   0 = 无效（无目标 / 深度失效 / 有效像素不足）
#   1 = 仅存在性判断（> 2.5 m，误差 > 50 cm）
#   2 = 粗略（1.5-2.5 m，误差 20-40 cm）
#   3 = 可用（1.0-1.5 m，误差 10-15 cm）
#   4 = 精确（< 1.0 m，误差 5-10 cm）
uint8 distance_confidence
