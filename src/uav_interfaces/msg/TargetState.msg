std_msgs/Header header
bool valid

uint32 track_id

# 1=vision 2=radar 3=fusion
uint8 source

# ── 视觉字段（source=1/3 时有效）──────────────────────────────
# Line-of-sight angles in body frame (rad)
float32 azimuth_body_rad
float32 elevation_body_rad
float32 range_m
float32 confidence

# ── 雷达/融合字段（source=2/3 时有效）────────────────────────
# 目标全球坐标位置
float64 lon_deg
float64 lat_deg
float32 alt_m

# 目标NED速度 (m/s)
float32 ve_mps
float32 vn_mps
float32 vd_mps

# 雷达原始数据时戳 (ms)，视觉来源填 0
float64 data_timestamp_ms
