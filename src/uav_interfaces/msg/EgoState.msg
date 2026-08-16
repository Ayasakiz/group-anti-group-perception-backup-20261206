std_msgs/Header header
bool valid

# Aircraft attitude in body frame (rad)
float32 roll_rad
float32 pitch_rad
float32 yaw_rad

# Velocity in NED (m/s)
float32 vn_mps
float32 ve_mps
float32 vd_mps

float32 airspeed_mps

# Local NED position provided directly by flight controller (m)
# x=North, y=East, z=Down
float32 pos_n_m
float32 pos_e_m
float32 pos_d_m
