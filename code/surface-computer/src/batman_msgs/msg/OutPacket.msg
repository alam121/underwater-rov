uint8 header
uint8 version
int16 ax
int16 ay
int16 az
int16 wx
int16 wy
int16 wz
int16 q1
int16 q2
int16 q3
int16 q4
int16 depth
int16 temperature
uint16 ping_distance_mm
uint8 ping_confidence
bool leak
int32 dvl_vx_mmps
int32 dvl_vy_mmps
int32 dvl_vz_mmps
uint16 dvl_altitude
uint16 dvl_fom
bool dvl_valid
uint8 dvl_status
uint32 dvl_time_ms
int16 dr_x_cm
int16 dr_y_cm
int16 dr_z_cm
int16 dr_roll_cdeg
int16 dr_pitch_cdeg
int16 dr_yaw_cdeg
uint32 dr_time_ms
int16 desired_pitch_cmd
uint8 pid_status
uint16 checksum

# Notes on units:
# ax/ay/az: accel in milli-g (int16, 1mg resolution)
# wx/wy/wz: gyro in deci-deg/s (int16, 0.1 deg/s units)
# q1..q4: quaternion scaled by 10000
# depth: depth in cm (int16)
# temperature: centi-degrees Celsius (int16)
# ping_distance_mm: ping distance in mm (uint16)
# ping_confidence: 0-100
# dvl_*: velocities in mm/s (int32)
# desired_pitch_cmd: centi-degrees (int16)
# pid_status: bitmask for PID status (uint8)
#   bit 0: roll PID enabled
#   bit 1: depth PID enabled  
#   bit 2: pitch PID enabled
#   bit 3: yaw PID enabled
