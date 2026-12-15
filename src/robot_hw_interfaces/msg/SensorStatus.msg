# Heartbeat 0x180 of the sensor node (STM32), plus link state. See docs/sensor_node_interface.md 4.1
std_msgs/Header header
uint8 seq
uint8 n_boxes             # spots currently in a BOX_* state
uint8 n_obstacles
uint8 sensor_ok           # bit 0-2 VL53 #0-2, bit 3-5 GS2 #0-2
uint8 flags               # raw flags byte
uint8 held                # 0-3 boxes held, 15 = unknown / not calibrated
uint8 n_free_boxes
float32 cpu_ms
uint8 odom_seq
bool link_ok              # heartbeat received within link_timeout_s
bool pose_degraded
bool holding
bool gripper_side_blind
bool overrun
bool no_mast
bool no_pose
bool small_robot_mode
bool team_zone2
