std_msgs/Header header

uint8 OFFLINE=0
uint8 ONLINE=1
uint8 DISABLED_BY_SAFETY=2

uint8 servo_id
uint8 state
bool torque_enabled
float32 position_deg
float32 speed_deg_s
float32 current_ma      # motor current magnitude
float32 voltage_v
uint8 temperature_c
uint8 error_flags       # bit 0 voltage, 1 sensor, 2 temperature, 3 current, 4 angle, 5 overload
bool moving
