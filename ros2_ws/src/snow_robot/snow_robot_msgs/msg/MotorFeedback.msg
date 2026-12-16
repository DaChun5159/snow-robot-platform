# Same feedback-frame time as /odom/raw; not independent CAN sensor hardware synchronization.
std_msgs/Header header
uint8 telemetry_protocol_version
bool mcu_sample_time_valid
uint32 mcu_sample_time_ms
# Signed driver current register values; no assumed ampere scale.
int16 left_current_raw
int16 right_current_raw
float32 battery_voltage
bool safety_stop
