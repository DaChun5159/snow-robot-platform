# ROS reception time of this status snapshot.
std_msgs/Header header
# Measurement stamps identify the exact samples described by this snapshot.
builtin_interfaces/Time position_stamp
builtin_interfaces/Time heading_stamp
bool connected
bool communication_ok
bool position_fresh
bool position_valid
bool position_fixed
bool heading_fresh
bool heading_valid
bool heading_fixed
# Raw NMEA quality: 0 invalid, 1 single, 2 differential, 4 fixed, 5 float.
uint8 fix_quality
uint16 satellites_used
float64 differential_age
# Monotonic reception ages in seconds; NaN before a sample is received.
float64 position_age
float64 heading_age
uint64 checksum_failures
uint64 malformed_messages
uint64 reconnect_count
