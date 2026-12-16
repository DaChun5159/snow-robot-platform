# Satellite measurement time expressed as UTC Unix time.
# frame_id names the antenna baseline; this is not vehicle-forward yaw.
std_msgs/Header header
builtin_interfaces/Time received_stamp
bool valid
bool fixed
string solution_status
string position_type
string receiver_time_status
# Receiver baseline azimuth: radians clockwise from true north, [0, 2*pi).
float64 heading
# Elevation of the antenna baseline, radians; no roll measurement is supplied.
float64 pitch
float64 baseline_length
# Receiver-reported variance, rad^2; NaN if unavailable.
float64 heading_variance
float64 pitch_variance
uint16 satellites_used
