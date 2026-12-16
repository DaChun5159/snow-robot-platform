# Control authority is separate to preserve existing recorded MotorFeedback schema.
std_msgs/Header header
uint8 CONTROL_NONE=0
uint8 CONTROL_PS2=1
uint8 CONTROL_ROS=2
uint8 CONTROL_RC=3
bool authority_supported
bool host_prepared
bool host_control_active
bool manual_override
bool can_takeover_enabled
uint8 control_source
