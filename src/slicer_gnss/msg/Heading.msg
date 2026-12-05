# GNSS measurement UTC for a trusted live wall-clock sample, otherwise ROS receipt.
std_msgs/Header header
time received_stamp
string stamp_source
bool usable
string solution_status
string heading_type
# Raw UNIHEADINGA angle, clockwise from true north to ANT1 -> ANT2.
float64 heading_deg
float64 baseline_m
float64 heading_std_deg
float64 pitch_deg
float64 pitch_std_deg
# Receiver measurement epoch in its reported GNSS time system.
string time_system
string time_status
uint32 week
uint32 milliseconds_of_week
string source_session
int16 gps_utc_leap_seconds
int32 receiver_output_delay_ms
