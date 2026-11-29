# Aircraft typed V2 wire contract, AG_Client bd6f04c.
uint8 version
uint64 seq
float64 sent_at
string op
string task_id
string mvp_id
string before_id
bool has_point
slicer_air_ground_msgs/V2Point point
bool has_target
slicer_air_ground_msgs/V2Point target
slicer_air_ground_msgs/V2QrReport qr
sensor_msgs/CompressedImage image
