# Local intent leaves version, seq and sent_at at zero. The gateway fills them.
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
# Optional JPEG from the source exposure for REPORT_QR or SET_TARGET.
sensor_msgs/CompressedImage image
