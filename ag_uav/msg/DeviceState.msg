std_msgs/Header header
bool link_online
bool status_valid
bool connected

# UAV, mapped from mavros_msgs/State.
bool armed
bool guided
bool manual_input
string mode
uint8 system_status

# UGV, mapped from slicer_interfaces/UgvStatus.
uint8 IDLE=0
uint8 PREPARING=1
uint8 PLANNING=2
uint8 NAVIGATING=3
uint8 VERIFYING=4
uint8 STOPPING=5
uint8 phase
bool estop
bool hold
bool stop_valid
bool stopped
bool manual_override
string reason
bool gnss_valid
uint8 gnss_fix_type

bool global_valid
float64 latitude_deg
float64 longitude_deg
float64 altitude_m
time global_stamp
bool local_valid
geometry_msgs/PoseStamped local_pose
bool heading_valid
float64 heading_enu_rad
time heading_stamp
