# TCP and tracking are left / right hand slots. Joint arrays follow joint_names.
std_msgs/Header header
geometry_msgs/Pose[2] tcp
bool real_control
string[] joint_names
float64[] position
float64[] velocity
bool[2] tracking
bool fault
