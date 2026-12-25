# Header clock and expiry use the same ROS clock. Ordering is left then right.
std_msgs/Header header
bool real_control
builtin_interfaces/Time expires
geometry_msgs/Pose[2] tcp
bool[2] active
bool[2] reanchor
# Mapped hand transforms, anchored on each new grip. Require an explicit
# protocol tag, including on home/stop packets. Old 0/1 tags are invalid.
uint8 POSE_V1=81
uint8 pose_format
# Optional monotonic WebXR send time in milliseconds (0 = unavailable).
# Use only differences for velocity. Never use it to authorize/extend motion.
float64 client_time_ms

# The first home frame selects arms and joint goals. ID = header stamp (ns).
# Renew the lease with that same ID, false home flags and an empty joint array.
# Replayed IDs cannot restart a stopped, expired or completed move.
# home and active are mutually exclusive. Joint positions in radians.
int64 home_id
bool[2] home
# Full goal in State.joint_names order. Empty on renewal or ordinary motion.
float64[] home_position
# Optional board-local GripperCommand positions (rad) ordered by hand.
# Zero expiry means stop, never open. The board also enforces the arm lease.
float64[2] gripper_position
builtin_interfaces/Time[2] gripper_expires
