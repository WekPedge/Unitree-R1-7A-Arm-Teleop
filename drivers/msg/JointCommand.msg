# Fixed order: J1..J7, M4010 gripper. q and dq use rad/rad/s for the arm
# and m/m/s for the gripper. tau and gains use the SDK's joint convention.
# Input: host ROS system timestamp. Applied: driver dispatch timestamp.
builtin_interfaces/Time stamp
float64[8] q
float64[8] dq
float64[8] tau
float64[8] kp
float64[8] kd
