# JointCommand.msg
# Target angles (in radians) and velocities for a 5DOF + Gripper robot

std_msgs/Header header
float64[] targets       # Size 5 for the arm joints
float64 gripper_pos     # Gripper position (0.0 = closed, 1.0 = open)
