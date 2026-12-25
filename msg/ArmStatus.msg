
# =========================================================
# File: ArmStatus.msg
# Package: robotic_arm_project
# Role: Person 5 - ROS Messages and Services
#
# Description:
# Defines a custom ROS message to publish the current
# status of the 3-DOF robotic arm.
#
# It contains:
# - Current angle of Joint 1
# - Current angle of Joint 2
# - Current angle of Joint 3
# - Current arm status (IDLE, MOVING, REACHED, ERROR)
#
# Topic: /arm_status
# =========================================================

float64 joint1_angle
float64 joint2_angle
float64 joint3_angle
string status

