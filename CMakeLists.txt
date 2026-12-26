cmake_minimum_required(VERSION 3.0.2)

project(robotic_arm_project)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  message_generation
)

# Custom Messages
add_message_files(
  FILES
  ArmStatus.msg
)

# Custom Services
add_service_files(
  FILES
  MoveToPose.srv
)

# Generate Messages and Services
generate_messages(
  DEPENDENCIES
  std_msgs
)

# Catkin Package
catkin_package(
  CATKIN_DEPENDS
  rospy
  std_msgs
  sensor_msgs
  message_runtime
)

# Install Python Nodes
catkin_install_python(
  PROGRAMS
  scripts/user_commander_node.py
  scripts/arm_controller_node.py
  scripts/fuzzy_controller.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
