Role 4 - Configurations & Robot Poses
=====================================

Files
-----
  config/fuzzy_config.yaml   fuzzy logic settings (scaling, membership functions, rule base, default target)
  config/poses.yaml          Home / Pick / Place poses, 3 joint angles each

All angles in poses.yaml are inside the joint limits defined in urdf/arm_3dof.xacro:
  joint1 [-3.14, 3.14]   joint2 [-1.57, 1.57]   joint3 [-1.57, 1.57]

Loading the files into the ROS Parameter Server
-----------------------------------------------
Both files must be loaded in the launch file before the nodes start:

  <rosparam file="$(find Robotic-Arm)/config/fuzzy_config.yaml" command="load"/>
  <rosparam file="$(find Robotic-Arm)/config/poses.yaml" command="load"/>

The nodes then read them by name:

  rospy.get_param("/fuzzy_controller/scaling/joint1/max_error")
  rospy.get_param("/poses/home/joint2")

Note for Person 3 (Fuzzy Logic Controller)
------------------------------------------
The current scripts/fuzzy_controller.py has every value hardcoded
(JOINTS, CENTERS, RULES, MAX_RATE, MAX_OUTPUT_VELOCITY, RATE) and reads only
one parameter from the server: ~desired_positions/<joint>.

So the YAML files are not read until the node takes these values from the
parameter server instead of the constants. The files use the same names and
values already in the code, so the change is small: each constant becomes a
rospy.get_param call on the path shown above.
