# =========================================================
# File: user_commander_node.py
# Package: robotic_arm_project
# Role: Person 5 - User Interface
#
# Description:
# Provides a terminal-based interface for controlling
# the 3-DOF robotic arm.
#
# Main Functions:
# 1. Connects to the MoveToPose ROS service.
# 2. Receives pose names from the user.
# 3. Sends pose requests to the Main Controller.
# 4. Displays the service execution result.
# 5. Subscribes to ArmStatus to monitor the arm state.
#
# Service: /move_to_pose
# Topic: /arm_status
#
# Available Poses: home, pick, place
# =========================================================

#!/usr/bin/env python3

import rospy

from robotic_arm_project.srv import MoveToPose
from robotic_arm_project.msg import ArmStatus


class UserCommander:

    def __init__(self):

        rospy.init_node("user_commander_node")

        # Subscribe to arm status
        self.status_subscriber = rospy.Subscriber(
            "/arm_status",
            ArmStatus,
            self.status_callback,
            queue_size=10
        )

        # Connect to Main Controller Service
        self.service_name = "/move_to_pose"

        rospy.loginfo("Waiting for MoveToPose Service...")

        rospy.wait_for_service(self.service_name)

        self.move_to_pose = rospy.ServiceProxy(
            self.service_name,
            MoveToPose
        )

        rospy.loginfo("Connected to MoveToPose Service")

    def status_callback(self, msg):

        rospy.loginfo(
            "ARM STATUS | J1: %.3f | J2: %.3f | J3: %.3f | State: %s",
            msg.joint1_angle,
            msg.joint2_angle,
            msg.joint3_angle,
            msg.status
        )

    def send_pose_request(self, pose_name):

        try:

            response = self.move_to_pose(pose_name)

            if response.success:

                rospy.loginfo(
                    "SUCCESS: %s",
                    response.message
                )

            else:

                rospy.logwarn(
                    "REQUEST FAILED: %s",
                    response.message
                )

        except rospy.ServiceException as error:

            rospy.logerr(
                "Service call failed: %s",
                error
            )

    def run(self):

        print("\n================================")
        print("     ROBOTIC ARM COMMANDER")
        print("================================")

        print("Available poses:")
        print("1. home")
        print("2. pick")
        print("3. place")
        print("Type exit to quit")

        while not rospy.is_shutdown():

            try:

                pose_name = input("\nEnter pose name: ").strip().lower()

            except (EOFError, KeyboardInterrupt):
                break

            if pose_name == "exit":
                print("Exiting...")
                break

            if pose_name not in ["home", "pick", "place"]:

                print("Invalid pose name!")
                print("Choose home, pick, or place.")
                continue

            self.send_pose_request(pose_name)


if __name__ == "__main__":

    try:

        commander = UserCommander()
        commander.run()

    except rospy.ROSInterruptException:
        pass
        
