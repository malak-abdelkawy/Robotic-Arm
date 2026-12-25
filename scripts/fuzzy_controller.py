#!/usr/bin/env python3

import rospy

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class FuzzyController:

    def __init__(self):
        rospy.init_node("fuzzy_controller")

        # =========================================
        # 1. Load configuration from fuzzy_config.yaml
        # =========================================

        config = rospy.get_param("/fuzzy_controller")

        self.rate = float(config["rate"])
        self.max_output_velocity = float(config["max_output_velocity"])

        # Joint limits and input scaling
        self.scaling = config["scaling"]

        # Membership functions
        self.labels = config["membership"]["labels"]
        self.centers = config["membership"]["centers"]
        self.width = float(config["membership"]["width"])

        # Rule base
        self.rules = config["rules"]

        # Default target positions
        self.default_positions = config["desired_positions"]

        self.joint_names = ["joint1", "joint2", "joint3"]

        # =========================================
        # 2. Load initial target pose from poses.yaml
        # =========================================

        self.poses = rospy.get_param("/poses")

        # Choose pose using ROS Parameter Server.
        # If no pose is selected, use the default positions.
        self.selected_pose = None
        self.desired_positions = self.default_positions.copy()

        # =========================================
        # 3. ROS Publishers and Subscriber
        # =========================================

        self.publishers = {}

        for joint in self.joint_names:
            topic = "/" + joint + "_position_controller/command"
            self.publishers[joint] = rospy.Publisher(
                topic, Float64, queue_size=10
            )

        self.joint_positions = {}

        rospy.Subscriber(
            "/joint_states",
            JointState,
            self.joint_state_callback
        )

        # Commanded positions will be initialized
        # from the actual robot positions.
        self.command_positions = None

        self.previous_errors = {
            joint: 0.0 for joint in self.joint_names
        }

        rospy.loginfo("Fuzzy Controller initialized.")

    # =============================================
    # 4. Read actual joint positions
    # =============================================

    def joint_state_callback(self, msg):

        for i, joint in enumerate(msg.name):
            if joint in self.joint_names and i < len(msg.position):
                self.joint_positions[joint] = msg.position[i]

    # =============================================
    # 5. Membership Function
    # =============================================

    def membership(self, value, index):

        center = self.centers[index]

        # Left shoulder
        if index == 0 and value <= center:
            return 1.0

        # Right shoulder
        if index == len(self.centers) - 1 and value >= center:
            return 1.0

        distance = abs(value - center)

        if distance >= self.width:
            return 0.0

        return 1.0 - (distance / self.width)

    # =============================================
    # 6. Fuzzification
    # =============================================

    def fuzzification(self, value):

        value = max(-1.0, min(1.0, value))

        return [
            self.membership(value, i)
            for i in range(len(self.labels))
        ]

    # =============================================
    # 7. Fuzzy Inference + Defuzzification
    # =============================================

    def fuzzy_inference(self, error, rate_error):

        error = max(-1.0, min(1.0, error))
        rate_error = max(-1.0, min(1.0, rate_error))

        error_mf = self.fuzzification(error)
        rate_mf = self.fuzzification(rate_error)

        output_mf = [0.0] * len(self.labels)

        # Apply the rules using Mamdani min-max inference
        for i in range(len(self.labels)):
            for j in range(len(self.labels)):

                strength = min(error_mf[i], rate_mf[j])

                output_index = self.rules[i][j]

                output_mf[output_index] = max(
                    output_mf[output_index],
                    strength
                )

        # Centroid Defuzzification
        numerator = 0.0
        denominator = 0.0

        steps = 1000

        for step in range(steps + 1):

            x = -1.0 + (2.0 * step / steps)

            aggregated = 0.0

            for i in range(len(self.labels)):

                activated = min(
                    output_mf[i],
                    self.membership(x, i)
                )

                aggregated = max(aggregated, activated)

            numerator += x * aggregated
            denominator += aggregated

        if denominator == 0.0:
            return 0.0

        return numerator / denominator

    # =============================================
    # 8. Read selected pose from poses.yaml
    # =============================================

    def update_target_pose(self):

        pose_name = rospy.get_param(
            "/fuzzy_controller/pose", None
        )

        if pose_name is None:
            self.desired_positions = self.default_positions.copy()
            self.selected_pose = None
            return

        if pose_name not in self.poses:
            rospy.logwarn_throttle(
                5.0,
                "Pose '%s' not found. Using default positions."
                % pose_name
            )

            self.desired_positions = self.default_positions.copy()
            self.selected_pose = None
            return

        if pose_name != self.selected_pose:

            self.desired_positions = self.poses[pose_name].copy()
            self.selected_pose = pose_name

            rospy.loginfo("New target pose: %s", pose_name)

    # =============================================
    # 9. Main Control Loop
    # =============================================

    def run(self):

        control_rate = rospy.Rate(self.rate)
        dt = 1.0 / self.rate

        while not rospy.is_shutdown():

            # Wait until joint states are received
            if not all(
                joint in self.joint_positions
                for joint in self.joint_names
            ):
                control_rate.sleep()
                continue

            # Initialize command positions from actual positions
            if self.command_positions is None:
                self.command_positions = {
                    joint: self.joint_positions[joint]
                    for joint in self.joint_names
                }

            # Update desired pose
            self.update_target_pose()

            for joint in self.joint_names:

                actual_position = self.joint_positions[joint]
                desired_position = float(
                    self.desired_positions[joint]
                )

                # Calculate error
                error = desired_position - actual_position

                # Read scaling values from YAML
                joint_config = self.scaling[joint]

                max_error = float(joint_config["max_error"])
                max_rate = float(joint_config["max_rate"])

                # Normalize error
                normalized_error = error / max_error
                normalized_error = max(
                    -1.0, min(1.0, normalized_error)
                )

                # Calculate rate of error
                rate_error = (
                    error - self.previous_errors[joint]
                ) / dt

                self.previous_errors[joint] = error

                # Normalize rate of error
                normalized_rate = rate_error / max_rate
                normalized_rate = max(
                    -1.0, min(1.0, normalized_rate)
                )

                # Fuzzy Controller
                fuzzy_output = self.fuzzy_inference(
                    normalized_error,
                    normalized_rate
                )

                # Convert fuzzy output to velocity
                velocity = (
                    fuzzy_output * self.max_output_velocity
                )

                # Update position command
                self.command_positions[joint] += velocity * dt

                # Apply joint limits from YAML
                min_position = float(joint_config["min"])
                max_position = float(joint_config["max"])

                self.command_positions[joint] = max(
                    min_position,
                    min(max_position, self.command_positions[joint])
                )

                # Publish position command
                self.publishers[joint].publish(
                    Float64(self.command_positions[joint])
                )

            control_rate.sleep()


# =============================================
# Main
# =============================================

if __name__ == "__main__":

    try:
        controller = FuzzyController()
        controller.run()

    except rospy.ROSInterruptException:
        pass
