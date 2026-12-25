

#!/usr/bin/env python3

import rospy
import math

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


# ==========================================
# 1. Configuration
# ==========================================

JOINTS = {
    "joint1": {
        "min": -3.14,
        "max": 3.14,
        "max_error": 3.14
    },
    "joint2": {
        "min": -1.57,
        "max": 1.57,
        "max_error": 1.57
    },
    "joint3": {
        "min": -1.57,
        "max": 1.57,
        "max_error": 1.57
    }
}

LABELS = ["NB", "NS", "ZE", "PS", "PB"]
CENTERS = [-1.0, -0.5, 0.0, 0.5, 1.0]

MAX_RATE = 1.0
MAX_OUTPUT_VELOCITY = 0.3

RATE = 50


# ==========================================
# 2. Membership Functions
# ==========================================

def membership(x, index):

    center = CENTERS[index]

    if index == 0 and x <= -1.0:
        return 1.0

    if index == 4 and x >= 1.0:
        return 1.0

    if x <= center - 0.5 or x >= center + 0.5:
        return 0.0

    return max(0.0, 1.0 - abs(x - center) / 0.5)


# ==========================================
# 3. Fuzzification
# ==========================================

def fuzzification(value):

    return [
        membership(value, i)
        for i in range(5)
    ]


# ==========================================
# 4. Fuzzy Rules
# ==========================================

RULES = [
    [0, 0, 0, 1, 2],
    [0, 0, 1, 2, 3],
    [0, 1, 2, 3, 4],
    [1, 2, 3, 4, 4],
    [2, 3, 4, 4, 4]
]


# ==========================================
# 5. Inference + Defuzzification
# ==========================================

def fuzzy_inference(error, rate_error):

    error_memberships = fuzzification(error)
    rate_memberships = fuzzification(rate_error)

    output_memberships = [0.0] * 5

    # Mamdani inference: MIN for AND, MAX for aggregation

    for i in range(5):
        for j in range(5):

            firing_strength = min(
                error_memberships[i],
                rate_memberships[j]
            )

            output_index = RULES[i][j]

            output_memberships[output_index] = max(
                output_memberships[output_index],
                firing_strength
            )

    # Centroid Defuzzification

    numerator = 0.0
    denominator = 0.0

    for step in range(101):

        x = -1.0 + (2.0 * step / 100)

        aggregated = 0.0

        for i in range(5):

            activated = min(
                output_memberships[i],
                membership(x, i)
            )

            aggregated = max(aggregated, activated)

        numerator += x * aggregated
        denominator += aggregated

    if denominator == 0:
        return 0.0

    return numerator / denominator


# ==========================================
# 6. ROS Fuzzy Controller
# ==========================================

class FuzzyController:

    def __init__(self):

        rospy.init_node("fuzzy_controller")

        self.positions = {}
        self.previous_errors = {}
        self.command_positions = {}

        self.desired_positions = {}

        self.publishers = {}

        for joint, limits in JOINTS.items():

            self.desired_positions[joint] = rospy.get_param(
                "~desired_positions/" + joint, 0.0
            )

            self.desired_positions[joint] = max(
                limits["min"],
                min(limits["max"], self.desired_positions[joint])
            )

            self.publishers[joint] = rospy.Publisher(
                "/" + joint + "_position_controller/command",
                Float64,
                queue_size=10
            )

        self.subscriber = rospy.Subscriber(
            "/joint_states",
            JointState,
            self.joint_state_callback
        )

        self.previous_time = None

        self.rate = rospy.Rate(RATE)

        rospy.loginfo("Fuzzy Controller Started")

    # ======================================
    # 7. Read Joint Positions
    # ======================================

    def joint_state_callback(self, msg):

        for joint in JOINTS:

            if joint in msg.name:

                index = msg.name.index(joint)

                self.positions[joint] = msg.position[index]

    # ======================================
    # 8. Calculate Error and Rate of Error
    # ======================================

    def calculate_error(self, joint):

        desired = self.desired_positions[joint]
        current = self.positions[joint]

        error = desired - current

        return error

    # ======================================
    # 9. Main Control Loop
    # ======================================

    def run(self):

        while not rospy.is_shutdown():

            if not all(
                joint in self.positions for joint in JOINTS
            ):
                self.rate.sleep()
                continue

            current_time = rospy.get_time()

            if self.previous_time is None:

                self.previous_time = current_time

                for joint in JOINTS:

                    self.previous_errors[joint] = (
                        self.calculate_error(joint)
                    )

                    self.command_positions[joint] = (
                        self.positions[joint]
                    )

                self.rate.sleep()
                continue

            dt = current_time - self.previous_time

            if dt <= 0:
                self.rate.sleep()
                continue

            for joint, limits in JOINTS.items():

                # Error

                error = self.calculate_error(joint)

                # Rate of Error

                rate_error = (
                    error - self.previous_errors[joint]
                ) / dt

                # Normalize Inputs

                normalized_error = max(
                    -1.0,
                    min(1.0, error / limits["max_error"])
                )

                normalized_rate = max(
                    -1.0,
                    min(1.0, rate_error / MAX_RATE)
                )

                # Fuzzy Controller

                fuzzy_output = fuzzy_inference(
                    normalized_error,
                    normalized_rate
                )

                # Convert Output to Joint Velocity

                velocity = (
                    fuzzy_output * MAX_OUTPUT_VELOCITY
                )

                # Integrate Velocity into Position Command

                self.command_positions[joint] += (
                    velocity * dt
                )

                # Apply Joint Limits

                self.command_positions[joint] = max(
                    limits["min"],
                    min(
                        limits["max"],
                        self.command_positions[joint]
                    )
                )

                # Publish Position Command

                self.publishers[joint].publish(
                    Float64(self.command_positions[joint])
                )

                self.previous_errors[joint] = error

                rospy.loginfo_throttle(
                    1.0,
                    "%s | Error: %.3f | dError: %.3f | Output: %.3f",
                    joint,
                    error,
                    rate_error,
                    fuzzy_output
                )

            self.previous_time = current_time

            self.rate.sleep()


# ==========================================
# 10. Main
# ==========================================

if __name__ == "__main__":

    try:

        controller = FuzzyController()
        controller.run()

    except rospy.ROSInterruptException:

        pass
