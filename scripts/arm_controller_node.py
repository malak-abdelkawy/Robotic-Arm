#!/usr/bin/env python3
"""Main Arm Controller (Person 6) - ROS 1.

Service  : /move_to_pose  (MoveToPose)
Publishes: /arm_status    (ArmStatus) + one std_msgs/Float64 command per joint
Reads    : /joint_states, /poses, /fuzzy_config
"""
import math
import os
import sys
import threading

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

# ===== TEAM INTERFACES: check these with your teammates =====
from robotic_arm_project.msg import ArmStatus                     # Person 5
from robotic_arm_project.srv import MoveToPose, MoveToPoseResponse  # Person 5

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fuzzy_controller import FuzzyController           # Person 3

DEFAULT_JOINTS = ["joint1", "joint2", "joint3"]        # Person 1 (XACRO)
DEFAULT_TOPICS = [                                     # Person 2 (controllers.yaml)
    "/joint1_position_controller/command",
    "/joint2_position_controller/command",
    "/joint3_position_controller/command",
]


class JointFuzzy(FuzzyController):
    """Reuses Person 3's fuzzy math without starting their standalone node
    (FuzzyController.__init__ calls init_node and publishes on its own)."""

    def __init__(self, config):
        self.labels = config["membership"]["labels"]
        self.centers = config["membership"]["centers"]
        self.width = float(config["membership"]["width"])
        self.rules = config["rules"]

    def compute(self, error, error_rate, max_error, max_rate):
        # fuzzy_inference clips both inputs to [-1, 1]; output is in [-1, 1]
        return self.fuzzy_inference(error / max_error, error_rate / max_rate)


def clamp(value, low, high):
    return max(low, min(high, value))


class ArmController:
    def __init__(self):
        self.joints = rospy.get_param("~joint_names", DEFAULT_JOINTS)
        topics = rospy.get_param("~command_topics", DEFAULT_TOPICS)
        # "position", "velocity" or "effort": must match Person 2's controllers
        config = rospy.get_param("/fuzzy_controller")   # fuzzy_config.yaml
        self.mode = rospy.get_param("~command_mode", "position")
        self.rate_hz = float(config["rate"])
        self.tolerance = rospy.get_param("~position_tolerance", 0.02)  # rad
        self.vel_tolerance = rospy.get_param("~velocity_tolerance", 0.05)  # rad/s
        self.settle_time = rospy.get_param("~settle_time", 0.5)  # s
        self.timeout = rospy.get_param("~move_timeout", 60.0)  # s
        self.output_scale = float(config["max_output_velocity"])
        self.max_output = rospy.get_param("~max_output", 5.0)  # velocity/effort limit
        self.max_lead = rospy.get_param("~max_command_lead", 0.5)  # rad
        self.scaling = [config["scaling"][j] for j in self.joints]
        self.limits = [(float(c["min"]), float(c["max"])) for c in self.scaling]

        if self.mode not in ("position", "velocity", "effort"):
            raise ValueError("Unknown command_mode: %s" % self.mode)

        self.fuzzy = JointFuzzy(config)

        self.lock = threading.Lock()       # protects shared state
        self.move_lock = threading.Lock()  # one move request at a time
        self.position = None
        self.velocity = [0.0] * len(self.joints)
        self.last_state_time = None
        self.target = None
        self.command = None
        self.state = "IDLE"

        self.command_pubs = [rospy.Publisher(t, Float64, queue_size=1) for t in topics]
        self.status_pub = rospy.Publisher("/arm_status", ArmStatus, queue_size=10)
        rospy.Subscriber("/joint_states", JointState, self.joint_state_cb, queue_size=1)
        rospy.Service("/move_to_pose", MoveToPose, self.move_to_pose_cb)
        rospy.loginfo("Arm controller ready (mode=%s)", self.mode)

    # ---------- inputs ----------
    def joint_state_cb(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if not all(j in index for j in self.joints):
            rospy.logwarn_throttle(5, "joint_states has %s, expected %s" % (list(msg.name), self.joints))
            return
        with self.lock:
            self.position = [msg.position[index[j]] for j in self.joints]
            if len(msg.velocity) == len(msg.name):
                self.velocity = [msg.velocity[index[j]] for j in self.joints]
            self.last_state_time = rospy.get_time()

    def load_pose(self, name):
        """Accepts  home: [a, b, c]  or  home: {joint1: a, joint2: b, joint3: c}."""
        poses = rospy.get_param("/poses", None)
        if not poses:
            raise ValueError("No poses on the Parameter Server (load poses.yaml)")
        poses = {str(k).lower(): v for k, v in poses.items()}
        key = name.strip().lower()
        if key not in poses:
            raise ValueError("Unknown pose '%s'. Available: %s" % (name, ", ".join(sorted(poses))))
        pose = poses[key]
        try:
            if isinstance(pose, dict):
                pose = [pose[j] for j in self.joints]
            angles = [float(a) for a in pose]
        except (KeyError, TypeError, ValueError):
            raise ValueError("Pose '%s' has a wrong format" % name)
        if len(angles) != len(self.joints):
            raise ValueError("Pose '%s' needs %d angles" % (name, len(self.joints)))
        for joint, angle, (low, high) in zip(self.joints, angles, self.limits):
            if not math.isfinite(angle) or not low <= angle <= high:
                raise ValueError("%s=%.3f is outside limits [%.2f, %.2f]" % (joint, angle, low, high))
        return angles

    def state_is_fresh(self):
        return self.last_state_time is not None and rospy.get_time() - self.last_state_time < 1.0

    # ---------- control ----------
    def control_step(self, dt):
        """Runs all the time, so the arm keeps holding the last target."""
        with self.lock:
            if self.target is None:
                return
            if not self.state_is_fresh():
                # no feedback: never keep driving blind in velocity/effort mode
                if self.mode != "position":
                    for pub in self.command_pubs:
                        pub.publish(Float64(0.0))
                return
            for i, pub in enumerate(self.command_pubs):
                error = self.target[i] - self.position[i]
                error_rate = -self.velocity[i]  # target is constant, so de/dt = -velocity
                cfg = self.scaling[i]
                u = self.output_scale * self.fuzzy.compute(
                    error, error_rate, float(cfg["max_error"]), float(cfg["max_rate"]))
                if self.mode == "position":
                    # fuzzy output is a correction added to the position command
                    low, high = self.limits[i]
                    cmd = self.command[i] + u * dt
                    cmd = clamp(cmd, self.position[i] - self.max_lead, self.position[i] + self.max_lead)
                    self.command[i] = clamp(cmd, low, high)
                else:
                    self.command[i] = clamp(u, -self.max_output, self.max_output)
                pub.publish(Float64(self.command[i]))

    def stop_motion(self):
        """Hold the arm where it is now."""
        with self.lock:
            if self.position is not None:
                self.target = list(self.position)
                if self.mode == "position":
                    self.command = list(self.position)

    # ---------- service ----------
    def move_to_pose_cb(self, req):
        if not self.move_lock.acquire(False):
            return MoveToPoseResponse(success=False, message="Arm is busy")
        try:
            success, message = self.execute_move(req.pose_name)
        except rospy.ROSInterruptException:
            success, message = False, "Interrupted"
        finally:
            self.move_lock.release()
        (rospy.loginfo if success else rospy.logwarn)(message)
        return MoveToPoseResponse(success=success, message=message)

    def execute_move(self, pose_name):
        try:
            target = self.load_pose(pose_name)
        except ValueError as e:
            return False, str(e)

        with self.lock:
            if not self.state_is_fresh():
                return False, "No recent data on /joint_states"
            self.target = target
            self.command = list(self.position) if self.mode == "position" else [0.0] * len(target)
            self.state = "MOVING"

        rate = rospy.Rate(self.rate_hz)
        start = rospy.get_time()
        inside_since = None
        while not rospy.is_shutdown():
            now = rospy.get_time()
            with self.lock:
                fresh = self.state_is_fresh()
                reached = all(
                    abs(t - p) <= self.tolerance and abs(v) <= self.vel_tolerance
                    for t, p, v in zip(target, self.position, self.velocity))

            if not fresh:
                self.finish("ERROR")
                return False, "Lost /joint_states during motion"
            if reached:
                inside_since = now if inside_since is None else inside_since
                if now - inside_since >= self.settle_time:
                    self.state = "REACHED"
                    return True, "Reached pose '%s'" % pose_name
            else:
                inside_since = None
            if now - start > self.timeout:
                self.finish("TIMEOUT")
                return False, "Timeout while moving to '%s'" % pose_name
            rate.sleep()
        return False, "Node is shutting down"

    def finish(self, state):
        self.stop_motion()
        self.state = state

    # ---------- output ----------
    def publish_status(self, _event=None):
        with self.lock:
            if self.position is None:
                return
            msg = ArmStatus()
            # Field names must match Person 5's ArmStatus.msg
            msg.joint1_angle, msg.joint2_angle, msg.joint3_angle = self.position
            msg.status = self.state
        self.status_pub.publish(msg)

    def spin(self):
        rospy.Timer(rospy.Duration(0.1), self.publish_status)  # 10 Hz
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            self.control_step(1.0 / self.rate_hz)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("arm_controller_node")
    try:
        ArmController().spin()
    except rospy.ROSInterruptException:
        pass
