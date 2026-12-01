#!/usr/bin/env python3
"""Fail-closed safety gate between move_base and the real ESP32 drive node."""

import math
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, Int32MultiArray, String


MAX_FORWARD = 0.20
MAX_REVERSE = 0.05
MAX_ANGULAR = 1.0
MIN_RELIABLE_WHEEL_COUNTS_S = 160
HEARTBEAT_TIMEOUT = 0.50
RAW_TIMEOUT = 0.30
SCAN_TIMEOUT = 0.50
FRONT_STOP_M = 0.25
REAR_STOP_M = 0.20
ROTATION_STOP_M = 0.12
WHEEL_STALL_WINDOW_S = 1.20
WHEEL_STALL_MIN_COUNTS = 25
WHEEL_MOVING_COUNTS = 100
TELEOP_FAULT_CLEAR_S = 1.0


def clamp(value, low, high):
    return max(low, min(high, value))


def angle_wrap(value):
    return math.atan2(math.sin(value), math.cos(value))


def clearances(scan):
    values = {"all": float("inf"), "front": float("inf"), "rear": float("inf")}
    if scan is None:
        return values
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or distance < scan.range_min or distance > scan.range_max:
            continue
        # Eight-position stationary capture (2026-11-27): published scan axes
        # already match the vehicle: raw0=front, raw+90=left. laser TF yaw=0.
        base_angle = angle_wrap(scan.angle_min + index * scan.angle_increment)
        values["all"] = min(values["all"], distance)
        if abs(base_angle) <= math.radians(35):
            values["front"] = min(values["front"], distance)
        if abs(abs(base_angle) - math.pi) <= math.radians(35):
            values["rear"] = min(values["rear"], distance)
    return values


class SafetyGate:
    def __init__(self):
        global MAX_FORWARD, MAX_REVERSE, MAX_ANGULAR, FRONT_STOP_M, REAR_STOP_M, ROTATION_STOP_M
        MAX_FORWARD = float(rospy.get_param("~max_forward", MAX_FORWARD))
        MAX_REVERSE = float(rospy.get_param("~max_reverse", MAX_REVERSE))
        MAX_ANGULAR = float(rospy.get_param("~max_angular", MAX_ANGULAR))
        FRONT_STOP_M = float(rospy.get_param("~front_stop", FRONT_STOP_M))
        REAR_STOP_M = float(rospy.get_param("~rear_stop", REAR_STOP_M))
        ROTATION_STOP_M = float(rospy.get_param("~rotation_stop", ROTATION_STOP_M))
        self.teleop_max_forward = float(rospy.get_param("~teleop_max_forward", MAX_FORWARD))
        self.teleop_max_reverse = float(rospy.get_param("~teleop_max_reverse", MAX_REVERSE))
        self.teleop_max_angular = float(rospy.get_param("~teleop_max_angular", MAX_ANGULAR))
        self.lock = threading.Lock()
        self.raw = Twist()
        self.raw_time = None
        self.teleop = Twist()
        self.teleop_time = None
        self.teleop_idle_since = None
        self.teleop_override_pending = False
        self.mode_switching = False
        self.scan = None
        self.scan_time = None
        self.heartbeat_time = None
        self.emergency = True
        self.fault_reason = None
        self.fault_source = None
        self.path_m = 0.0
        self.last_odom = None
        self.yaw_travel = 0.0
        self.last_yaw = None
        self.wheel_window = None
        self.stopping = False
        self.output = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.state = rospy.Publisher("/navigation/safety_state", String, queue_size=10)
        rospy.Subscriber("/navigation/raw_cmd_vel", Twist, self.raw_callback, queue_size=5)
        rospy.Subscriber("/teleop/cmd_vel", Twist, self.teleop_callback, queue_size=1)
        rospy.Subscriber("/navigation/mode_switching", Bool, self.mode_switch_callback, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self.scan_callback, queue_size=5)
        rospy.Subscriber("/odom", Odometry, self.odom_callback, queue_size=20)
        rospy.Subscriber("/chassis/wheel_telemetry", Int32MultiArray,
                         self.wheel_callback, queue_size=20)
        rospy.Subscriber("/navigation/safety_heartbeat", Empty, self.heartbeat_callback, queue_size=5)
        rospy.Subscriber("/navigation/emergency_stop", Bool, self.emergency_callback, queue_size=5)
        self.timer = rospy.Timer(rospy.Duration(0.05), self.timer_callback)
        rospy.on_shutdown(self.shutdown)

    def raw_callback(self, message):
        with self.lock:
            self.raw = message
            self.raw_time = time.monotonic()

    def scan_callback(self, message):
        with self.lock:
            self.scan = message
            self.scan_time = time.monotonic()

    def teleop_callback(self, message):
        with self.lock:
            self.teleop = message
            self.teleop_time = time.monotonic()

    def teleop_active(self, now):
        # Called with self.lock held. Zero messages must not cancel navigation.
        return (self.teleop_time is not None and now - self.teleop_time <= RAW_TIMEOUT
                and (not all(math.isfinite(v) for v in (self.teleop.linear.x, self.teleop.angular.z))
                     or abs(self.teleop.linear.x) > 1e-3 or abs(self.teleop.angular.z) > 1e-3))

    def mode_switch_callback(self, message):
        with self.lock:
            self.mode_switching = bool(message.data)
            if self.mode_switching:
                self.raw_time = self.teleop_time = None

    def heartbeat_callback(self, _message):
        with self.lock:
            self.heartbeat_time = time.monotonic()

    def emergency_callback(self, message):
        with self.lock:
            previous = self.emergency
            self.emergency = bool(message.data)
            if previous and not self.emergency:
                self.fault_reason = None
                self.fault_source = None
                self.path_m = 0.0
                self.last_odom = None
                self.yaw_travel = 0.0
                self.last_yaw = None
                self.wheel_window = None

    def wheel_callback(self, message):
        if len(message.data) != 6:
            return
        position_right, position_left, target_right, target_left, _, _ = message.data
        now = time.monotonic()
        with self.lock:
            reliable = ((not self.emergency or self.teleop_active(now))
                        and abs(target_right) >= MIN_RELIABLE_WHEEL_COUNTS_S
                        and abs(target_left) >= MIN_RELIABLE_WHEEL_COUNTS_S)
            if not reliable:
                self.wheel_window = None
                return
            if self.wheel_window is None:
                self.wheel_window = (now, position_right, position_left)
                return
            started, start_right, start_left = self.wheel_window
            if now - started < WHEEL_STALL_WINDOW_S:
                return
            moved_right = abs(position_right - start_right)
            moved_left = abs(position_left - start_left)
            reason = None
            if moved_right < WHEEL_STALL_MIN_COUNTS and moved_left > WHEEL_MOVING_COUNTS:
                reason = "wheel-stall-right"
            elif moved_left < WHEEL_STALL_MIN_COUNTS and moved_right > WHEEL_MOVING_COUNTS:
                reason = "wheel-stall-left"
            elif moved_right < WHEEL_STALL_MIN_COUNTS and moved_left < WHEEL_STALL_MIN_COUNTS:
                reason = "wheel-stall-both"
            if reason and not self.fault_reason:
                self.fault_reason = reason
                self.fault_source = "nav" if not self.emergency else "teleop"
                if self.fault_source == "teleop":
                    self.teleop_idle_since = None
            self.wheel_window = (now, position_right, position_left)

    def odom_callback(self, message):
        point = (message.pose.pose.position.x, message.pose.pose.position.y)
        orientation = message.pose.pose.orientation
        yaw = 2.0 * math.atan2(orientation.z, orientation.w)
        with self.lock:
            if self.last_odom is not None and not self.emergency:
                self.path_m += math.hypot(point[0] - self.last_odom[0], point[1] - self.last_odom[1])
                yaw_delta = abs(angle_wrap(yaw - self.last_yaw))
                self.yaw_travel += yaw_delta
            self.last_odom = point
            self.last_yaw = yaw

    def evaluate(self):
        now = time.monotonic()
        teleop = self.teleop_active(now)
        if teleop:
            self.teleop_idle_since = None
        else:
            if self.teleop_idle_since is None:
                self.teleop_idle_since = now
            if (self.fault_reason and self.fault_source == "teleop"
                    and now - self.teleop_idle_since >= TELEOP_FAULT_CLEAR_S):
                rospy.logwarn("safety: clearing teleop %s after %.1fs release",
                              self.fault_reason, TELEOP_FAULT_CLEAR_S)
                self.fault_reason = self.fault_source = None
                self.wheel_window = None
        if self.mode_switching:
            return Twist(), "mode-switching"
        # Keep the cancellation request until the supervisor confirms disarm,
        # even if the operator releases before the next supervisor callback.
        if teleop and not self.emergency:
            self.teleop_override_pending = True
        if self.teleop_override_pending:
            if not self.emergency:
                return Twist(), "teleop-override"
            self.teleop_override_pending = False
        if teleop:
            if self.fault_reason:
                return Twist(), self.fault_reason
            if self.scan is None or self.scan_time is None or now - self.scan_time > SCAN_TIMEOUT:
                return Twist(), "scan-timeout"
            return self.limited(self.teleop, self.teleop_max_forward,
                                self.teleop_max_reverse, self.teleop_max_angular, "teleop-")
        if self.emergency:
            return Twist(), "emergency-stop"
        if self.heartbeat_time is None or now - self.heartbeat_time > HEARTBEAT_TIMEOUT:
            return Twist(), "heartbeat-timeout"
        if self.fault_reason:
            return Twist(), self.fault_reason
        if self.scan is None or self.scan_time is None or now - self.scan_time > SCAN_TIMEOUT:
            return Twist(), "scan-timeout"
        if self.raw_time is None or now - self.raw_time > RAW_TIMEOUT:
            return Twist(), "raw-command-timeout"
        return self.limited(self.raw, MAX_FORWARD, MAX_REVERSE, MAX_ANGULAR, "")

    def limited(self, command, max_forward, max_reverse, max_angular, prefix):
        if not all(math.isfinite(v) for v in (command.linear.x, command.angular.z)):
            return Twist(), prefix + "invalid-command"
        linear = clamp(command.linear.x, -max_reverse, max_forward)
        angular = clamp(command.angular.z, -max_angular, max_angular)
        clearance = clearances(self.scan)
        if linear > 0.0 and clearance["front"] < FRONT_STOP_M:
            return Twist(), prefix + "front-obstacle"
        if linear < 0.0 and clearance["rear"] < REAR_STOP_M:
            return Twist(), prefix + "rear-obstacle"
        if abs(angular) > 1e-4 and clearance["all"] < ROTATION_STOP_M:
            return Twist(), prefix + "rotation-obstacle"
        output = Twist()
        output.linear.x = linear
        output.angular.z = angular
        return output, prefix + "clear"

    def timer_callback(self, _event):
        with self.lock:
            if self.stopping:
                return
            output, reason = self.evaluate()
            path_m = self.path_m
            yaw_travel = self.yaw_travel
            try:
                self.output.publish(output)
                self.state.publish(String(data="{} path_m={:.3f} yaw_rad={:.3f}".format(
                    reason, path_m, yaw_travel)))
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    raise

    def shutdown(self):
        with self.lock:
            self.stopping = True
            self.emergency = True
        self.timer.shutdown()
        zero = Twist()
        for _ in range(10):
            try:
                self.output.publish(zero)
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    raise
                break
            time.sleep(0.02)

