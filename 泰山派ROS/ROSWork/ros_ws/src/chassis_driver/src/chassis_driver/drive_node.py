#!/usr/bin/env python3
"""ROS1 cmd_vel to ESP32 low-speed control with calibrated encoder odometry."""

import json
import math
import re
import socket
import threading
import time

import rospy
import tf
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Int32, Int32MultiArray

from .kinematics import MAX_COUNTS_S, Odometry as EncoderOdometry, clamp_pair, twist_to_counts
from .device_clock import FirmwareOdometry


HEADER = re.compile(
    rb"^STAGE5M_LOW_SPEED_V1 nonce=([0-9a-f]{8}) "
    rb"channels=A_RIGHT,B_LEFT units=edges_s max=(\d+) timeout_ms=500\n$"
)
TELEMETRY = re.compile(
    rb"^TELEMETRY pos_right=(-?\d+) pos_left=(-?\d+) "
    rb"target_right=(-?\d+) target_left=(-?\d+) duty_right=(\d+) duty_left=(\d+)\n$"
)


class DriveNode:
    def __init__(self):
        self.host = rospy.get_param("~host", "192.168.50.1")
        self.port = int(rospy.get_param("~port", rospy.get_param("~control_port", 8086)))
        self.command_timeout = float(rospy.get_param("~command_timeout", 0.3))
        self.manual_only = bool(rospy.get_param("~manual_only", False))
        self.odom_topic = rospy.get_param("~odom_topic", "/odom")
        self.publish_odom_tf = bool(rospy.get_param("~publish_odom_tf", True))
        self.lock = threading.Lock()
        self.target = (0, 0)
        self.last_command = 0.0
        self.velocity_window = float(rospy.get_param("~velocity_window", 0.30))
        self.wheel_track = float(rospy.get_param("~wheel_track", 0.123))
        diameter = float(rospy.get_param("~wheel_diameter", 0.043))
        right_cpr = float(rospy.get_param("~right_counts_per_revolution", 1476.0))
        left_cpr = float(rospy.get_param("~left_counts_per_revolution", 1473.0))
        if min(diameter, self.wheel_track, right_cpr, left_cpr) <= 0:
            raise ValueError("geometry and encoder parameters must be positive")
        self.right_m_per_count = math.pi * diameter / right_cpr
        self.left_m_per_count = math.pi * diameter / left_cpr
        self.odom = EncoderOdometry(self.velocity_window, self.right_m_per_count,
                                    self.left_m_per_count, self.wheel_track)
        self.publisher = rospy.Publisher(self.odom_topic, Odometry, queue_size=20)
        self.telemetry_publisher = rospy.Publisher(
            "/chassis/wheel_telemetry", Int32MultiArray, queue_size=20)
        self.sent_publisher = rospy.Publisher("/chassis/sent_wheel_targets", Int32MultiArray, queue_size=20)
        self.battery_publisher = rospy.Publisher("/base_ctrl_node/battery", Float32, queue_size=1, latch=True)
        self.last_battery_publish = None
        self.tf = tf.TransformBroadcaster()
        self.connection = None
        self.remote_max_counts = 400
        self.control_limit_publisher = rospy.Publisher(
            "/chassis/control_max_counts_s", Int32, queue_size=1, latch=True)
        if not self.manual_only:
            rospy.Subscriber("/cmd_vel", Twist, self.cmd_vel, queue_size=5)
        rospy.on_shutdown(self.shutdown)

    def cmd_vel(self, message):
        right, left, scale = twist_to_counts(message.linear.x, message.angular.z,
                                               self.right_m_per_count, self.left_m_per_count, self.wheel_track)
        right, left, remote_scale = clamp_pair(right, left, self.remote_max_counts)
        scale *= remote_scale
        with self.lock:
            self.target = (right, left)
            self.last_command = time.monotonic()
        rospy.loginfo_throttle(1.0, "cmd_vel target right=%d left=%d scale=%.3f", right, left, scale)

    def current_target(self):
        if self.manual_only:
            return 0, 0
        with self.lock:
            if time.monotonic() - self.last_command > self.command_timeout:
                return 0, 0
            return self.target

    def publish_battery(self, line):
        # Malformed/invalid ADC frames must never tear down the control socket.
        try:
            value = json.loads(line[len(b"BATTERY "):])
            if not isinstance(value, dict) or value.get("valid") != 1:
                return
            mv = value.get("input_mv")
            if (value.get("saturated", 0) != 0 or type(mv) is not int or mv < 0):
                raise ValueError("invalid battery voltage")
        except (ValueError, TypeError, UnicodeError) as error:
            rospy.logwarn_throttle(5.0, "Ignoring malformed BATTERY frame: %s", error)
            return
        now = time.monotonic()
        if self.last_battery_publish is None or now - self.last_battery_publish >= 1.0:
            self.battery_publisher.publish(Float32(data=mv / 1000.0))
            self.last_battery_publish = now

    @staticmethod
    def read_line(stream):
        line = stream.readline(512)
        if not line.endswith(b"\n"):
            raise RuntimeError("ESP32 closed the control stream")
        return line

    def publish_odom(self, right, left, sample_time=None, sample_stamp=None):
        now_wall = time.monotonic() if sample_time is None else sample_time
        result = self.odom.update(right, left, now_wall)
        if result is None:
            return
        stamp = rospy.Time.now() if sample_stamp is None else rospy.Time.from_sec(sample_stamp)
        quaternion = tf.transformations.quaternion_from_euler(0.0, 0.0, result["yaw"])
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = "odom"
        message.child_frame_id = "base_footprint"
        message.pose.pose.position.x = result["x"]
        message.pose.pose.position.y = result["y"]
        message.pose.pose.orientation.x, message.pose.pose.orientation.y = quaternion[0], quaternion[1]
        message.pose.pose.orientation.z, message.pose.pose.orientation.w = quaternion[2], quaternion[3]
        message.twist.twist.linear.x = result["linear"]
        message.twist.twist.angular.z = result["angular"]
        message.pose.covariance[0] = message.pose.covariance[7] = 0.02
        message.pose.covariance[35] = 0.05
        message.twist.covariance[0] = message.twist.covariance[7] = 0.03
        message.twist.covariance[35] = 0.08
        self.publisher.publish(message)
        if self.publish_odom_tf:
            self.tf.sendTransform((result["x"], result["y"], 0.0), quaternion,
                                  stamp, "base_footprint", "odom")

    def run_connection(self):
        sock = socket.create_connection((self.host, self.port), timeout=5)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        stream = sock.makefile("rb", buffering=0)
        try:
            header = self.read_line(stream)
        except BaseException:
            stream.close()
            sock.close()
            raise
        sock.settimeout(0.02)
        match = HEADER.fullmatch(header)
        if not match:
            stream.close()
            sock.close()
            raise RuntimeError("Unexpected control header: {!r}".format(header))
        nonce = match.group(1).decode("ascii")
        remote_max = int(match.group(2))
        if remote_max <= 0 or remote_max > MAX_COUNTS_S:
            stream.close()
            sock.close()
            raise RuntimeError("Unsafe ESP32 control limit: {}".format(remote_max))
        self.remote_max_counts = remote_max
        self.control_limit_publisher.publish(Int32(data=remote_max))
        self.connection = (sock, nonce)
        rospy.loginfo("Connected to calibrated ESP32 control service at %s:%d max_counts_s=%d",
                      self.host, self.port, remote_max)
        buffer = bytearray()
        next_command = 0.0
        device_clock = FirmwareOdometry()
        timed_odom = False
        # A connection starts a new sample-time domain; retain pose, establish
        # an encoder baseline, and never integrate a reset as physical travel.
        self.odom.previous_right = self.odom.previous_left = self.odom.previous_time = None
        self.odom.velocity = type(self.odom.velocity)(self.velocity_window)
        try:
            while not rospy.is_shutdown():
                now = time.monotonic()
                device_clock.check_stale(now)
                if now >= next_command:
                    right, left = self.current_target()
                    sock.sendall("SET_EDGES {} {} {}\n".format(right, left, nonce).encode("ascii"))
                    self.sent_publisher.publish(Int32MultiArray(data=[right, left]))
                    next_command = now + 0.05
                try:
                    chunk = sock.recv(4096)
                    if not chunk:
                        raise RuntimeError("ESP32 disconnected")
                    buffer.extend(chunk)
                except socket.timeout:
                    continue
                while b"\n" in buffer:
                    raw, _, remainder = buffer.partition(b"\n")
                    buffer = bytearray(remainder)
                    line = bytes(raw) + b"\n"
                    if line.startswith(b"BATTERY "):
                        self.publish_battery(line)
                        continue
                    if line.startswith(b'DIAG_INFO ') and b'timed_odom=1' in line:
                        timed_odom = True
                        device_clock.expect(time.monotonic())
                        rospy.loginfo('Using firmware-clock encoder odometry and TF timestamps')
                    if line.startswith(b'ODOM '):
                        sample = device_clock.parse(line, rospy.Time.now().to_sec(), time.monotonic())
                        if sample is not None:
                            self.publish_odom(*sample)
                    match = TELEMETRY.fullmatch(line)
                    if match:
                        values = tuple(int(value) for value in match.groups())
                        rospy.loginfo("wheel_telemetry pos_right=%d pos_left=%d target_right=%d target_left=%d duty_right=%d duty_left=%d",
                                       *values)
                        self.telemetry_publisher.publish(Int32MultiArray(data=list(values)))
                        if not timed_odom:
                            self.publish_odom(values[0], values[1])
                    elif line.startswith(b"REJECT"):
                        raise RuntimeError("ESP32 rejected ROS control: {!r}".format(line))
        finally:
            try:
                sock.sendall("STOP {}\n".format(nonce).encode("ascii"))
            except OSError:
                pass
            stream.close()
            sock.close()
            self.connection = None

    def spin(self):
        while not rospy.is_shutdown():
            try:
                self.run_connection()
            except Exception as error:
                rospy.logerr("ESP32 control connection failed: %s", error)
                rospy.sleep(1.0)

    def shutdown(self):
        with self.lock:
            self.target = (0, 0)
            self.last_command = 0.0
        if self.connection:
            sock, nonce = self.connection
            try:
                sock.sendall("STOP {}\n".format(nonce).encode("ascii"))
            except OSError:
                pass

