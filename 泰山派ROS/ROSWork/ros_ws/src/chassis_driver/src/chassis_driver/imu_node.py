#!/usr/bin/env python3
"""Publish the ESP32 BMI270 TCP stream as sensor_msgs/Imu raw SI data."""

import socket
import time

import rospy
from sensor_msgs.msg import Imu

from .imu_protocol import Parser, read_header, to_si


def run():
    rospy.init_node("bmi270_tcp")
    host = rospy.get_param("~host", "192.168.50.1")
    port = int(rospy.get_param("~port", rospy.get_param("~imu_port", 8084)))
    frame_id = rospy.get_param("~frame_id", "imu_link")
    topic = rospy.get_param("~topic", "/imu/imu_raw")
    publisher = rospy.Publisher(topic, Imu, queue_size=100)
    parser = Parser()
    while not rospy.is_shutdown():
        try:
            with socket.create_connection((host, port), timeout=5) as connection:
                connection.settimeout(2)
                pending = read_header(connection)
                last_sequence = None
                base_device_us = None
                base_ros_time = None
                rospy.loginfo("BMI270 stream connected to %s:%d", host, port)
                while not rospy.is_shutdown():
                    chunk = pending or connection.recv(4096)
                    pending = b""
                    if not chunk:
                        raise EOFError("BMI270 stream closed")
                    for record in parser.feed(chunk):
                        if last_sequence is not None and record["sequence"] != (last_sequence + 1) & 0xffffffff:
                            rospy.logwarn_throttle(5, "BMI270 sequence gap")
                        last_sequence = record["sequence"]
                        acceleration, angular_velocity = to_si(record)
                        if base_device_us is None or record["timestamp_us"] < base_device_us:
                            base_device_us = record["timestamp_us"]
                            base_ros_time = rospy.Time.now()
                        message = Imu()
                        message.header.seq = record["sequence"]
                        message.header.stamp = base_ros_time + rospy.Duration.from_sec(
                            (record["timestamp_us"] - base_device_us) / 1000000.0)
                        message.header.frame_id = frame_id
                        message.orientation.w = 1.0
                        message.orientation_covariance[0] = -1.0
                        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = acceleration
                        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = angular_velocity
                        publisher.publish(message)
        except (OSError, ValueError, EOFError) as error:
            rospy.logwarn_throttle(5, "BMI270 stream unavailable: %s", error)
            time.sleep(1)

