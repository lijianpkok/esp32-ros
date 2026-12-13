#!/usr/bin/env python3
"""Focused no-hardware tests for the Stage 7 real-navigation safety gate."""

import threading
import time
import unittest

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32MultiArray

from chassis_driver.kinematics import twist_to_counts
from robot_navigation.safety import SafetyGate


class SafetyGateTest(unittest.TestCase):
    @staticmethod
    def gate(linear, angular):
        gate = SafetyGate.__new__(SafetyGate)
        gate.lock = threading.Lock()
        gate.raw = Twist()
        gate.raw.linear.x = linear
        gate.raw.angular.z = angular
        gate.teleop = Twist()
        gate.teleop_time = None
        gate.teleop_idle_since = None
        gate.teleop_override_pending = False
        gate.mode_switching = False
        gate.teleop_max_forward, gate.teleop_max_reverse, gate.teleop_max_angular = .20, .05, 1.0
        gate.fault_source = None
        gate.raw_time = time.monotonic()
        gate.scan = LaserScan()
        gate.scan.ranges = []
        gate.scan_time = time.monotonic()
        gate.heartbeat_time = time.monotonic()
        gate.emergency = False
        gate.fault_reason = None
        gate.path_m = 0.0
        gate.yaw_travel = 0.0
        gate.wheel_window = None
        return gate

    def test_velocity_caps_do_not_distort_valid_planner_command(self):
        output, reason = self.gate(0.050, 0.25).evaluate()
        self.assertEqual(reason, "clear")
        self.assertAlmostEqual(output.linear.x, 0.050)
        self.assertAlmostEqual(output.angular.z, 0.25)

    def test_shutdown_prevents_later_timer_motion(self):
        gate = self.gate(0.05, 0.25)
        gate.stopping = False
        messages=[]
        class Publisher:
            def publish(self, message): messages.append(message)
        class Timer:
            def shutdown(self): gate.timer_callback(None)
        gate.output=Publisher();gate.state=Publisher();gate.timer=Timer()
        gate.shutdown()
        gate.timer_callback(None)
        self.assertTrue(messages)
        self.assertTrue(all(m.linear.x == 0 and m.angular.z == 0 for m in messages))

    def test_approach_speed_is_not_raised_by_safety_layer(self):
        output, reason = self.gate(0.005, 0.03).evaluate()
        self.assertEqual(reason, "clear")
        self.assertAlmostEqual(output.linear.x, 0.005)
        self.assertAlmostEqual(output.angular.z, 0.03)

    def test_rotation_and_reverse_are_preserved_within_caps(self):
        output, reason = self.gate(0.0, 0.1).evaluate()
        self.assertEqual(reason, "clear")
        self.assertAlmostEqual(output.angular.z, 0.1)
        output, reason = self.gate(-0.01, 0.0).evaluate()
        self.assertEqual(reason, "clear")
        self.assertAlmostEqual(output.linear.x, -0.01)

    def test_out_of_range_commands_are_clamped(self):
        output, reason = self.gate(-0.1, 1.0).evaluate()
        self.assertEqual(reason, "clear")
        self.assertAlmostEqual(output.linear.x, -0.05)
        self.assertAlmostEqual(output.angular.z, 1.0)

    def test_asymmetric_wheel_stall_latches(self):
        gate = self.gate(0.020, 0.0)
        gate.wheel_window = (time.monotonic() - 2.0, 1000, 2000)
        gate.wheel_callback(Int32MultiArray(data=[1005, 2150, 218, 218, 20, 20]))
        self.assertEqual(gate.fault_reason, "wheel-stall-right")
        _, reason = gate.evaluate()
        self.assertEqual(reason, "wheel-stall-right")


if __name__ == "__main__":
    unittest.main()
