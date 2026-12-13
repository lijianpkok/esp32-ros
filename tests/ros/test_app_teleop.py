"""Teleop arbitration, timeout and fault-source tests; no socket or hardware."""
import math
import unittest
from unittest import mock
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32MultiArray, String
from robot_navigation.safety import RAW_TIMEOUT
import test_safety
import test_supervisor


class TeleopTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.clock = mock.patch('robot_navigation.safety.time.monotonic', side_effect=lambda: self.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        self.gate = test_safety.SafetyGateTest.gate(.04, .1)
        self.gate.emergency = True

    def push(self, linear=.04, angular=0):
        message = Twist(); message.linear.x = linear; message.angular.z = angular
        self.gate.teleop_callback(message)

    def assert_zero(self, reason):
        output, actual = self.gate.evaluate()
        self.assertEqual(actual, reason)
        self.assertEqual((output.linear.x, output.angular.z), (0, 0))

    def test_startup_and_idle_zero_messages_do_not_arm_motion(self):
        self.assert_zero('emergency-stop')
        self.push(0)
        self.assert_zero('emergency-stop')

    def test_manual_motion_requires_scan_but_not_supervisor_heartbeat(self):
        self.gate.heartbeat_time = None
        self.push()
        output, reason = self.gate.evaluate()
        self.assertEqual(reason, 'teleop-clear')
        self.assertAlmostEqual(output.linear.x, .04)
        self.gate.scan_time = None
        self.assert_zero('scan-timeout')

    def test_stale_command_stops_and_late_zero_does_not_revive_it(self):
        self.push()
        self.now += RAW_TIMEOUT + .001
        self.assert_zero('emergency-stop')
        self.push(0)
        self.assert_zero('emergency-stop')

    def test_teleop_scan_timeout(self):
        self.now += .51
        self.push()
        self.assert_zero('scan-timeout')

    def test_zero_teleop_does_not_interrupt_navigation(self):
        self.gate.emergency = False
        self.push(0)
        output, reason = self.gate.evaluate()
        self.assertEqual(reason, 'clear')
        self.assertAlmostEqual(output.linear.x, .04)

    def test_override_zero_first_then_wait_for_supervisor_disarm(self):
        self.gate.emergency = False
        self.push()
        self.assert_zero('teleop-override')
        self.gate.emergency_callback(Bool(data=True))
        self.assertEqual(self.gate.evaluate()[1], 'teleop-clear')

    def test_release_cannot_cancel_the_pending_navigation_cancellation(self):
        self.gate.emergency = False
        self.push()
        self.assert_zero('teleop-override')
        self.push(0)
        self.assert_zero('teleop-override')
        self.gate.emergency_callback(Bool(data=True))
        self.assert_zero('emergency-stop')

    def test_caps_and_nonfinite_inputs(self):
        for linear, angular, expected in ((1, 2, (.20, 1.0)), (-1, -2, (-.05, -1.0))):
            self.push(linear, angular)
            output, _ = self.gate.evaluate()
            self.assertEqual((output.linear.x, output.angular.z), expected)
        for bad in (float('nan'), float('inf')):
            self.push(bad)
            self.assert_zero('teleop-invalid-command')

    def test_forward_reverse_rotation_obstacles(self):
        self.gate.scan.angle_increment = 0
        self.gate.scan.range_min, self.gate.scan.range_max = .01, 8
        for linear, angular, angle, distance, reason in (
                (.04, 0, 0, .20, 'teleop-front-obstacle'),
                (-.01, 0, math.pi, .15, 'teleop-rear-obstacle'),
                (0, .2, math.pi/2, .10, 'teleop-rotation-obstacle')):
            self.gate.scan.angle_min = angle
            self.gate.scan.ranges = [distance]
            self.push(linear, angular)
            self.assert_zero(reason)

    def test_teleop_stall_latches_and_clears_only_after_continuous_release(self):
        self.push()
        self.gate.wheel_window = (self.now-2, 1000, 2000)
        self.gate.wheel_callback(Int32MultiArray(data=[1005, 2150, 218, 218, 20, 20]))
        self.assertEqual(self.gate.fault_source, 'teleop')
        self.assert_zero('wheel-stall-right')
        self.push(0); self.gate.evaluate()
        self.now += .99; self.gate.evaluate()
        self.assertEqual(self.gate.fault_reason, 'wheel-stall-right')
        self.push(); self.gate.evaluate()  # Interrupted release must restart the 1s timer.
        self.push(0); self.gate.evaluate()
        self.now += 1.01; self.gate.evaluate()
        self.assertIsNone(self.gate.fault_reason)
        self.assertIsNone(self.gate.wheel_window)

    def test_navigation_stall_is_never_automatically_cleared_by_release(self):
        self.gate.fault_reason, self.gate.fault_source = 'wheel-stall-both', 'nav'
        self.gate.evaluate(); self.now += 2; self.gate.evaluate()
        self.assertEqual(self.gate.fault_reason, 'wheel-stall-both')

    def test_small_wheel_targets_do_not_trigger_stall_detection(self):
        self.push(.005)
        self.gate.wheel_window = (self.now-2, 1000, 2000)
        self.gate.wheel_callback(Int32MultiArray(data=[1000, 2000, 50, 50, 10, 10]))
        self.assertIsNone(self.gate.fault_reason)

    def test_mode_switch_stops_both_inputs_and_discards_previous_teleop(self):
        self.push()
        self.gate.mode_switch_callback(Bool(data=True))
        self.assert_zero('mode-switching')
        self.gate.mode_switch_callback(Bool(data=False))
        self.assert_zero('emergency-stop')

    def test_supervisor_cancel_preserves_enable_but_fault_disables_it(self):
        supervisor = test_supervisor.SupervisorTest().supervisor()
        supervisor.enabled, supervisor.active_id = True, 'goal-1'
        supervisor.safety_callback(String(data='teleop-override path_m=0'))
        self.assertTrue(supervisor.enabled)
        self.assertIsNone(supervisor.active_id)
        self.assertEqual(supervisor.state_text, 'cancelled:teleop-override')
        self.assertTrue(supervisor.stop_pub.messages[-1].data)
        supervisor.safety_callback(String(data='wheel-stall-left'))
        self.assertFalse(supervisor.enabled)


if __name__ == '__main__': unittest.main()
