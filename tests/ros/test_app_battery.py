import json
import unittest
from unittest import mock
from chassis_driver.drive_node import DriveNode


class BatteryForwardingTest(unittest.TestCase):
    def setUp(self):
        self.node = DriveNode.__new__(DriveNode)
        self.node.battery_publisher = mock.Mock()
        self.node.last_battery_publish = None
        # rospy.logwarn_throttle uses ROS time even without publishers. These
        # unit tests deliberately run without init_node or a ROS master.
        warning = mock.patch('chassis_driver.drive_node.rospy.logwarn_throttle')
        self.warning = warning.start()
        self.addCleanup(warning.stop)

    def send(self, value):
        self.node.publish_battery(b'BATTERY '+json.dumps(value).encode())

    def test_valid_voltage_units_and_one_hz_limit(self):
        with mock.patch('chassis_driver.drive_node.time.monotonic', side_effect=[10, 10.1, 10.99, 11]):
            for _ in range(4): self.send(dict(valid=1, input_mv=8400, saturated=0))
        messages = self.node.battery_publisher.publish.call_args_list
        self.assertEqual(len(messages), 2)
        self.assertAlmostEqual(messages[0].args[0].data, 8.4)

    def test_invalid_saturated_or_malformed_frames_do_not_publish_or_raise(self):
        for value in ({'valid': 0, 'input_mv': 9456}, {'valid': 1, 'input_mv': -1},
                      {'valid': 1, 'input_mv': '8400'}, {'valid': 1, 'input_mv': 8400, 'saturated': 1},
                      [], {}, {'valid': 1}, {'valid': 1, 'input_mv': float('inf')}):
            self.send(value)
        self.node.publish_battery(b'BATTERY broken-json')
        self.node.publish_battery(b'BATTERY \xff')
        self.node.battery_publisher.publish.assert_not_called()
        self.assertIsNone(self.node.last_battery_publish)
        self.assertTrue(self.warning.called)


if __name__ == '__main__': unittest.main()
