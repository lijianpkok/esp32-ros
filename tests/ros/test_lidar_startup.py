"""Bounded PTY startup grace without network, PTY devices or hardware."""
import unittest
from unittest import mock
from chassis_driver.lidar_bridge import NetworkPty


class LidarStartupTest(unittest.TestCase):
    def bridge(self):
        bridge = NetworkPty.__new__(NetworkPty)
        bridge.master = 100
        bridge.consumer_startup_deadline = 15.0
        return bridge

    def run_write(self, start, ready_at):
        now = [start]
        def select_ready(*args):
            now[0] += .1
            return ([], [100] if now[0] >= ready_at else [], [])
        with mock.patch('chassis_driver.lidar_bridge.time.monotonic', side_effect=lambda:now[0]), \
             mock.patch('chassis_driver.lidar_bridge.select.select', side_effect=select_ready), \
             mock.patch('chassis_driver.lidar_bridge.os.write', side_effect=lambda fd,data:len(data)):
            self.bridge().write_all(b'frame')
        return now[0]

    def test_slow_initial_roslaunch_has_time_to_open_consumer(self):
        self.assertGreaterEqual(self.run_write(0, 5), 5)

    def test_startup_wait_still_has_fifteen_second_limit(self):
        with self.assertRaisesRegex(TimeoutError, 'PTY consumer'):
            self.run_write(0, 100)

    def test_later_consumer_stall_keeps_two_second_guard(self):
        with self.assertRaisesRegex(TimeoutError, 'PTY consumer'):
            self.run_write(20, 23)


if __name__ == '__main__': unittest.main()
