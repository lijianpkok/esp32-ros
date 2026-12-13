#!/usr/bin/env python3
import math
import unittest

from chassis_driver.kinematics import (LEFT_METERS_PER_COUNT, RIGHT_METERS_PER_COUNT,
                                   MAX_COUNTS_S, Odometry, twist_to_counts)


class KinematicsTest(unittest.TestCase):
    def test_straight_independent_cpr(self):
        right, left, scale = twist_to_counts(0.01, 0.0)
        self.assertEqual(scale, 1.0)
        self.assertAlmostEqual(right * RIGHT_METERS_PER_COUNT, 0.01, delta=0.0001)
        self.assertAlmostEqual(left * LEFT_METERS_PER_COUNT, 0.01, delta=0.0001)

    def test_rotation_and_saturation_preserve_signs(self):
        right, left, scale = twist_to_counts(0.0, 0.5)
        self.assertGreater(right, 0)
        self.assertLess(left, 0)
        right, left, scale = twist_to_counts(1.0, 2.0)
        self.assertLess(scale, 1.0)
        self.assertLessEqual(max(abs(right), abs(left)), MAX_COUNTS_S)

    def test_requested_speed_corners_fit_new_firmware_and_legacy_still_clamps(self):
        from chassis_driver.kinematics import clamp_pair
        right_mpc, left_mpc = math.pi*.0443/1476, math.pi*.0443/1473
        for v in (-.05, .10, .20):
            for w in (-1., 0., 1.):
                right, left, scale = twist_to_counts(v, w, right_mpc, left_mpc, .103)
                self.assertEqual(scale, 1.)
                self.assertLessEqual(max(abs(right), abs(left)), 2800)
                recovered_v = (right*right_mpc+left*left_mpc)/2
                recovered_w = (right*right_mpc-left*left_mpc)/.103
                self.assertAlmostEqual(recovered_v, v, delta=.0001)
                self.assertAlmostEqual(recovered_w, w, delta=.001)
        right, left, _ = twist_to_counts(.20, 1., right_mpc, left_mpc, .103)
        right, left, scale = clamp_pair(right, left, 600)
        self.assertLess(scale, 1.)
        self.assertLessEqual(max(abs(right), abs(left)), 600)

    def test_five_centimeters_per_second_is_not_clamped(self):
        right, left, scale = twist_to_counts(0.05, 0.0)
        self.assertEqual(scale, 1.0)
        self.assertAlmostEqual(right * RIGHT_METERS_PER_COUNT, 0.05, delta=0.0001)
        self.assertAlmostEqual(left * LEFT_METERS_PER_COUNT, 0.05, delta=0.0001)

    def test_odometry_straight_and_rotation(self):
        odom = Odometry()
        self.assertIsNone(odom.update(0, 0, 1.0))
        result = odom.update(1476, 1473, 2.0)
        self.assertAlmostEqual(result["x"], math.pi * 0.043, places=6)
        self.assertAlmostEqual(result["yaw"], 0.0, places=6)
        result = odom.update(1476 + 100, 1473 - 100, 3.0)
        self.assertGreater(result["yaw"], 0.0)


if __name__ == "__main__":
    unittest.main()
