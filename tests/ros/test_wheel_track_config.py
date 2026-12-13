"""Measured wheel track reaches both inverse kinematics and encoder odometry."""
import json
import math
from pathlib import Path
import re
import unittest
from unittest import mock
from geometry_msgs.msg import Twist
from chassis_driver import drive_node
from chassis_driver.kinematics import Odometry, twist_to_counts

ROOT=Path(__file__).resolve().parents[2]


def configuration():
    text=(ROOT/'ros_ws/src/chassis_bringup/config/robots/my_car_v1.yaml').read_text()
    return {name:float(value) for name,value in re.findall(r'^(\w+):\s*([\d.]+)\s*$',text,re.M)}


class MeasuredWheelTrackTest(unittest.TestCase):
    def test_config_matches_candidate_diameter_and_preserves_cpr(self):
        config=configuration()
        self.assertEqual(config['wheel_track'],.103)
        self.assertEqual(config['wheel_diameter'],.0443)
        self.assertEqual(config['right_counts_per_revolution'],1476)
        self.assertEqual(config['left_counts_per_revolution'],1473)
        record=json.loads((ROOT/'docs/hardware/calibration.json').read_text(encoding='utf-8'))
        self.assertEqual(record['wheel_track_mm'],103)
        self.assertEqual(record['wheel_diameter_mm'],44.3)
        # Provenance may record partial ground checks without accepting the
        # complete calibration; do not require its initial untouched wording.
        self.assertTrue(record['wheel_diameter_calibration']['ground_validation'].endswith('PENDING'))
        self.assertAlmostEqual(record['meters_per_count']['physical_right'],math.pi*.0443/1476)
        self.assertAlmostEqual(record['meters_per_count']['physical_left'],math.pi*.0443/1473)
        self.assertEqual(record['wheel_track_calibration']['ground_rotation_validation'],'PENDING')

    def test_drive_node_uses_same_track_for_target_and_odometry(self):
        config=configuration()
        with mock.patch.object(drive_node.rospy,'get_param',side_effect=lambda key,default=None:config.get(key.lstrip('~'),default),create=True), \
             mock.patch.object(drive_node.rospy,'Publisher',create=True), \
             mock.patch.object(drive_node.rospy,'Subscriber',create=True), \
             mock.patch.object(drive_node.rospy,'on_shutdown',create=True), \
             mock.patch.object(drive_node.rospy,'loginfo_throttle',create=True), \
             mock.patch.object(drive_node.tf,'TransformBroadcaster',create=True):
            node=drive_node.DriveNode()
            self.assertEqual(node.wheel_track,.103)
            self.assertAlmostEqual(node.right_m_per_count,math.pi*.0443/1476)
            self.assertAlmostEqual(node.left_m_per_count,math.pi*.0443/1473)
            self.assertEqual(node.odom.wheel_track,.103)
            node.remote_max_counts=600
            command=Twist();command.angular.z=.25
            node.cmd_vel(command)
            expected=twist_to_counts(0,.25,node.right_m_per_count,node.left_m_per_count,.103)[:2]
            self.assertEqual(node.target,expected)
            self.assertNotEqual(expected,twist_to_counts(0,.25,node.right_m_per_count,node.left_m_per_count,.123)[:2])
            node.odom.update(0,0,1.)
            result=node.odom.update(*expected,2.)
            self.assertAlmostEqual(result['yaw'],.25,delta=.002)

    def test_track_change_preserves_straight_command_and_scales_turn(self):
        self.assertEqual(twist_to_counts(.02,0,wheel_track=.103),twist_to_counts(.02,0,wheel_track=.123))
        old,new=Odometry(wheel_track=.123),Odometry(wheel_track=.103)
        for model in (old,new):model.update(0,0,1.)
        a,b=old.update(100,-100,2.),new.update(100,-100,2.)
        self.assertAlmostEqual(b['yaw']/a['yaw'],.123/.103)


if __name__=='__main__':unittest.main()
