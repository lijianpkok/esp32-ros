"""Keep the calibrated scan frame, TF and safety sectors consistent."""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from robot_navigation.safety import SafetyGate


class CalibratedDirectionTest(unittest.TestCase):
    def scan(self, angle, distance):
        s=LaserScan();s.header.frame_id='laser_link'
        s.angle_min=angle;s.angle_increment=.01;s.range_min=.02;s.range_max=12.;s.ranges=[distance]
        return s

    def limited(self, angle, distance, forward):
        gate=SafetyGate.__new__(SafetyGate);gate.scan=self.scan(angle,distance)
        command=Twist();command.linear.x=forward
        return gate.limited(command,.05,.015,.25,'teleop-')

    def test_front_20cm_blocks_forward_but_front_40cm_allows(self):
        self.assertEqual(self.limited(0,.199,.02)[1],'teleop-front-obstacle')
        self.assertEqual(self.limited(0,.373,.02)[1],'teleop-clear')

    def test_rear_does_not_masquerade_as_front(self):
        self.assertEqual(self.limited(math.pi,.15,.02)[1],'teleop-clear')
        self.assertEqual(self.limited(math.pi,.15,-.01)[1],'teleop-rear-obstacle')

    def test_lateral_points_are_not_front_or_rear(self):
        for angle in (-math.pi/2,math.pi/2):
            for linear in (.02,-.01):
                self.assertEqual(self.limited(angle,.18,linear)[1],'teleop-clear')

    def test_laser_tf_has_no_extra_half_turn_and_translation_is_retained(self):
        root=Path(__file__).resolve().parents[2]
        urdf=ET.parse(root/'ros_ws/src/robot_description/urdf/robot_description.urdf').getroot()
        joint=urdf.find("joint[@name='laser_joint']")
        self.assertEqual([float(v) for v in joint.find('origin').get('rpy').split()],[0.,0.,0.])
        self.assertEqual([float(v) for v in joint.find('origin').get('xyz').split()],[-.0064435,.002216,.078664])
        self.assertEqual(joint.find('parent').get('link'),'base_link')
        self.assertEqual(joint.find('child').get('link'),'laser_link')


if __name__=='__main__': unittest.main()
