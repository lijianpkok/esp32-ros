#!/usr/bin/env python3
import rospy
from robot_navigation.safety import SafetyGate
rospy.init_node("navigation_safety")
SafetyGate()
rospy.spin()
