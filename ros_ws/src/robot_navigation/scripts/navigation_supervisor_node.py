#!/usr/bin/env python3
import rospy
from robot_navigation.supervisor import NavigationSupervisor

rospy.init_node('navigation_supervisor')
NavigationSupervisor()
rospy.spin()
