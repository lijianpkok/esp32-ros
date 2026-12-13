#!/usr/bin/env python3
import rospy
from chassis_driver.drive_node import DriveNode
rospy.init_node("esp32_drive")
DriveNode().spin()
