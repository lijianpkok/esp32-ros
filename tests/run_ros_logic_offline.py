#!/usr/bin/env python3
"""Portable logic tests with message doubles. Does not certify ROS integration."""
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock


def install_doubles():
    if sys.platform == 'win32':
        # Tests replace PTY I/O explicitly; Windows cannot open a Unix PTY.
        for name in ('pty', 'tty'):
            sys.modules[name] = types.ModuleType(name)
    class Time:
        def __init__(self, secs=0, nsecs=0): self.value = secs+nsecs/1e9
        def __lt__(self, other): return self.value < other.value
        def __ge__(self, other): return self.value >= other.value
        def to_sec(self): return self.value
    def vec(): return types.SimpleNamespace(x=0., y=0., z=0.)
    def pose(): return types.SimpleNamespace(position=vec(), orientation=types.SimpleNamespace(x=0.,y=0.,z=0.,w=0.))
    def header(): return types.SimpleNamespace(frame_id='', seq=0, stamp=Time())
    class Twist:
        def __init__(self): self.linear, self.angular = vec(), vec()
    class LaserScan:
        def __init__(self):
            self.header=header()
            self.ranges=[]; self.angle_min=0.; self.angle_increment=0.; self.range_min=0.; self.range_max=0.
    class PoseStamped:
        def __init__(self): self.header, self.pose = header(), pose()
    class OccupancyGrid:
        def __init__(self):
            self.header=header(); self.data=[]
            self.info=types.SimpleNamespace(resolution=0.,width=0,height=0,origin=pose())
    class PathMessage:
        def __init__(self): self.header, self.poses = header(), []
    class Value:
        def __init__(self, data=None): self.data=data
    class Response:
        def __init__(self, success=False, message=''): self.success,self.message=success,message
    class GoalID:
        def __init__(self): self.stamp,self.id=Time(),''
    class MoveBaseActionGoal:
        def __init__(self):
            self.header=header();self.goal_id=GoalID()
            self.goal=types.SimpleNamespace(target_pose=PoseStamped())
    def module(name, **attributes):
        value=types.ModuleType(name); value.__dict__.update(attributes); sys.modules[name]=value
        return value
    for name, classes in {
        'geometry_msgs':dict(Twist=Twist,PoseStamped=PoseStamped),
        'nav_msgs':dict(OccupancyGrid=OccupancyGrid,Path=PathMessage,Odometry=object),
        'sensor_msgs':dict(LaserScan=LaserScan),
        'std_msgs':dict(Bool=Value,Int32=Value,Int32MultiArray=Value,Float32=Value,String=Value,Empty=object),
        'actionlib_msgs':dict(GoalID=GoalID),
        'move_base_msgs':dict(MoveBaseActionGoal=MoveBaseActionGoal,MoveBaseActionResult=object),
    }.items():
        child=module(name+'.msg',**classes);module(name,msg=child)
    child=module('std_srvs.srv',SetBool=object,SetBoolRequest=Value,SetBoolResponse=Response)
    module('std_srvs',srv=child)
    module('rospy',Time=Time,ROSException=RuntimeError,logwarn=Mock(),logwarn_throttle=Mock(),is_shutdown=lambda:False)
    module('tf',transformations=types.SimpleNamespace(quaternion_from_euler=lambda x,y,z:(0,0,math.sin(z/2),math.cos(z/2))))


if __name__ == '__main__':
    install_doubles()
    root=Path(__file__).resolve().parents[1]
    for name in ('chassis_driver','robot_navigation'):
        sys.path.insert(0,str(root/'ros_ws/src'/name/'src'))
    suite=unittest.defaultTestLoader.discover(str(root/'tests/ros'),pattern='test_*.py')
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    print('Scope: message doubles, no ROS master, sockets, launch, or hardware.')
    sys.exit(not result.wasSuccessful())
