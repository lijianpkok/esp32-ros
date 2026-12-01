import math
import threading
import time
import unittest
from pathlib import Path as FilePath
import xml.etree.ElementTree as ET
from unittest import mock
from types import SimpleNamespace
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_srvs.srv import SetBoolRequest
from move_base_msgs.msg import MoveBaseActionGoal
from robot_navigation.supervisor import NavigationSupervisor, goal_cell_reason
from robot_navigation.goal_validation import plan_unsafe


class Pub:
    def __init__(self): self.messages = []
    def publish(self, message): self.messages.append(message)
    def get_num_connections(self): return 1


class SupervisorTest(unittest.TestCase):
    def grid(self, value=0):
        g=OccupancyGrid();g.header.frame_id='map'
        g.info.width=g.info.height=10;g.info.resolution=.1
        g.data=[value]*100
        return g

    def goal(self):
        g=PoseStamped();g.header.frame_id='map';g.pose.position.x=.25;g.pose.position.y=.25
        g.pose.orientation.w=1
        return g

    def supervisor(self):
        s=NavigationSupervisor.__new__(NavigationSupervisor)
        s.lock=threading.RLock();s.enabled=False;s.pending=None;s.grid=self.grid();s.costmap=self.grid()
        s.active_id=None;s.goal_serial=0;s.submitted_ros=None;s.submitted_goal_id=None;s.state_text='';s.stopping=False
        for name in ('stop_pub','cancel_pub','goal_pub','action_goal_pub','heartbeat','state_pub'): setattr(s,name,Pub())
        return s

    def test_goal_rejections(self):
        g=self.goal()
        self.assertIsNone(goal_cell_reason(g,self.grid()))
        self.assertEqual(goal_cell_reason(g,None),'no-map')
        self.assertEqual(goal_cell_reason(g,self.grid(-1)),'unknown-cell')
        self.assertEqual(goal_cell_reason(g,self.grid(100)),'occupied-cell')
        g.pose.position.x=float('nan')
        self.assertEqual(goal_cell_reason(g,self.grid()),'nonfinite-goal')

    def test_no_distance_or_heading_gate(self):
        for x,yaw in ((.01,0),(.95,math.pi)):
            g=self.goal();g.pose.position.x=x
            g.pose.orientation.w=math.cos(yaw/2);g.pose.orientation.z=math.sin(yaw/2)
            self.assertIsNone(goal_cell_reason(g,self.grid()))

    def test_disarmed_goal_never_forwarded(self):
        s=self.supervisor();s.goal_callback(self.goal())
        self.assertIsNone(s.pending)
        self.assertFalse(s.goal_pub.messages)
        self.assertTrue(s.stop_pub.messages[-1].data)

    def test_valid_path_arms_only_after_action_and_plan_association(self):
        s=self.supervisor();s.enable_callback(SetBoolRequest(data=True));s.goal_callback(self.goal())
        s.submitted_ros=rospy.Time(10);s.active_id='this-action'
        p=Path();p.header.frame_id='map';p.header.stamp=rospy.Time(11);p.poses=[self.goal()]
        s.plan_callback(p)
        self.assertFalse(s.stop_pub.messages[-1].data)
        self.assertIsNone(s.pending)

    def test_obstacle_path_and_timeout_stay_stopped(self):
        s=self.supervisor();s.enable_callback(SetBoolRequest(data=True));s.goal_callback(self.goal())
        s.submitted_ros=rospy.Time(10);s.active_id='this-action';s.costmap=self.grid(100)
        p=Path();p.header.frame_id='map';p.header.stamp=rospy.Time(11);p.poses=[self.goal()]
        s.plan_callback(p)
        self.assertTrue(s.stop_pub.messages[-1].data)
        self.assertIsNone(s.pending)
        s.goal_callback(self.goal());s.pending=(self.goal(),time.monotonic()-16,2)
        s.tick(None)
        self.assertIn('timeout',s.state_text)
        self.assertTrue(s.stop_pub.messages[-1].data)

    def test_stale_plan_or_result_cannot_unlock_or_cancel_new_action(self):
        s=self.supervisor();s.enabled=True;s.goal_callback(self.goal())
        s.submitted_ros=rospy.Time(10);s.active_id='new-action'
        p=Path();p.header.frame_id='map';p.header.stamp=rospy.Time(9);p.poses=[self.goal()]
        s.plan_callback(p)
        self.assertTrue(s.stop_pub.messages[-1].data)
        s.result_callback(SimpleNamespace(status=SimpleNamespace(goal_id=SimpleNamespace(id='old-action'))))
        self.assertIsNotNone(s.pending)

    def submit(self, supervisor, seconds=10):
        supervisor.enabled=True;supervisor.goal_callback(self.goal())
        goal,_,serial=supervisor.pending
        supervisor.pending=(goal,time.monotonic()-.5,serial)
        with mock.patch.object(rospy.Time,'now',return_value=rospy.Time(seconds),create=True):
            supervisor.tick(None)
        return supervisor.action_goal_pub.messages[-1]

    def test_explicit_action_id_reaches_plan_validation_and_matching_result(self):
        s=self.supervisor();action=self.submit(s)
        self.assertTrue(action.goal_id.id)
        self.assertEqual(action.goal_id.id,s.submitted_goal_id)
        self.assertEqual(action.goal_id.stamp.to_sec(),10)
        self.assertIsNone(s.active_id)
        self.assertTrue(s.stop_pub.messages[-1].data)
        s.action_callback(action)
        p=Path();p.header.frame_id='map';p.header.stamp=rospy.Time(11);p.poses=[self.goal()]
        s.plan_callback(p)
        self.assertFalse(s.stop_pub.messages[-1].data)
        self.assertEqual(s.state_text,'armed:following-validated-path')
        s.result_callback(SimpleNamespace(status=SimpleNamespace(goal_id=action.goal_id,status=3)))
        self.assertTrue(s.stop_pub.messages[-1].data)
        self.assertEqual(s.state_text,'finished:status-3')

    def test_explicit_action_still_rejects_unsafe_path_without_arming(self):
        s=self.supervisor();action=self.submit(s);s.action_callback(action)
        s.costmap=self.grid(100)
        p=Path();p.header.frame_id='map';p.header.stamp=rospy.Time(11);p.poses=[self.goal()]
        s.plan_callback(p)
        self.assertEqual(s.state_text,'rejected:unsafe-global-plan')
        self.assertTrue(s.stop_pub.messages[-1].data)
        self.assertIsNone(s.submitted_goal_id)

    def test_waiting_tick_does_not_resubmit_same_action(self):
        s=self.supervisor();self.submit(s)
        for _ in range(3):s.tick(None)
        self.assertEqual(len(s.action_goal_pub.messages),1)
        self.assertEqual(len(s.goal_pub.messages),1)

    def test_empty_simple_goal_id_does_not_bypass_action_association(self):
        s=self.supervisor();self.submit(s)
        legacy=MoveBaseActionGoal();legacy.header.stamp=rospy.Time(10)
        legacy.goal.target_pose=self.goal()
        s.action_callback(legacy)
        self.assertIsNone(s.active_id)
        p=Path();p.header.frame_id='map';p.header.stamp=rospy.Time(11);p.poses=[self.goal()]
        s.plan_callback(p)
        self.assertTrue(s.stop_pub.messages[-1].data)
        self.assertIsNotNone(s.pending)

    def test_previous_action_with_same_coordinates_cannot_unlock_new_goal(self):
        s=self.supervisor();old=self.submit(s,10);new=self.submit(s,12)
        self.assertNotEqual(old.goal_id.id,new.goal_id.id)
        s.action_callback(old)
        self.assertIsNone(s.active_id)
        s.result_callback(SimpleNamespace(status=SimpleNamespace(goal_id=old.goal_id,status=2)))
        self.assertIsNotNone(s.pending)
        s.action_callback(new)
        self.assertEqual(s.active_id,new.goal_id.id)

    def test_wrong_frame_action_does_not_associate(self):
        s=self.supervisor();action=self.submit(s)
        # Independent message avoids mutating the stored pending PoseStamped.
        wrong=MoveBaseActionGoal();wrong.goal_id=action.goal_id
        wrong.goal.target_pose=self.goal();wrong.goal.target_pose.header.frame_id='odom'
        s.action_callback(wrong)
        self.assertIsNone(s.active_id)

    def test_no_action_server_connection_keeps_emergency_and_times_out(self):
        s=self.supervisor();s.action_goal_pub.get_num_connections=lambda:0
        s.enabled=True;s.goal_callback(self.goal())
        goal,_,serial=s.pending;s.pending=(goal,time.monotonic()-.5,serial)
        s.tick(None)
        self.assertFalse(s.action_goal_pub.messages)
        self.assertIsNone(s.submitted_goal_id)
        self.assertTrue(s.stop_pub.messages[-1].data)
        s.pending=(goal,time.monotonic()-16,serial);s.tick(None)
        self.assertEqual(s.state_text,'rejected:global-plan-timeout')

    def test_launch_does_not_reinject_audit_goal_as_second_action(self):
        launch=FilePath(__file__).resolve().parents[2]/'ros_ws/src/robot_navigation/launch/include/navigation_planners.launch'
        remaps={item.get('from'):item.get('to') for item in ET.parse(launch).getroot().iter('remap')}
        self.assertEqual(remaps['move_base_simple/goal'],'/navigation/unused_simple_goal')
        self.assertEqual(remaps['cmd_vel'],'/navigation/raw_cmd_vel')


if __name__=='__main__': unittest.main()
