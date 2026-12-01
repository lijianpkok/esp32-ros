"""Extracted navigation lifecycle: stop, validate goal/path, then permit motion.

The original real-robot harness used the same 15 s planning deadline, 0.20 m
endpoint association and unknown/lethal path rejection. Operator permission is
now explicit through a ROS service; startup always remains disarmed.
"""
import math
import threading
import time
import uuid
import rospy
from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseActionGoal, MoveBaseActionResult
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool, SetBoolResponse
from .goal_validation import plan_unsafe


def goal_cell_reason(goal, grid):
    if grid is None:
        return 'no-map'
    if goal.header.frame_id.lstrip('/') != 'map':
        return 'goal-frame-must-be-map'
    p = goal.pose.position
    q = goal.pose.orientation
    if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
        return 'nonfinite-goal'
    if abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) > 0.01:
        return 'invalid-orientation'
    r, o = grid.info.resolution, grid.info.origin.position
    if r <= 0:
        return 'invalid-map'
    x, y = math.floor((p.x-o.x)/r), math.floor((p.y-o.y)/r)
    if not (0 <= x < grid.info.width and 0 <= y < grid.info.height):
        return 'outside-map'
    value = grid.data[y*grid.info.width+x]
    return 'unknown-cell' if value < 0 else 'occupied-cell' if value >= 65 else None


class NavigationSupervisor:
    def __init__(self):
        self.lock = threading.RLock()
        self.enabled = False
        self.pending = None
        self.grid = self.costmap = None
        self.active_id = None
        self.goal_serial = 0
        self.submitted_ros = None
        self.submitted_goal_id = None
        self.stopping = False
        self.state_text = 'disarmed:enable-service-required'
        self.stop_pub = rospy.Publisher('/navigation/emergency_stop', Bool, queue_size=1, latch=True)
        self.heartbeat = rospy.Publisher('/navigation/safety_heartbeat', Empty, queue_size=1)
        self.goal_pub = rospy.Publisher('/navigation/validated_goal', PoseStamped, queue_size=1)
        self.action_goal_pub = rospy.Publisher('/move_base/goal', MoveBaseActionGoal, queue_size=1)
        self.cancel_pub = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
        self.state_pub = rospy.Publisher('/navigation/goal_state', String, queue_size=10, latch=True)
        rospy.Subscriber('/map', OccupancyGrid, self.map_callback, queue_size=1)
        rospy.Subscriber('/move_base/global_costmap/costmap', OccupancyGrid, self.costmap_callback, queue_size=1)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal_callback, queue_size=1)
        rospy.Subscriber('/move_base/GlobalPlanner/plan', Path, self.plan_callback, queue_size=2)
        rospy.Subscriber('/move_base/goal', MoveBaseActionGoal, self.action_callback, queue_size=5)
        rospy.Subscriber('/move_base/result', MoveBaseActionResult, self.result_callback, queue_size=5)
        rospy.Subscriber('/navigation/safety_state', String, self.safety_callback, queue_size=5)
        self.service = rospy.Service('/navigation/enable', SetBool, self.enable_callback)
        self.stop_pub.publish(Bool(data=True))
        self.timer = rospy.Timer(rospy.Duration(0.05), self.tick)
        rospy.on_shutdown(self.shutdown)

    def map_callback(self, message):
        with self.lock:
            self.grid = message

    def costmap_callback(self, message):
        with self.lock:
            self.costmap = message

    def stop(self, reason):
        self.stop_pub.publish(Bool(data=True))
        self.cancel_pub.publish(GoalID())
        self.active_id = None
        self.pending = None
        self.submitted_ros = None
        self.submitted_goal_id = None
        self.state_text = reason

    def enable_callback(self, request):
        with self.lock:
            self.enabled = bool(request.data)
            self.stop('ready:select-new-goal' if self.enabled else 'disarmed:operator')
            return SetBoolResponse(success=True, message=self.state_text)

    def goal_callback(self, goal):
        with self.lock:
            self.stop('validating')
            if not self.enabled:
                self.state_text = 'rejected:enable-service-required'
                return
            reason = goal_cell_reason(goal, self.grid)
            if reason:
                self.state_text = 'rejected:' + reason
                return
            self.goal_serial += 1
            self.pending = (goal, time.monotonic(), self.goal_serial)
            self.submitted_ros = None

    def tick(self, _event):
        with self.lock:
            if self.stopping:
                return
            self.heartbeat.publish(Empty())
            if self.pending:
                goal, started, serial = self.pending
                if time.monotonic() - started > 15.0:
                    self.stop('rejected:global-plan-timeout')
                elif self.submitted_ros is None and time.monotonic() - started >= 0.25:
                    # Stop/cancel has time to reach the previous action before replacement.
                    if self.action_goal_pub.get_num_connections():
                        goal.header.stamp = rospy.Time.now()
                        goal.header.seq = serial
                        self.submitted_ros = goal.header.stamp
                        # move_base's simple-goal adapter publishes an empty
                        # GoalID; actionlib generates its ID only server-side.
                        # Submit an explicit ID so goal/path/result association
                        # uses the same identifier on both sides of the wire.
                        self.submitted_goal_id = 'navigation-supervisor-' + uuid.uuid4().hex
                        action = MoveBaseActionGoal()
                        action.header.stamp = self.submitted_ros
                        action.goal_id.stamp = self.submitted_ros
                        action.goal_id.id = self.submitted_goal_id
                        action.goal.target_pose = goal
                        self.action_goal_pub.publish(action)
                        # Audit topic only; launch disconnects the simple-goal
                        # adapter to avoid submitting the same target twice.
                        self.goal_pub.publish(goal)
                        self.state_text = 'validating:global-plan'
            self.state_pub.publish(String(data=self.state_text))

    def action_callback(self, message):
        with self.lock:
            if not self.pending or self.submitted_ros is None:
                return
            goal = self.pending[0]
            candidate = message.goal.target_pose
            p, c = goal.pose.position, candidate.pose.position
            if (message.goal_id.id and message.goal_id.id == self.submitted_goal_id and
                    message.goal_id.stamp >= self.submitted_ros and
                    candidate.header.frame_id.lstrip('/') == goal.header.frame_id.lstrip('/') and
                    math.hypot(p.x-c.x, p.y-c.y) < 1e-4):
                self.active_id = message.goal_id.id

    def plan_callback(self, plan):
        with self.lock:
            if not self.pending or self.submitted_ros is None or not self.active_id or not plan.poses:
                return
            if plan.header.stamp < self.submitted_ros:
                return
            goal = self.pending[0]
            p, end = goal.pose.position, plan.poses[-1].pose.position
            if math.hypot(end.x-p.x, end.y-p.y) > 0.20:
                return
            if self.costmap is None or plan.header.frame_id.lstrip('/') != self.costmap.header.frame_id.lstrip('/'):
                return
            if plan_unsafe(plan, self.costmap):
                self.stop('rejected:unsafe-global-plan')
                return
            self.pending = None
            self.stop_pub.publish(Bool(data=False))
            self.state_text = 'armed:following-validated-path'

    def result_callback(self, message):
        with self.lock:
            if self.active_id and message.status.goal_id.id == self.active_id:
                self.stop('finished:status-' + str(message.status.status))

    def safety_callback(self, message):
        with self.lock:
            if message.data.startswith('wheel-stall'):
                self.enabled = False
                self.stop('fault:' + message.data)
            elif message.data.startswith('teleop-override') and (self.active_id or self.pending):
                self.stop('cancelled:teleop-override')

    def shutdown(self):
        with self.lock:
            self.stopping = True
            self.enabled = False
            self.stop('disarmed:shutdown')
        self.timer.shutdown()
