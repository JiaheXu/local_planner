"""Action goals and Twist output; PC handles SDK enable."""
import math
import time
from collections import deque
from copy import deepcopy
from rclpy.duration import Duration
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseStamped, Twist
from local_planner_node import LocalPlanner, stamp_ns
from collision_feedback import choose_collision_source
from local_planner.msg import CurrentGoal, CurrentGoalResult
from goal_action_server import CURRENT, RESULT, planar_pose
from planner_process import positive_parameter, run_node


class BasicPlanner(LocalPlanner):
    # The PC owns hardware admission; plain Twist planning needs navigation only.
    requires_owner_status = False

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.ready_timeout = positive_parameter(self, 'goal_ready_timeout_s', 5.)
        self.auto_base_enable = None  # The enable service lives on PC domain 0.
        self.current = None
        self.current_started = False
        self.guides = deque()
        self.result_pub = self.create_publisher(CurrentGoalResult, RESULT, 10)
        self.create_subscription(CurrentGoal, CURRENT, self.receive_target, 10)
        self.create_timer(.05, self.track_target)

    def report_target(self, reason):
        self.result_pub.publish(CurrentGoalResult(goal_id=self.current.goal_id,
            sequence=self.current.sequence, reached=reason.startswith('goal pose reached within '),
            closest_reachable=reason.startswith('closest reachable point;'), message=reason))
        self.current = None
        self.current_started = False

    def receive_target(self, msg):
        same = self.current and (msg.goal_id, msg.sequence) == (self.current.goal_id, self.current.sequence)
        if msg.cancel:
            if same:
                self.cancel(reason='current goal canceled')
                self.report_target('current goal canceled')
            return
        if same:
            return
        try:
            if msg.via and not msg.follow_segment:
                raise ValueError('only recorded route segments may contain guides')
            guides = deque(PoseStamped(header=msg.pose.header, pose=p) for p in msg.via)
            for p in (*guides, msg.pose):
                planar_pose(p)
        except ValueError as exc:
            self.cancel(reason=str(exc))
            self.current = msg
            self.report_target(str(exc))
            return
        self.guides = guides
        if (self.current and self.current_started and self.session.goal is not None
                and self.backend == 'mpc' and not self.supervised_reverse_test
                and msg.goal_id == self.current.goal_id and msg.sequence == self.current.sequence + 1):
            # A same-route handoff preserves the acceleration history. Old solver
            # replies are invalidated; the command still passes every dispatch check.
            self.current = msg
            try:
                age = (self.get_clock().now().nanoseconds - stamp_ns(msg.pose.header.stamp)) / 1e9
                if not -.05 <= age <= 2. or self.count_publishers(CURRENT) != 1:
                    raise ValueError('expired current goal or conflicting global planner')
                pose = self.ready(time.monotonic())
                self.route_id = msg.goal_id if msg.follow_segment else None
                self.update_route_target(pose)
            except ValueError as exc:
                self.cancel(reason=str(exc))
                self.report_target(str(exc))
            return
        if self.current:
            self.cancel(reason='current goal replaced')
            self.report_target('current goal replaced')
        self.current = msg
        self.current_received = time.monotonic()
        age = (self.get_clock().now().nanoseconds - stamp_ns(msg.pose.header.stamp)) / 1e9
        if not -.05 <= age <= 2. or self.count_publishers(CURRENT) != 1:
            self.report_target('expired current goal or conflicting global planner')
        elif msg.follow_segment and (self.backend != 'mpc' or self.supervised_reverse_test):
            self.report_target('waypoint tracking requires the normal MPC backend')

    def track_target(self):
        if self.current is None:
            return
        if self.count_publishers(CURRENT) != 1:
            self.cancel(reason='global planner publisher lost or conflicting')
            self.report_target(self.session.reason)
            return
        if self.current_started:
            if self.session.goal is None:
                self.report_target(self.session.reason)
            return
        now = time.monotonic()
        try:
            if not self.ignore_lidar:
                self.selected_lidar = choose_collision_source(self.collision_inputs, now, self.nav.stamp,
                    check_publishers=self.collision_publishers, mode=self.collision_lidar)
            self.ready(now)
        except ValueError as exc:
            if now-self.current_received >= self.ready_timeout:
                self.report_target('navigation readiness timeout: ' + str(exc))
            return
        pose = deepcopy(self.guides[0] if self.guides else self.current.pose)
        pose.header.stamp = self.get_clock().now().to_msg()
        self.goal(pose)
        if self.session.goal is None:
            self.report_target(self.session.reason)
        else:
            self.current_started = True
            if self.current.follow_segment:
                self.route_id = self.current.goal_id

    def update_route_target(self, pose):
        target = self.guides[0] if self.guides else self.current.pose
        x, y, yaw = planar_pose(target)
        if math.hypot(x-pose[0], y-pose[1]) > 3.:
            raise ValueError('local planner goals must be within 3 m')
        self.session.begin((x, y), self.cloud_stamp)
        self.sequence.begin((x, y), yaw, concurrent_yaw=True)
        self.reset_mpc(reason='waiting for new waypoint solution')
        self.plan_mpc()

    def tick(self):
        # A bend guides MPC inside one dispatched leg. Only the endpoint can
        # complete that command or produce a reached result for its sequence.
        if self.current_started and self.guides and self.session.goal is not None:
            # If inputs are stale, super().tick() applies the usual wait/cancel.
            try:
                pose = self.ready(time.monotonic())
            except ValueError:
                pose = None
            if pose is not None and math.dist(pose[:2], self.session.goal) <= self.sequence.POSITION_TOLERANCE:
                while self.guides:
                    bend = planar_pose(self.guides[0])
                    if math.dist(pose[:2], bend[:2]) > self.sequence.POSITION_TOLERANCE:
                        break
                    self.guides.popleft()
                try:
                    self.update_route_target(pose)
                except ValueError as exc:
                    self.cancel(reason=str(exc))
        super().tick()

    def create_publisher(self, cls, topic, qos_profile, **kwargs):
        if cls is Twist and topic == '/cmd_vel':
            qos_profile = QoSProfile(depth=1, lifespan=Duration(seconds=.2))
        return super().create_publisher(cls, topic, qos_profile, **kwargs)

    def callback_failed(self, reason):
        super().callback_failed(reason)
        if self.current:
            self.report_target(reason)  # The global planner aborts the action with this text.

    def stop(self):
        if self.context.ok():
            self.cancel(reason='local planner shutting down')
            if self.current:
                self.report_target(self.session.reason)

    def create_subscription(self, cls, topic, callback, *args, **kwargs):
        if topic in ('/astribot_viz/goal_pose', '/astribot_viz/goal_cancel'):
            # Action admission is the sole goal/cancel path for this subclass.
            return None
        return super().create_subscription(cls, topic, callback, *args, **kwargs)


def main():
    run_node(BasicPlanner)


if __name__ == '__main__':
    main()
