"""Global planner action endpoints and acknowledged single-goal dispatch."""
from copy import deepcopy
from dataclasses import dataclass, field
import math
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.task import Future
from local_planner.msg import CurrentGoal, CurrentGoalResult
from local_planner_interfaces.action import FollowWaypointRoute, NavigateLocalGoal
from receipt_feedback import validate_navigation
from planner_process import positive_parameter
from waypoint_route import WaypointRoute, within_pose_tolerance

PREFIX = '/cocomatrix/local_planner'
ACTION_NAME = PREFIX + '/navigate'
ROUTE_ACTION_NAME = PREFIX + '/follow_waypoint_route'
CURRENT = PREFIX + '/current_goal'
RESULT = PREFIX + '/current_goal_result'


@dataclass
class _Goal:
    handle: object
    accepted_at: float
    route: WaypointRoute = None
    future: Future = field(default_factory=Future)
    command: CurrentGoal = None
    next_sequence: int = 0
    temporary_entry_goal: bool = False
    cancel_pending: bool = False

    @property
    def intermediate(self):
        return self.route is not None and (self.temporary_entry_goal or not self.route.final)

    @property
    def destination(self):
        request = self.handle.request
        return request.poses[request.target_index] if self.route else request.pose


def planar_pose(pose):
    p, q = pose.pose.position, pose.pose.orientation
    if (pose.header.frame_id != 'map' or not all(map(math.isfinite, (p.x,p.y,p.z,q.x,q.y,q.z,q.w)))
            or abs(p.z) > .001 or abs(q.x) > .001 or abs(q.y) > .001
            or abs(math.hypot(q.z, q.w) - 1.) > .001):
        raise ValueError('expected a finite planar map pose')
    return p.x, p.y, 2*math.atan2(q.z, q.w)


def tracking_pose(values, stamp):
    x, y, yaw = values
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.header.stamp = stamp
    message.pose.position.x, message.pose.position.y = x, y
    message.pose.orientation.z = math.sin(yaw/2)
    message.pose.orientation.w = math.cos(yaw/2)
    return message


class GoalActionServer:
    def __init__(self, node, allow_routes=True):
        self.node = node
        self.goal_position_tolerance = positive_parameter(node, 'goal_position_tolerance_m', .03)
        self.entry_step = positive_parameter(node, 'route_entry_step_m', 2.5, maximum=3.)
        self.handoff_position = positive_parameter(node, 'waypoint_handoff_position_m', .15)
        self.handoff_yaw = positive_parameter(node, 'waypoint_handoff_yaw_rad', math.radians(10), maximum=math.pi)
        if self.entry_step <= self.handoff_position:
            raise ValueError('route_entry_step_m must exceed waypoint_handoff_position_m to make progress')
        self.ready_timeout = positive_parameter(node, 'goal_ready_timeout_s', 5.)
        self.allow_routes = allow_routes
        self.active = None
        self.goals = {}
        self.closed = False
        callbacks = dict(execute_callback=self.execute_callback,
                         handle_accepted_callback=self.accept, cancel_callback=self.cancel)
        self.server = ActionServer(node, NavigateLocalGoal, ACTION_NAME,
                                   goal_callback=self.validate_goal, **callbacks)
        self.route_server = ActionServer(node, FollowWaypointRoute, ROUTE_ACTION_NAME,
                                         goal_callback=self.validate_route, **callbacks)
        self.sender = node.create_publisher(CurrentGoal, CURRENT, 10)
        self.results = node.create_subscription(CurrentGoalResult, RESULT, self.result, 10)
        self.route_path = node.create_publisher(Path, PREFIX + '/route_remaining', 1)
        self.route_target = node.create_publisher(Path, PREFIX + '/route_lookahead', 1)
        self.timer = node.create_timer(.05, self.tick)

    def validate_goal(self, request):
        try:
            planar_pose(request.pose)
        except ValueError:
            return GoalResponse.REJECT
        return GoalResponse.REJECT if self.closed else GoalResponse.ACCEPT

    def make_route(self, request):
        return WaypointRoute([planar_pose(p) for p in request.poses], request.target_index,
                             entry_step=self.entry_step,
                             goal_position_tolerance=self.goal_position_tolerance)

    def validate_route(self, request):
        if self.closed or not self.allow_routes:
            return GoalResponse.REJECT
        try:
            self.make_route(request)
        except ValueError:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def accept(self, handle):
        if self.active:
            state = 'canceled' if self.active.handle.is_cancel_requested else 'aborted'
            self.finish(self.active, state, 'superseded by a new action goal')
        route = self.make_route(handle.request) if hasattr(handle.request, 'poses') else None
        self.active = _Goal(handle, time.monotonic(), route)
        self.goals[id(handle)] = self.active
        handle.execute()

    async def execute_callback(self, handle):
        try:
            return await self.goals[id(handle)].future
        finally:
            self.goals.pop(id(handle), None)

    def stop_current(self, goal):
        if goal.command is not None:
            stop = deepcopy(goal.command)
            stop.cancel = True
            self.sender.publish(stop)
            goal.command = None

    def cancel(self, handle):
        goal = self.active
        if goal is None or goal.handle is not handle:
            return CancelResponse.REJECT
        goal.cancel_pending = True
        self.stop_current(goal)
        return CancelResponse.ACCEPT

    def finish(self, goal, state, message):
        if goal.future.done():
            return
        if self.node.context.ok():
            self.stop_current(goal)
            if goal.route:
                empty = Path()
                empty.header.frame_id = 'map'
                self.route_path.publish(empty)
                self.route_target.publish(empty)
            if state == 'succeeded':
                goal.handle.succeed()
            elif state == 'canceled':
                goal.handle.canceled()
            else:
                goal.handle.abort()
        action = FollowWaypointRoute if goal.route else NavigateLocalGoal
        goal.future.set_result(action.Result(success=state == 'succeeded', message=message))
        self.active = None

    def issue(self, goal, chassis_pose):
        stamp = self.node.get_clock().now().to_msg()
        route = goal.route
        if route:
            target, goal.temporary_entry_goal = route.command_target(chassis_pose)
            pose = tracking_pose(target, stamp)
            remaining = [tracking_pose(route.sample(s), stamp) for s in route.pending[route.index:]]
            self.route_path.publish(Path(header=pose.header, poses=remaining))
            self.route_target.publish(Path(header=pose.header, poses=[pose]))
        else:
            pose = deepcopy(goal.destination)
            pose.header.stamp = stamp
        goal.command = CurrentGoal(goal_id=bytes(goal.handle.goal_id.uuid).hex(),
            sequence=goal.next_sequence, pose=pose, follow_segment=bool(route and route.index > 0))
        goal.next_sequence += 1
        self.sender.publish(goal.command)
        self.node.get_logger().info(f'Published current goal sequence {goal.command.sequence} '
                                    f'for {goal.command.goal_id[:8]}')

    def local_connected(self):
        publishers = self.node.get_publishers_info_by_topic(RESULT)
        if len(publishers) != 1:
            return False
        owner = publishers[0]
        return any(sub.node_name == owner.node_name and sub.node_namespace == owner.node_namespace
                   for sub in self.node.get_subscriptions_info_by_topic(CURRENT))

    def result(self, reply):
        goal = self.active
        if not goal or not goal.command or goal.cancel_pending or goal.handle.is_cancel_requested:
            return
        if (reply.goal_id, reply.sequence) != (goal.command.goal_id, goal.command.sequence):
            return
        if self.node.count_publishers(RESULT) != 1:
            self.finish(goal, 'aborted', 'conflicting local planner result publishers')
            return
        if reply.reached and goal.intermediate:
            return
        goal.command = None
        self.finish(goal, 'succeeded' if reply.reached else 'aborted', reply.message)

    def tick(self):
        goal = self.active
        if goal is None or self.closed:
            return
        if goal.cancel_pending or goal.handle.is_cancel_requested:
            if goal.handle.is_cancel_requested:
                self.finish(goal, 'canceled', 'action cancellation requested')
            return
        now = time.monotonic()
        route = goal.route
        try:
            if not self.local_connected():
                raise ValueError('waiting for local planner goal interface')
            pose = validate_navigation(self.node.nav.fields(now))
            if route and not route.pending:
                route.start(pose)
            elif route:
                route.observe(pose)
        except ValueError as exc:
            if goal.command or (route and route.pending) or now-goal.accepted_at >= self.ready_timeout:
                self.finish(goal, 'aborted', str(exc))
            return
        if goal.command is None:
            self.issue(goal, pose)
        elif goal.intermediate and within_pose_tolerance(
                pose, planar_pose(goal.command.pose), self.handoff_position, self.handoff_yaw):
            if not goal.temporary_entry_goal:
                route.advance(pose)
            self.issue(goal, pose)
        action = FollowWaypointRoute if route else NavigateLocalGoal
        feedback = action.Feedback()
        if route and route.final_pose_control:
            feedback.state = 'aligning final waypoint pose'
        elif route and route.joining:
            feedback.state = 'approaching nearest recorded waypoint'
        else:
            feedback.state = (f'tracking waypoint {route.index+1}/{len(route.pending)}'
                              if route else 'tracking current goal')
        x, y, yaw = planar_pose(goal.destination)
        feedback.yaw_error = math.remainder(yaw-pose[2], math.tau)
        feedback.distance_remaining = route.remaining if route else math.hypot(x-pose[0], y-pose[1])
        if route:
            feedback.segment_index = route.segment_index
            feedback.direction = route.direction
            feedback.lookahead = goal.command.pose
        goal.handle.publish_feedback(feedback)

    def close(self):
        self.closed = True
        self.timer.cancel()
        if self.active:
            self.finish(self.active, 'aborted', 'global planner shutting down')
        self.route_server.destroy()
        self.server.destroy()
