#!/usr/bin/python3
"""Front-only (default), explicit rear/auto LiDAR + FAST-LIO MPC/library adapter."""
from collections import OrderedDict
from copy import deepcopy
import json
import math
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import JointState, LaserScan, PointCloud2, PointField
from std_msgs.msg import Empty, Header, String
from visualization_msgs.msg import Marker

from planner_process import positive_parameter
from local_planner_core import (CLOUD_MPC_CLEARANCE_M, DEFAULT_LIDAR_MAX_ELEVATION_DEG, FRAME, GoalSequence, PathSession, collision_free, follow,
                                front_mount, rear_cloud_mount, relative_goal, world_path, limit_goal_velocity, library_lookahead,
                                path_collision_free, projected_obstacle_cloud)
from collision_feedback import choose_collision_source
from receipt_feedback import ObstacleHistory, CollisionCloud, NavigationFeedback, validate_navigation, MAX_AGE_S
from planner_diagnostics import PlannerDiagnostics
from collision_recording import CollisionRecorder
from auto_base_enable import AutoBaseEnable
from speed_limits import NORMAL_SPEED, NORMAL_YAW_RATE, speed_limit
from pose_mpc import validate_pose_prediction, limit_goal_yaw_rate

PREFIX = '/astribot/local_planner'
FRONT = '/sdk/astribot_lidar/front_scan'
REAR = '/sdk/astribot_lidar/back_scan'
ODOM = '/fast_lio/chassis/odometry'
LIDAR_TOPICS = {'front': (FRONT,), 'rear': (REAR,)}
# Replan independently of sensor callback cadence. Sensor freshness is checked
# on every request and dispatch; a new solve never refreshes sensor receipt age.
MPC_PERIOD_S = .1
MPC_RESULT_TIMEOUT_S = .15
MPC_COMMAND_TIMEOUT_S = 1.0
ROUTE_SOLVER_FAILURES = {
    'pose MPC did not converge', 'pose MPC numerical failure',
    'pose MPC deadline exceeded', 'cloud pose MPC deadline exceeded',
}


class MpcWaiting(ValueError):
    """Transient loss of usable feedback/control: stop, retain goal, retry."""


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class LocalPlanner(Node):
    requires_owner_status = True
    def __init__(self, **kwargs):
        super().__init__('astribot_local_planner', **kwargs)
        self.dispatch = self.declare_parameter('dispatch', False).value
        self.ignore_lidar = self.declare_parameter('ignore_lidar', False).value
        self.mpc_prediction_steps = self.declare_parameter(
            'mpc_prediction_steps', 20, ParameterDescriptor(read_only=True)).value
        if not 1 <= self.mpc_prediction_steps <= 100:
            raise ValueError('mpc_prediction_steps must be an integer from 1 to 100')
        chassis_radius = self.declare_parameter(
            'chassis_clearance_m', CLOUD_MPC_CLEARANCE_M, ParameterDescriptor(read_only=True)).value
        obstacle_radius = self.declare_parameter(
            'lidar_obstacle_radius_m', 0., ParameterDescriptor(read_only=True)).value
        self.chassis_clearance_m = chassis_radius + obstacle_radius
        if not (chassis_radius > 0 and obstacle_radius >= 0 and self.chassis_clearance_m <= 4.):
            raise ValueError('invalid chassis/LiDAR radii: require positive chassis radius, nonnegative obstacle radius and sum <= 4 m')
        self.diagnostics = PlannerDiagnostics(lambda message: print(message, flush=True))
        self.collision_recorder = CollisionRecorder(self.declare_parameter('collision_recording_dir',
            '~/recordings/local_planner_collisions', ParameterDescriptor(read_only=True)).value, self.get_logger())
        try:
            self.collision_recorder.subscribe_gripper(self)
        except (ImportError, OSError, KeyError, TypeError, ValueError, OverflowError) as exc:
            self.get_logger().warning(f'Collision snapshots lack desktop gripper timing: {exc}')
        self.create_subscription(JointState, '/sdk/joint_states', self.collision_recorder.receive_joints,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.supervised_reverse_test = self.declare_parameter('supervised_reverse_test', False).value
        self.collision_checks_enabled = self.declare_parameter(
            'python_collision_checks_enabled', True).value
        self.collision_lidar = self.declare_parameter('collision_lidar', 'front').value
        if self.collision_lidar not in ('front', 'rear', 'auto', 'both'):
            raise ValueError('collision_lidar must be front, rear, auto or both')
        self.backend = self.declare_parameter('planner_backend', 'mpc').value
        self.two_way_drive = self.declare_parameter(
            'twoWayDrive', False, ParameterDescriptor(read_only=True)).value
        if self.backend not in ('mpc', 'library'):
            raise ValueError('planner_backend must be mpc or library')
        if self.ignore_lidar:
            if self.backend != 'mpc':
                raise ValueError('ignore_lidar requires the MPC backend')
            self.collision_checks_enabled = False
        if self.supervised_reverse_test:
            if self.backend != 'mpc':
                raise ValueError('supervised reverse test requires the MPC backend')
            self.collision_checks_enabled = False
        self.route_id = None
        self.mpc_epoch = 0
        self.mpc_request_stamp = 0
        self.last_translation = (0., 0.)
        self.last_yaw_rate = 0.
        self.last_command_time = time.monotonic()
        self.reset_mpc()
        self.mount = front_mount()
        self.nav = NavigationFeedback()
        front_neighbor_radius = self.declare_parameter(
            'front_lidar_neighbor_radius_m', 0., ParameterDescriptor(read_only=True)).value
        minimum = self.declare_parameter(
            'lidar_cluster_min_points', 2, ParameterDescriptor(read_only=True)).value
        display_radius = positive_parameter(self, 'nearby_display_radius_m', .50)
        elevation = self.declare_parameter('lidar_max_elevation_deg', DEFAULT_LIDAR_MAX_ELEVATION_DEG,
            ParameterDescriptor(read_only=True, dynamic_typing=True)).value
        self.nearby_scans = {}
        self_mask = None
        if self.declare_parameter('desktop_gripper_self_filter', False).value:
            tolerance = positive_parameter(self, 'gripper_surface_tolerance_m', .005, maximum=.01)
            try:
                from lidar_gripper_filter import GripperSelfFilter
                self_mask = GripperSelfFilter(self, tolerance).mask
            except (ImportError, OSError, ValueError, KeyError) as exc:
                self.get_logger().warning(f'Gripper self-filter unavailable, retaining returns: {exc}')
        self.collision_inputs = {
            side: CollisionCloud(side, mount, self.nav, neighbor_radius_m=front_neighbor_radius,
                                 cluster_min_points=minimum, nearby_display_radius_m=display_radius,
                                 max_elevation_deg=elevation, self_mask=self_mask)
            for side, mount in [('front', self.mount), ('rear', rear_cloud_mount())]}
        if self.collision_lidar == 'both':
            self.collision_inputs['both'] = ObstacleHistory(
                self.collision_inputs['front'], self.collision_inputs['rear'],
                positive_parameter(self, 'obstacle_history_s', 10.),
                positive_parameter(self, 'obstacle_history_cell_m', .03),
                positive_parameter(self, 'obstacle_confirm_s', 3.),
                positive_parameter(self, 'obstacle_confirm_max_gap_s', .5))
        self.selected_lidar = None
        self.session = PathSession(
            blocked_window=positive_parameter(self, 'blocked_window_s', 3.),
            blocked_position_change=positive_parameter(self, 'blocked_position_change_m', .20),
            blocked_yaw_change=positive_parameter(self, 'blocked_yaw_change_rad', .20, maximum=math.pi))
        self.sequence = GoalSequence()
        self.sequence.POSITION_TOLERANCE = positive_parameter(self, 'goal_position_tolerance_m', .03)
        self.sequence.YAW_TOLERANCE = positive_parameter(self, 'goal_yaw_tolerance_rad', math.radians(2), maximum=math.pi)
        if self.supervised_reverse_test:
            self.sequence.POSITION_TOLERANCE = .01
        self.snapshots = OrderedDict()
        self.cloud_stamp, self.cloud_received = 0, -math.inf
        self.points = np.empty((0, 2))
        self.obstacles_display_at = -math.inf
        self.owner_status, self.owner_received = {}, -math.inf
        self.owner_generation = None
        self.source_ids = None
        self.started = 0.
        self.output_topic = '/cmd_vel' if self.dispatch else PREFIX + '/cmd_vel_shadow'
        self.commands = self.create_publisher(Twist, self.output_topic, 1)
        self.auto_base_enable = None
        if self.dispatch:
            from std_srvs.srv import SetBool
            self.enable_client = self.create_client(SetBool, '/astribot/base/enable')
            self.auto_base_enable = AutoBaseEnable(
                lambda: self.enable_client.call_async(SetBool.Request(data=True)),
                self.get_logger().info, started=time.monotonic())
        self.scans = self.create_publisher(LaserScan, PREFIX + '/scan', 1)
        self.obstacles = self.create_publisher(PointCloud2, PREFIX + '/obstacles', 1)
        self.nearby_display = self.create_publisher(PointCloud2, PREFIX + '/nearby_returns_3d', 1)
        self.collision_hit_pub = self.create_publisher(Marker, PREFIX + '/collision_hit', 1)
        self.clearance_pub = self.create_publisher(String, PREFIX + '/footprint_clearance', 1)
        self.cloud_topics = {}
        self.goals = self.create_publisher(PointStamped, PREFIX + '/way_point', 1)
        self.cancels = self.create_publisher(Empty, PREFIX + '/cancel', 1)
        self.paths = self.create_publisher(Path, PREFIX + '/path_map', 1)
        self.status = self.create_publisher(String, PREFIX + '/status', 1)
        self.embedded_solver = None
        if self.backend == 'mpc':
            from local_planner.msg import MpcRequest, MpcResult
            self.mpc_request_type = MpcRequest
            if self.declare_parameter('embedded_mpc', False, ParameterDescriptor(read_only=True)).value:
                from embedded_mpc import EmbeddedMpc
                margin = self.declare_parameter('route_obstacle_margin_m', .30, ParameterDescriptor(read_only=True)).value
                weight = self.declare_parameter('route_obstacle_cost_weight', 4., ParameterDescriptor(read_only=True)).value
                self.embedded_solver = EmbeddedMpc(self, self.chassis_clearance_m, margin, weight,
                    self.mpc_prediction_steps, self.sequence.POSITION_TOLERANCE, self.sequence.YAW_TOLERANCE)
            else:
                self.mpc_requests_pub = self.create_publisher(MpcRequest, PREFIX + '/mpc_request', 1)
                self.create_subscription(MpcResult, PREFIX + '/mpc_result', self.mpc_result, 1)
        self.create_subscription(Odometry, ODOM, self.odometry, qos_profile_sensor_data)
        for side, (topic,) in LIDAR_TOPICS.items():
            if self.ignore_lidar or (self.collision_lidar not in ('auto', 'both') and side != self.collision_lidar):
                continue
            subscription = self.create_subscription(PointCloud2, topic,
                lambda msg, side=side: self.cloud(msg, side),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.cloud_topics[side] = subscription.topic_name
        self.create_subscription(PoseStamped, '/astribot_viz/goal_pose', self.goal, 1)
        self.create_subscription(Empty, '/astribot_viz/goal_cancel', self.goal_cancel, 1)
        if self.backend == 'library':
            self.create_subscription(Path, PREFIX + '/path', self.path, 1)
        self.create_subscription(String, '/astribot/base/status', self.owner, 1)
        self.create_timer(.05, self.tick)
        self.create_timer(.5, self.publish_footprint_clearance)
        if not self.ignore_lidar:
            self.create_timer(.5, self.publish_nearby_returns)
        if self.collision_lidar == 'both' and not self.ignore_lidar:
            self.create_timer(.5, self.publish_history_cloud)
        if self.backend == 'mpc':
            self.create_timer(MPC_PERIOD_S, self.plan_mpc)
        enable_mode = 'maintaining automatic base enable' if self.dispatch else 'shadow only'
        self.get_logger().info(f'Local planner backend={self.backend}, output={self.output_topic}; {enable_mode}')
        if not self.collision_checks_enabled:
            self.get_logger().warning('Python collision checks DISABLED: no obstacle avoidance')
        if self.ignore_lidar:
            self.get_logger().warning('MPC TEST: LiDAR ignored; replanning at 10 Hz, no obstacle avoidance')
        if self.supervised_reverse_test:
            self.get_logger().warning('SUPERVISED REVERSE TEST: obstacles ignored; '
                                      '10 cm goals only, 0.03 m/s, 15 s deadline')

    def destroy_node(self):
        self.collision_recorder.close()
        if self.embedded_solver is not None:
            self.embedded_solver.close()
        return super().destroy_node()

    def reset_mpc(self, *, reason='first result after goal/phase reset'):
        self.mpc_epoch += 1
        self.mpc_wait_started = time.monotonic()
        self.mpc_wait_reason = reason
        self.retrying_route_solve = False
        self.route_fallback_reason = None
        self.mpc_requests = OrderedDict()
        self.mpc_last_stamp = 0
        self.mpc_velocity = (0., 0.)
        self.mpc_yaw_rate = 0.
        self.mpc_pose_control = False
        self.mpc_reference_yaw = None
        self.mpc_received = -math.inf
        self.mpc_solve_ms = None
        self.mpc_path = np.empty((0, 2))
        self.mpc_cloud_stamp = None

    def odometry(self, msg):
        now = time.monotonic()
        previous_receipt = self.nav.received
        self.nav.receive(msg, now=now, wall_ns=self.get_clock().now().nanoseconds)
        if not self.nav.error:
            self.collision_recorder.odom = msg
        if 'both' in self.collision_inputs and (self.nav.error or now-previous_receipt > MAX_AGE_S):
            self.collision_inputs['both'].clear()

    def plan_mpc(self):
        if self.session.goal is None or self.sequence.phase != 'drive':
            return
        try:
            now = time.monotonic()
            pose = self.ready(now)
            if self.ignore_lidar:
                self.points = np.empty((0, 2))
            else:
                self.use_collision_sample()
            self.send_mpc_request(pose, now)
        except MpcWaiting as exc:
            self.wait_mpc(str(exc))
        except ValueError as exc:
            self.cancel(reason=str(exc))

    def wait_mpc(self, reason):
        # Invalidate pre-stop proposals once, without clearing the target or
        # changing its publisher/owner pins. Explicit cancel still clears all.
        if self.mpc_received != -math.inf or self.mpc_requests:
            self.reset_mpc(reason=reason)
        self.session.reason = 'waiting: ' + reason
        self.commands.publish(Twist())
        self.last_translation = (0., 0.)
        self.last_yaw_rate = 0.
        self.last_command_time = time.monotonic()

    def send_mpc_request(self, pose, now):
        clock = self.get_clock().now()
        stamp = max(clock.nanoseconds, self.mpc_request_stamp + 1)
        self.mpc_request_stamp = stamp
        request = self.mpc_request_type()
        request.header.stamp.sec, request.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        request.header.frame_id = FRAME
        request.sent_at = clock.to_msg()
        request.epoch = self.mpc_epoch
        request.follow_waypoint_route = getattr(self, 'route_id', None) is not None
        request.goal.x, request.goal.y = map(float, relative_goal(self.session.goal, pose))
        request.previous_velocity.x, request.previous_velocity.y = self.last_translation
        request.plan_yaw = getattr(self.sequence, 'concurrent_yaw', False)
        previous = self.last_translation
        if request.plan_yaw:
            error = self.sequence.target_yaw-pose[2]
            request.goal_yaw = math.atan2(math.sin(error), math.cos(error))
            request.previous_yaw_rate = self.last_yaw_rate
            previous = (*self.last_translation, self.last_yaw_rate)
        # The chassis can move between scan receipt and reprojection into this view.
        points = self.points
        if not np.isfinite(points).all():
            raise ValueError('invalid cloud obstacle point')
        in_range = np.einsum('ij,ij->i', points, points) <= 4.**2
        if not in_range.all():
            points = points[in_range]
        self.mpc_requests[stamp] = (pose, now, self.mpc_epoch, previous, points)
        embedded = getattr(self, 'embedded_solver', None)
        if embedded is not None:
            if not embedded.submit(request, points):
                self.mpc_requests.pop(stamp)
                return
        else:
            request.obstacles = [Point(x=float(x), y=float(y)) for x, y in points]
            self.mpc_requests_pub.publish(request)
        while len(self.mpc_requests) > 5:
            self.mpc_requests.popitem(last=False)

    def owner(self, msg):
        try:
            status = json.loads(msg.data)
            self.owner_status = status if isinstance(status, dict) else {}
        except ValueError:
            self.owner_status = {}
        self.owner_received = time.monotonic()

    def collision_publishers(self, side):
        for topic in LIDAR_TOPICS[side]:
            if len(self.get_publishers_info_by_topic(topic)) != 1:
                raise ValueError(f'expected exactly one publisher: {topic}')

    def sources(self):
        topics = [ODOM, self.output_topic]
        if not getattr(self, 'ignore_lidar', False):
            if self.selected_lidar is None:
                raise ValueError('collision LiDAR has not been selected')
            cloud_topics = (FRONT, REAR) if self.selected_lidar == 'both' else LIDAR_TOPICS[self.selected_lidar]
            topics = list(dict.fromkeys([*cloud_topics, *topics]))
        if self.backend == 'library':
            topics.append(PREFIX + '/path')
        elif getattr(self, 'embedded_solver', None) is None:
            topics.extend([PREFIX + '/mpc_request', PREFIX + '/mpc_result'])
        if self.dispatch and getattr(self, 'requires_owner_status', True):
            topics.append('/astribot/base/status')
        identities = []
        for topic in topics:
            endpoints = self.get_publishers_info_by_topic(topic)
            if len(endpoints) != 1:
                raise ValueError(f'expected exactly one publisher: {topic}')
            identities.append(bytes(endpoints[0].endpoint_gid))
        return tuple(identities)

    def ready(self, now):
        # Only receipt-age gaps are recoverable. Invalid geometry, replayed or
        # regressing timestamps, publisher changes and owner faults still cancel.
        if (self.backend == 'mpc' and not getattr(self, 'supervised_reverse_test', False)
                and self.nav.pose is not None and not self.nav.error
                and not self.nav.clock_fault and not self.nav.reference_error
                and now - self.nav.received > MAX_AGE_S):
            raise MpcWaiting('fresh FAST-LIO odometry')
        pose = validate_navigation(self.nav.fields(now))
        if not getattr(self, 'ignore_lidar', False):
            if self.selected_lidar is None:
                raise ValueError('collision LiDAR has not been selected')
            for side in (('front', 'rear') if self.selected_lidar == 'both' else (self.selected_lidar,)):
                sample = self.collision_inputs[side]
                problem = sample.problem(now, self.nav.stamp)
                if problem:
                    if (self.backend == 'mpc' and not getattr(self, 'supervised_reverse_test', False)
                            and not sample.error and not sample.fault and now - sample.received > MAX_AGE_S):
                        raise MpcWaiting('fresh ' + side + ' cloud')
                    raise ValueError(problem)
            if self.selected_lidar == 'both':
                problem = self.collision_inputs['both'].problem(now, self.nav.stamp)
                if problem:
                    raise ValueError(problem)
        identities = self.sources()
        if self.source_ids is not None and self.source_ids != identities:
            raise ValueError('publisher identity changed during goal')
        if self.dispatch and getattr(self, 'requires_owner_status', True):
            s = self.owner_status
            age = s.get('feedback_age_ms')
            if (not 0 <= now - self.owner_received <= .5 or s.get('armed') is not True
                    or s.get('mode') != 'MODEL' or s.get('hardware_writes') is not True
                    or s.get('feedback_source') != 'hardware' or s.get('stop_pending') is not False
                    or s.get('selected_source') != 'auto' or s.get('selected_topic') != '/cmd_vel'
                    or type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= 50
                    or type(s.get('generation')) is not int):
                raise ValueError('automatic base owner must be armed with fresh hardware feedback')
            if self.owner_generation is not None and self.owner_generation != s['generation']:
                raise ValueError('base owner generation changed')
        return pose

    @staticmethod
    def validate_reverse_test_goal(local, yaw_error):
        yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))
        if (not np.isfinite(local).all() or not math.isfinite(yaw_error)
                or not -.105 <= local[0] < 0. or np.linalg.norm(local) > .105
                or abs(local[1]) > .005 or abs(yaw_error) > .01):
            raise ValueError('reverse test requires <=10 cm behind, <=5 mm lateral, unchanged yaw')

    def goal(self, msg):
        # Replacement is an explicit new request; discard previous paths immediately.
        self.cancel(reason='new goal requested')
        try:
            p, q = msg.pose.position, msg.pose.orientation
            values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
            age = (self.get_clock().now().nanoseconds - stamp_ns(msg.header.stamp)) / 1e9
            if (msg.header.frame_id != 'map' or not all(math.isfinite(v) for v in values)
                    or abs(p.z) > .001 or abs(q.x) > .001 or abs(q.y) > .001
                    or abs(math.hypot(q.z, q.w) - 1.) > .001 or not -.05 <= age <= 2.):
                raise ValueError('expected a fresh finite planar RViz goal in map')
            now = time.monotonic()
            validate_navigation(self.nav.fields(now))
            if getattr(self, 'ignore_lidar', False):
                self.points = np.empty((0, 2))
            else:
                self.selected_lidar = choose_collision_source(
                    self.collision_inputs, now, self.nav.stamp, check_publishers=self.collision_publishers,
                    mode=self.collision_lidar)
                self.use_collision_sample()
            pose = self.ready(now)
            local = relative_goal((p.x, p.y), pose)
            if np.linalg.norm(local) > 3.:
                raise ValueError('local planner goals must be within 3 m')
            target_yaw = 2 * math.atan2(q.z, q.w)
            if getattr(self, 'supervised_reverse_test', False):
                self.validate_reverse_test_goal(local, target_yaw - pose[2])
                self.reverse_start_pose = tuple(pose)
                self.reverse_deadline = now + 15.
            self.source_ids = self.sources()
            self.owner_generation = (self.owner_status.get('generation')
                                     if self.dispatch and getattr(self, 'requires_owner_status', True) else None)
            self.session.begin((p.x, p.y), self.cloud_stamp)
            if hasattr(self, 'collision_recorder'):
                self.collision_recorder.active = False
            self.sequence.begin((p.x, p.y), target_yaw,
                reverse=getattr(self, 'supervised_reverse_test', False),
                face_goal=self.backend != 'mpc',
                concurrent_yaw=(self.backend == 'mpc' or self.two_way_drive)
                and not getattr(self, 'supervised_reverse_test', False))
            self.started = now
            self.get_logger().info(f'Goal accepted: map_xy=({p.x:.3f},{p.y:.3f}) m '
                                   f'yaw={target_yaw:.3f} rad local_xy=({local[0]:.3f},{local[1]:.3f}) m; '
                                   f'reverse_test={getattr(self, "supervised_reverse_test", False)}; '
                                   f'collision_lidar={self.selected_lidar}; '
                                   f'position tolerance {self.sequence.POSITION_TOLERANCE} m')
        except ValueError as exc:
            self.cancel(reason=str(exc))
            self.get_logger().warning(str(exc))

    def goal_cancel(self, message):
        # ROS Humble callbacks do not carry a publisher GID. Record current
        # graph candidates, not an unverified claim that an operator clicked.
        try:
            publishers = [f'{ep.node_namespace.rstrip("/")}/{ep.node_name} gid={bytes(ep.endpoint_gid).hex()}'
                          for ep in self.get_publishers_info_by_topic('/astribot_viz/goal_cancel')]
        except (AttributeError, TypeError, ValueError, RuntimeError):
            publishers = []
        self.cancel(message, reason=f'cancel topic received; publishers={publishers or "unknown"}')

    def callback_failed(self, reason):
        """A callback failed: stop the base and clear the goal; the node keeps serving."""
        self.cancel(reason=reason)

    def cancel(self, _msg=None, *, reason='cancel requested'):
        self.route_id = None
        was_active = self.session.goal is not None
        self.reset_mpc()
        self.sequence.cancel()
        self.session.cancel(reason)
        self.snapshots.clear()
        self.source_ids, self.owner_generation = None, None
        self.selected_lidar = None
        self.commands.publish(Twist())
        self.last_translation = (0., 0.)
        self.last_yaw_rate = 0.
        self.last_command_time = time.monotonic()
        self.cancels.publish(Empty())
        empty = Path()
        empty.header.frame_id = 'map'
        self.paths.publish(empty)
        if was_active and hasattr(self, 'diagnostics'):
            self.get_logger().info(f'STOP: {reason}; goal cleared, zero command published')

    def use_collision_sample(self):
        sample = self.collision_inputs[self.selected_lidar]
        if isinstance(sample, ObstacleHistory):
            now = time.monotonic()
            sample.update_view(now, self.nav.fields(now)['position_navigation'])
        # Python-only debugging switch. All proposal and dispatch collision checks
        # consume this view; keep the original observation and timing validation.
        self.points = sample.points if self.collision_checks_enabled else np.empty((0, 2))
        self.cloud_stamp, self.cloud_received = sample.stamp, sample.received

    def publish_footprint_clearance(self):
        source = self.selected_lidar or self.collision_lidar
        if source == 'auto':
            source = 'front'
        sides = ('front', 'rear') if source == 'both' else (source,)
        counts = {s:self.count_publishers(self.cloud_topics[s]) if s in self.cloud_topics else 0 for s in sides}
        count = next((n for n in counts.values() if n != 1), 1)
        now = time.monotonic()
        sample = self.collision_inputs[source]
        if isinstance(sample, ObstacleHistory):
            sample.update_view(now, self.nav.fields(now)['position_navigation'])
        report = sample.footprint_clearance(now, publishers=count, clearance=self.chassis_clearance_m)
        if source == 'both':
            report['sensor_stamps_ns'] = {s:str(self.collision_inputs[s].stamp) for s in sides}
            report['publisher_counts'] = counts
        self.clearance_pub.publish(String(data=json.dumps(report, allow_nan=False)))
        if self.session.goal is None:
            xy = report['nearest_xy_m'] if report['state'] == 'inside_clearance' else None
            pose = self.nav.pose if time.monotonic() - self.nav.received <= MAX_AGE_S and not self.nav.error else None
            self.publish_collision_hit(xy, pose)
            if xy is not None:
                self.collision_recorder.record(self, 'idle footprint inside clearance', pose, sample.points,
                                               self.session.path, hit=report)
            elif report['state'] == 'clear':
                self.collision_recorder.active = False

    def publish_collision_hit(self, xy, pose):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'local_planner_collision'
        marker.type = Marker.CUBE
        if xy is None or pose is None:
            marker.action = Marker.DELETE
        else:
            marker.pose.position.x, marker.pose.position.y = map(float, world_path(xy, pose))
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = marker.scale.z = .05
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .08, .58, 1.
            marker.lifetime.nanosec = 750_000_000
        self.collision_hit_pub.publish(marker)

    def publish_history_cloud(self):
        now = time.monotonic()
        history = self.collision_inputs['both']
        history.update_view(now, self.nav.fields(now)['position_navigation'])
        stride = max(1, math.ceil(len(history.map_points)/5000))
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        display = projected_obstacle_cloud(history.map_points[::stride], header)
        display.header.frame_id = 'map'
        self.obstacles.publish(display)

    def publish_nearby_returns(self):
        now = time.monotonic()
        scans = [points for received, points in self.nearby_scans.values()
                 if 0 <= now - received <= MAX_AGE_S]
        points = np.concatenate(scans) if scans else np.empty((0, 4), dtype='<f4')
        fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
        self.nearby_display.publish(PointCloud2(
            header=Header(frame_id='map', stamp=self.get_clock().now().to_msg()), fields=fields,
            height=1, width=len(points), point_step=16, row_step=16*len(points),
            is_bigendian=False, is_dense=True, data=points.tobytes()))

    def cloud(self, msg, side='front'):
        if getattr(self, 'ignore_lidar', False):
            return
        now = time.monotonic()
        sample = self.collision_inputs[side]
        merged = 'both' in self.collision_inputs
        accepted = sample.receive(msg, now=now, fusion=True) if merged else sample.receive(msg, now=now)
        if accepted is False:
            return  # Same or older acquisition, no new fused revision.
        if accepted and hasattr(self, 'collision_recorder'):
            sample.scan_context.update(self.collision_recorder.scan_feedback(now),
                                       pose=self.nav.fields(now)['position_navigation'])
        if sample.nearby_display_radius_m:
            pose = self.nav.fields(now)['position_navigation']
            if accepted and pose is not None:
                points = sample.nearby_xyzrgb.copy()
                points[:, :2] = world_path(points[:, :2], pose)
                self.nearby_scans[side] = (now, points)
            else:
                self.nearby_scans.pop(side, None)
        if merged:
            history = self.collision_inputs['both']
            if accepted:
                history.observe(sample, now, self.nav.fields(now)['position_navigation'])
            side = 'both'
            sample = history
            sample.received = min(sample.front.received, sample.rear.received)
            sample.stamp = max(sample.stamp + 1, self.get_clock().now().nanoseconds)
        if side in ('front', 'both') or self.selected_lidar == side:
            self.publish_footprint_clearance()
        # Display every retained XY return, including before the first goal.
        # A debug cloud never changes goal admission or obstacle freshness.
        if (hasattr(self, 'obstacles') and side != 'both' and not sample.problem(now, self.nav.stamp)
                and self.nav.pose is not None and now-self.obstacles_display_at >= .5):
            if self.selected_lidar == side or (self.selected_lidar is None and
                    side == ('front' if self.collision_lidar == 'auto' else self.collision_lidar)):
                # Visualization only: cap to 5k points at 2 Hz. Control and path
                # checks retain the entire cloud. Map coordinates avoid retiming
                # the source stamp to satisfy desktop display TF clocks.
                stride = max(1, math.ceil(len(sample.points)/5000))
                points = world_path(sample.points[::stride], self.nav.pose)
                display = projected_obstacle_cloud(points, msg.header)
                display.header.frame_id = 'map'
                self.obstacles.publish(display)
                self.obstacles_display_at = now
        # Continue only for the source selected at goal admission.
        if self.selected_lidar != side:
            return
        try:
            problem = sample.problem(now, self.nav.stamp)
            if problem:
                raise ValueError(problem)
            self.use_collision_sample()
            points, stamp = self.points, self.cloud_stamp
            if self.session.goal is None or self.sequence.phase != 'drive':
                return
            pose = self.ready(now)
            if self.backend == 'mpc':
                return
            self.snapshots[stamp] = (pose, now)
            while len(self.snapshots) > 5:
                self.snapshots.popitem(last=False)
            goal = PointStamped()
            goal.header = deepcopy(msg.header)
            if side == 'both':
                goal.header.stamp.sec, goal.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            goal.header.frame_id = FRAME
            local = relative_goal(self.session.goal, pose)
            goal.point.x, goal.point.y = map(float, local)
            # Both messages carry the same source stamp; planner only uses matched pairs.
            self.goals.publish(goal)
            scan = LaserScan()
            scan.header = deepcopy(goal.header)
            scan.angle_min, scan.angle_increment = -math.pi, math.pi / 720
            scan.angle_max = scan.angle_min + 1439 * scan.angle_increment
            scan.range_min, scan.range_max = .01, 4.
            ranges = np.full(1440, np.inf, dtype=np.float32)
            if len(points):
                indices = np.floor((np.arctan2(points[:, 1], points[:, 0]) + math.pi)
                                   / scan.angle_increment).astype(int) % 1440
                np.minimum.at(ranges, indices, np.linalg.norm(points, axis=1))
            scan.ranges = ranges.tolist()
            self.scans.publish(scan)
        except MpcWaiting as exc:
            if self.session.goal is not None:
                self.wait_mpc(str(exc))
        except (ValueError, TypeError) as exc:
            if self.session.goal is not None:
                self.cancel(reason=str(exc))

    def path(self, msg):
        if self.backend != 'library':
            return
        stamp = stamp_ns(msg.header.stamp)
        snapshot = self.snapshots.pop(stamp, None)
        if (snapshot is None or msg.header.frame_id != FRAME or self.session.goal is None
                or self.sequence.phase != 'drive'):
            return
        pose, received = snapshot
        if time.monotonic() - received > .25:
            self.cancel(reason='planner result expired')
            return
        local = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses]).reshape(-1, 2)
        if not np.isfinite(local).all() or len(local) > 2000 or np.any(np.linalg.norm(local, axis=1) > 4.):
            self.cancel(reason='invalid planner path')
            return
        mapped = world_path(local, pose)
        if self.session.accept(stamp, mapped, received):
            display = deepcopy(msg)
            display.header.frame_id = 'map'
            for item, xy in zip(display.poses, mapped):
                item.header = deepcopy(display.header)
                item.pose.position.x, item.pose.position.y = map(float, xy)
                item.pose.orientation.w = 1.
            self.paths.publish(display)

    def mpc_result(self, result):
        now = time.monotonic()
        stamp = stamp_ns(result.header.stamp)
        snapshot = self.mpc_requests.pop(stamp, None)
        elapsed = f'{1000. * (now - snapshot[1]):.2f}' if snapshot is not None else 'unknown'
        print(f'MPC timing request_id={stamp} round_trip_ms={elapsed} reported_solve_ms={result.solve_ms:.2f} '
              f'success={result.success} error={result.error!r}', flush=True)
        if (snapshot is None or self.session.goal is None or self.sequence.phase != 'drive'
                or result.epoch != self.mpc_epoch or stamp <= self.mpc_last_stamp):
            return
        pose, received, epoch, previous_velocity = snapshot[:4]
        pose_control = len(previous_velocity) == 3
        steps = self.mpc_prediction_steps if pose_control else 20
        try:
            current_pose = self.ready(now)
            if epoch != result.epoch or not 0 <= now - received <= MPC_RESULT_TIMEOUT_S:
                # A late reply is not a new command and must not cancel a goal
                # or invalidate a newer accepted solution.
                return
            if not result.success:
                if getattr(self, 'route_id', None) is not None:
                    if (pose_control and self.collision_checks_enabled and not self.ignore_lidar
                            and result.error in ROUTE_SOLVER_FAILURES):
                        self.route_fallback_reason = result.error
                        self.mpc_last_stamp = stamp
                        self.mpc_received = received
                        self.mpc_solve_ms = result.solve_ms
                        self.mpc_velocity = (0., 0.)
                        self.mpc_yaw_rate = 0.
                        self.mpc_pose_control = False
                        display = Path()
                        display.header = deepcopy(result.header)
                        display.header.frame_id = 'map'
                        for x, y in (current_pose[:2], self.session.goal):
                            item = PoseStamped(header=display.header)
                            item.pose.position.x, item.pose.position.y = float(x), float(y)
                            item.pose.orientation.w = 1.
                            display.poses.append(item)
                        self.paths.publish(display)
                        return
                    if result.error == 'pose MPC numerical failure' and not self.retrying_route_solve:
                        reason = 'route MPC numerical failure; retrying once from zero'
                        self.reset_mpc(reason=reason)
                        self.wait_mpc(reason)
                        self.retrying_route_solve = True
                        return
                    raise ValueError('route MPC failed: ' + result.error)
                raise MpcWaiting('C++ MPC retry: ' + result.error)
            v, w = result.command.linear, result.command.angular
            velocity = (v.x, v.y)
            values = [v.x, v.y, v.z, w.x, w.y, w.z, result.solve_ms]
            local = np.array([[p.pose.position.x, p.pose.position.y] for p in result.path.poses]).reshape(-1, 2)
            if (result.header.frame_id != FRAME or result.path.header != result.header
                    or not all(math.isfinite(x) for x in values)
                    or any(x != 0. for x in (v.z, w.x, w.y))
                    or (not pose_control and w.z != 0.) or abs(w.z) > NORMAL_YAW_RATE + 1e-6
                    or abs(v.x) + abs(v.y) > NORMAL_SPEED + 1e-6 or not 0 <= result.solve_ms <= 40.
                    or len(local) != (1 if result.blocked else steps + 1) or not np.isfinite(local).all()
                    or np.any(np.linalg.norm(local, axis=1) > NORMAL_SPEED * .1 * steps + .001)
                    or np.linalg.norm(local[0]) > 1e-6
                    or (result.blocked and (velocity != (0., 0.) or w.z != 0.))):
                raise ValueError('invalid C++ MPC result')
            for item in result.path.poses:
                p, q = item.pose.position, item.pose.orientation
                if (item.header != result.header or p.z != 0.
                        or (not pose_control and (q.x, q.y, q.z, q.w) != (0., 0., 0., 1.))):
                    raise ValueError('invalid C++ MPC prediction pose')
            if result.blocked:
                q = result.path.poses[0].pose.orientation
                if (q.x, q.y, q.z, q.w) != (0., 0., 0., 1.):
                    raise ValueError('invalid blocked pose MPC orientation')
                path_yaw = [0.]
            elif pose_control:
                path_yaw = validate_pose_prediction(result.path, result.command, previous_velocity, steps)
            elif not result.blocked:
                controls = np.diff(local, axis=0) / .1
                if (np.max(np.abs(controls[0] - velocity)) > 1e-6
                        or np.any(np.sum(np.abs(controls), axis=1) > NORMAL_SPEED + 1e-6)
                        or np.max(np.abs(np.diff(np.vstack([previous_velocity, controls]), axis=0))) > .014001):
                    raise ValueError('C++ MPC command and prediction disagree')
            self.mpc_velocity = velocity
            self.route_fallback_reason = None
            self.mpc_yaw_rate = w.z
            self.mpc_pose_control = pose_control
            self.mpc_reference_yaw = pose[2]
            self.mpc_received = received  # Age starts at request, never refreshed by late replies.
            self.mpc_solve_ms = result.solve_ms
            self.retrying_route_solve = False
            self.mpc_last_stamp = stamp
            self.mpc_path = world_path(local, pose)
            self.mpc_cloud_stamp = None  # Revalidate against latest cloud before dispatch.
            self.session.reason = ('blocked: ' + (result.error or 'MPC clearance')
                                   if result.blocked else 'C++ MPC tracking')
            if result.blocked and hasattr(self, 'collision_recorder'):
                self.collision_recorder.record(self, self.session.reason, pose, snapshot[4], self.mpc_path,
                                               request_stamp=stamp)
            display = deepcopy(result.path)
            display.header.frame_id = 'map'
            for index, (item, xy) in enumerate(zip(display.poses, self.mpc_path)):
                item.header = deepcopy(display.header)
                item.pose.position.x, item.pose.position.y = map(float, xy)
                if pose_control:
                    yaw = pose[2] + path_yaw[index]
                    item.pose.orientation.z, item.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            self.paths.publish(display)
        except MpcWaiting as exc:
            self.wait_mpc(str(exc))
        except ValueError as exc:
            self.cancel(reason=str(exc))

    def mpc_drive(self, pose, now):
        if self.mpc_received == -math.inf:
            if getattr(self, 'route_id', None) is not None and now-self.mpc_wait_started > MPC_COMMAND_TIMEOUT_S:
                raise ValueError('route MPC result timeout')
            self.session.reason = 'waiting: C++ MPC result; ' + self.mpc_wait_reason
            return (0., 0.)
        if not 0 <= now - self.mpc_received <= MPC_COMMAND_TIMEOUT_S:
            raise MpcWaiting('C++ MPC command expired; replanning')
        if getattr(self, 'route_fallback_reason', None):
            target = relative_goal(self.session.goal, pose)
            if not path_collision_free([(0., 0.), target], self.points, clearance=self.chassis_clearance_m,
                                       hits=self.collision_hits):
                self.session.reason = 'blocked: straight line to route waypoint crosses clearance'
                return (0., 0.)
            self.session.reason = 'straight line to route waypoint: ' + self.route_fallback_reason
            # Body translation only; the normal terminal phase aligns waypoint yaw.
            # Limit the step near the waypoint as well as the L1 speed in each band.
            scale = min(1., speed_limit(math.hypot(*target)) / max(1e-12, np.abs(target).sum()))
            return tuple(target * scale)
        if self.mpc_cloud_stamp != self.cloud_stamp:
            # The timer runs faster than optimization. New returns must invalidate
            # an unsafe cached prediction immediately, including the current footprint.
            local = np.vstack([np.zeros((1, 2)),
                               [relative_goal(xy, pose) for xy in self.mpc_path]])
            if not path_collision_free(local, self.points, clearance=self.chassis_clearance_m,
                                       hits=getattr(self, 'collision_hits', None)):
                self.reset_mpc(reason='new cloud invalidated MPC prediction')
                self.session.reason = 'blocked: new cloud invalidated MPC prediction'
                return (0., 0.)
            self.mpc_cloud_stamp = self.cloud_stamp
        if getattr(self.sequence, 'concurrent_yaw', False):
            # The XY solution is fixed in the request's chassis frame. Keep its
            # world direction while the chassis turns between solver replies.
            angle = self.mpc_reference_yaw-pose[2]
            c, s = math.cos(angle), math.sin(angle)
            vx, vy = self.mpc_velocity
            rotated = (c*vx-s*vy, s*vx+c*vy)
            scale = min(1., NORMAL_SPEED/max(sum(map(abs, rotated)), 1e-12))
            return tuple(v*scale for v in rotated)
        return self.mpc_velocity

    def bounded_mpc_command(self, vx, vy, now):
        # Enforce physical time at dispatch, independent of cloud/reply rate.
        # Stops bypass this limiter and remain immediate.
        if vx == 0. and vy == 0.:
            return (0., 0.)
        step = .14 * max(0., min(.1, now - self.last_command_time))
        previous = np.asarray(self.last_translation)
        # Interpolate both axes together. Independent clipping can turn a clear
        # diagonal proposal toward an obstacle during acceleration.
        delta = np.array([vx, vy]) - previous
        limited = previous + delta * min(1., step / max(np.max(np.abs(delta)), 1e-12))
        if getattr(self, 'supervised_reverse_test', False):
            speed = np.abs(limited).sum()
            if speed > .03:
                limited *= .03 / speed
        return tuple(map(float, limited))

    def tick(self):
        now = time.monotonic()
        self.collision_hits = []
        checking_goal = self.session.goal is not None
        hit_xy = None
        hit_detail = None
        candidate = None
        recorder = getattr(self, 'collision_recorder', None)
        if recorder is not None:
            path_at_check = self.mpc_path if self.backend == 'mpc' else self.session.path
        vx, vy, wz = 0., 0., 0.
        if self.session.goal is not None:
            try:
                pose = self.ready(now)
                if self.selected_lidar == 'both' and isinstance(self.collision_inputs.get('both'), ObstacleHistory):
                    self.use_collision_sample()
                if getattr(self, 'supervised_reverse_test', False):
                    displacement = relative_goal(pose[:2], self.reverse_start_pose)
                    yaw_change = math.atan2(math.sin(pose[2] - self.reverse_start_pose[2]),
                                            math.cos(pose[2] - self.reverse_start_pose[2]))
                    if (now > self.reverse_deadline or not -.12 <= displacement[0] <= .01
                            or abs(displacement[1]) > .02 or abs(yaw_change) > .1):
                        raise ValueError('reverse test time/displacement/heading bound reached')
                previous_phase = self.sequence.phase
                phase, wz, arrived = self.sequence.update(pose)
                if (self.sequence.concurrent_yaw and not arrived
                        and math.dist(pose[:2], self.session.goal) <= self.sequence.POSITION_TOLERANCE):
                    self.sequence.phase = phase = 'rotate_to_yaw'
                if arrived and self.sequence.concurrent_yaw and len(self.points):
                    destination = relative_goal(self.session.goal, pose)
                    if not path_collision_free([np.zeros(2), destination], self.points,
                                               clearance=self.chassis_clearance_m):
                        self.sequence.phase = phase = 'drive'
                        arrived = False
                if phase != previous_phase:
                    self.reset_mpc()
                    # A path produced before/during a turn is anchored to an obsolete pose.
                    self.snapshots.clear()
                    self.session.begin(self.session.goal, self.cloud_stamp)
                    self.started = now
                    self.cancels.publish(Empty())
                    empty = Path()
                    empty.header.frame_id = 'map'
                    self.paths.publish(empty)
                if arrived:
                    self.cancel(reason=f'goal pose reached within {self.sequence.POSITION_TOLERANCE} m '
                                       f'and {self.sequence.YAW_TOLERANCE} rad')
                elif phase == 'drive':
                    if self.backend == 'mpc':
                        vx, vy = self.mpc_drive(pose, now)
                        if getattr(self, 'route_id', None) is not None:
                            target = relative_goal(self.session.goal, pose)
                            length = math.hypot(*target)
                            if length > 1e-9:
                                direction = target / length
                                speed = max(0., vx*direction[0] + vy*direction[1])
                                vx, vy = speed * direction
                            else:
                                vx, vy = 0., 0.
                        vx, vy = self.bounded_mpc_command(vx, vy, now)
                        if getattr(self.sequence, 'concurrent_yaw', False):
                            # No proportional-yaw fallback: all three commands
                            # must originate from the same accepted MPC result.
                            wz = self.mpc_yaw_rate if getattr(self, 'mpc_pose_control', False) else 0.
                            # A blocked/waiting/reset solution must stop all axes
                            # immediately, including a previously rotating base.
                            if wz != 0.:
                                step = .2 * max(0., min(.1, now-self.last_command_time))
                                previous = getattr(self, 'last_yaw_rate', 0.)
                                wz = max(previous-step, min(previous+step, wz))
                            wz = limit_goal_yaw_rate(wz, pose, self.session.goal, self.sequence.target_yaw,
                                                     self.sequence.YAW_TOLERANCE)
                        # Apply the current band after acceleration limiting, including cached commands.
                        vx, vy = limit_goal_velocity((vx, vy), pose, self.session.goal,
                                                     self.sequence.POSITION_TOLERANCE)
                        # Limiting can change the prediction's direction during a
                        # reversal. Check the actual command through owner expiry.
                        if not collision_free(vx, wz, self.points, vy=vy, clearance=self.chassis_clearance_m,
                                              horizon=.2, hits=self.collision_hits):
                            candidate = (vx, vy, wz)
                            vx, vy, wz = 0., 0., 0.
                            # While waiting, preserve the current epoch/request and
                            # its deadline. Repeated checks must not starve replies.
                            if self.mpc_received != -math.inf:
                                self.reset_mpc(reason='dispatched MPC clearance')
                            self.session.reason = 'blocked: dispatched MPC clearance'
                    elif not self.session.valid(now):
                        wz = 0.
                        if now - self.started > .5:
                            raise ValueError('local path stale/missing')
                    elif self.sequence.concurrent_yaw:
                        # The lattice selects XY in the map. Express its lookahead
                        # in the current chassis frame while independently tracking goal yaw.
                        if len(self.session.path) < 2:
                            wz = 0.
                        else:
                            local = library_lookahead(pose, self.session.path)
                            speed = speed_limit(math.dist(pose[:2], self.session.goal))
                            length = math.hypot(*local)
                            if length > 1e-12:
                                # Leave roundoff room for the owner's strict Euclidean speed gate.
                                cap = math.nextafter(speed, 0.)
                                vx, vy = self.bounded_mpc_command(*(local / length * cap), now)
                                # Enforce the near-goal cap even on the first tick inside it.
                                norm = math.hypot(vx, vy)
                                if norm > cap:
                                    vx, vy = vx / norm * cap, vy / norm * cap
                    else:
                        vx, wz, _ = follow(self.session.goal, pose, self.session.path, self.sequence.POSITION_TOLERANCE)
                else:
                    self.session.reason = phase
                # The same collision gate covers both in-place rotations and path following.
                if self.session.goal is not None and not collision_free(
                        vx, wz, self.points, vy=vy, clearance=self.chassis_clearance_m, hits=self.collision_hits):
                    if candidate is None:
                        candidate = (vx, vy, wz)
                    vx, vy, wz = 0., 0., 0.
                    if self.mpc_received != -math.inf:
                        self.reset_mpc(reason=f'{self.selected_lidar} collision envelope')
                    self.session.reason = f'blocked: {self.selected_lidar} collision envelope'
                if self.collision_hits:
                    index, distance, limit = self.collision_hits[-1]
                    xy = self.points[index]
                    source = self.selected_lidar
                    if source == 'both':
                        history = self.collision_inputs.get('both')
                        source = (history.hit_source(index) if isinstance(history, ObstacleHistory)
                                  else ('front' if index < len(self.collision_inputs['front'].points) else 'rear'))
                    region = ('current footprint' if math.hypot(*xy) <= self.chassis_clearance_m
                              else 'predicted sweep')
                    hit_detail = (f'{source} LiDAR, {region}, chassis xy=({xy[0]:+.3f}, {xy[1]:+.3f}) m, '
                                  f'distance to checked path {distance:.3f} m <= {limit:.3f} m')
                    hit_xy = xy
                if recorder is not None:
                    if hit_xy is not None or self.session.reason.startswith('blocked:'):
                        hit = (dict(source=source, chassis_xy=hit_xy, point_index=int(index),
                                    distance_m=distance, limit_m=limit) if hit_xy is not None else None)
                        recorder.record(self, self.session.reason, pose, self.points, path_at_check,
                                        hit=hit, candidate=candidate)
                    elif not self.session.reason.startswith('waiting'):
                        recorder.active = False
                if self.session.goal is not None and self.session.stalled_at_obstacle(
                        pose, self.nav.received, MAX_AGE_S):
                    remaining = math.dist(pose[:2], self.session.goal)
                    cause = hit_detail or self.session.reason
                    self.cancel(reason=f'closest reachable point; {remaining:.3f} m remaining; '
                                       f'goal unreachable after {self.session.blocked_window:g} s of blocked motion; {cause}')
                    vx, vy, wz = 0., 0., 0.
            except MpcWaiting as exc:
                self.session.blocked_samples.clear()
                self.wait_mpc(str(exc))
                vx, vy, wz = 0., 0., 0.
            except ValueError as exc:
                self.cancel(reason=str(exc))
                vx, vy, wz = 0., 0., 0.
        if vx != 0. or vy != 0. or wz != 0.:
            try:
                send_time = time.monotonic()
                self.ready(send_time)
                if self.sequence.phase == 'drive':
                    if self.backend == 'mpc' and not 0 <= send_time - self.mpc_received <= MPC_COMMAND_TIMEOUT_S:
                        raise MpcWaiting('C++ MPC command expired before dispatch; replanning')
                    if self.backend == 'library' and not self.session.valid(send_time):
                        raise ValueError('local path expired before dispatch')
            except MpcWaiting as exc:
                self.wait_mpc(str(exc))
                vx, vy, wz = 0., 0., 0.
            except ValueError as exc:
                self.cancel(reason=str(exc))
                vx, vy, wz = 0., 0., 0.
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        self.commands.publish(msg)
        if checking_goal and hasattr(self, 'collision_hit_pub'):
            self.publish_collision_hit(hit_xy, pose if hit_xy is not None else None)
        self.last_translation = (vx, vy)
        self.last_yaw_rate = wz
        self.last_command_time = time.monotonic()
        auto_enable = getattr(self, 'auto_base_enable', None)
        if auto_enable is not None and not auto_enable.done:
            auto_enable.tick(time.monotonic(), status=self.owner_status,
                age=time.monotonic()-self.owner_received,
                publishers=len(self.get_publishers_info_by_topic('/cmd_vel')),
                idle=self.session.goal is None,
                service_ready=self.enable_client.service_is_ready())
        status = dict(
            active=self.session.goal is not None, phase=self.sequence.phase, reason=self.session.reason,
            state=('waiting for goal' if self.session.goal is None else
                   'stopped for collision' if self.session.reason.startswith('blocked:') else self.sequence.phase),
            dispatch=self.dispatch, owner_status_required=getattr(self, 'requires_owner_status', True),
            output_topic=self.output_topic, planner_backend=self.backend,
            embedded_mpc=getattr(self, 'embedded_solver', None) is not None,
            collision_checks_enabled=self.collision_checks_enabled,
            obstacle_points=len(self.points),
            collision_hit=hit_detail,
            obstacle_method=('cloud_constrained_pose_mpc' if self.backend == 'mpc'
                             and self.collision_checks_enabled else 'disabled_or_legacy'),
            path_selector_enabled=(self.backend == 'library' or self.collision_checks_enabled),
            ignore_lidar=getattr(self, 'ignore_lidar', False),
            supervised_reverse_test=getattr(self, 'supervised_reverse_test', False),
            sensor_freshness_policy='independent_receipt_age_2s',
            mpc_solve_ms=self.mpc_solve_ms,
            collision_lidar=self.selected_lidar,
            collision_topic=(list(self.cloud_topics.values()) if self.selected_lidar == 'both' else
                             LIDAR_TOPICS[self.selected_lidar][0] if self.selected_lidar else None),
            collision_input_errors={} if getattr(self, 'ignore_lidar', False) else {
                side:sample.problem(now,self.nav.stamp) for side,sample in self.collision_inputs.items()},
            command=[vx, vy, wz], owner_stop_confirmed=self.owner_status.get('stop_confirmed'))
        if self.session.goal is not None and getattr(self.nav, 'pose', None) is not None:
            pose = self.nav.pose
            status['goal_distance_m'] = math.hypot(self.session.goal[0]-pose[0], self.session.goal[1]-pose[1])
            error = self.sequence.target_yaw-pose[2]
            status['goal_yaw_error_rad'] = math.atan2(math.sin(error), math.cos(error))
            status['concurrent_yaw'] = self.sequence.concurrent_yaw
        self.status.publish(String(data=json.dumps(status)))
        if hasattr(self, 'diagnostics'):
            # Observability only: sensor receipt and owner feedback are independent
            # of the commanded velocity; never label a sent command as movement.
            side = self.selected_lidar or ('front' if self.collision_lidar == 'auto' else self.collision_lidar)
            sample = self.collision_inputs[side]
            goal = self.session.goal
            # Show the one current target while waiting for its first fresh inputs.
            pending = getattr(self, 'current', None)
            if goal is None and pending is not None and not self.current_started:
                position = pending.pose.pose.position
                goal = (position.x, position.y)
            self.diagnostics.emit(now, status=status, owner=self.owner_status,
                nav=self.nav.fields(now), goal=goal,
                lidar_age_ms=None if self.ignore_lidar else (now-sample.received)*1000,
                owner_age_ms=(now-self.owner_received)*1000)


def main():
    rclpy.init()
    node = LocalPlanner()
    from callback_guard import ErrorReporter, spin_once as guarded_spin_once
    reporter = ErrorReporter(node.get_logger(), 'local planner')
    try:
        while rclpy.ok():
            guarded_spin_once(lambda: rclpy.spin_once(node, timeout_sec=.1), reporter, node.callback_failed)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel(reason='planner shutting down')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
