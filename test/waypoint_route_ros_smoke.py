"""Real route/pose action clients, MPC and shadow coordinator with synthetic sensors."""
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from local_planner_interfaces.action import FollowWaypointRoute, NavigateLocalGoal
from local_planner_interfaces.msg import RouteStatus
from local_planner.msg import CurrentGoal, CurrentGoalResult
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'python'))
from goal_action_server import ACTION_NAME, ROUTE_ACTION_NAME, CURRENT, RESULT, ROUTE_STATUS, tracking_pose
from local_planner_core import front_mount
from local_planner_node import ODOM, FRONT, PREFIX
from orin_basic_coordinator import BasicPlanner
from orin_goal_coordinator import GoalCoordinator


def main():
    if (os.getenv('ROS_LOCALHOST_ONLY'), os.getenv('ROS_DOMAIN_ID')) != ('1', '224'):
        raise RuntimeError('Use localhost-only ROS domain 224 for this shadow test')
    rclpy.init(args=[])
    planner = BasicPlanner(parameter_overrides=[Parameter('chassis_clearance_m', value=.31),
                                               Parameter('embedded_mpc', value=True)])
    coordinator = GoalCoordinator()
    probe = rclpy.create_node('waypoint_route_test')
    executor = SingleThreadedExecutor()
    for node in (probe, planner, coordinator):
        executor.add_node(node)
    route = ActionClient(probe, FollowWaypointRoute, ROUTE_ACTION_NAME)
    single = ActionClient(probe, NavigateLocalGoal, ACTION_NAME)
    odom = probe.create_publisher(Odometry, ODOM, qos_profile_sensor_data)
    cloud = probe.create_publisher(PointCloud2, FRONT, qos_profile_sensor_data)
    commands = []
    statuses = []
    status_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    probe.create_subscription(RouteStatus, ROUTE_STATUS, statuses.append, status_qos)
    issued, replies = [], []
    probe.create_subscription(CurrentGoal, CURRENT, issued.append, 10)
    probe.create_subscription(CurrentGoalResult, RESULT, replies.append, 10)
    probe.create_subscription(Twist, PREFIX+'/cmd_vel_shadow', commands.append, 10)
    x = y = yaw = 0.
    blocked = False
    fresh = True
    mount = front_mount()

    def sensors():
        stamp = probe.get_clock().now().to_msg()
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'map', 'astribot_viz_chassis'
        msg.header.stamp = stamp
        msg.pose.pose = tracking_pose((x, y, yaw), stamp).pose
        if fresh:
            odom.publish(msg)
        points = np.array([[.305 if blocked else 2., 0., .3]])
        xyz = ((points-mount[:3,3]) @ mount[:3,:3]).astype('<f4')
        msg = PointCloud2(height=1, width=1, point_step=12, row_step=12)
        msg.header.frame_id, msg.header.stamp = 'livox_frame', stamp
        msg.fields = [PointField(name=n, offset=4*i, datatype=7, count=1) for i,n in enumerate('xyz')]
        msg.data = xyz.tobytes()
        cloud.publish(msg)

    probe.create_timer(.05, sensors)
    def until(condition, timeout=8.):
        deadline = time.monotonic()+timeout
        while not condition():
            assert time.monotonic() < deadline, planner.session.reason
            executor.spin_once(timeout_sec=.01)

    def observe_pose():
        until(lambda: all(n.nav.pose and abs(n.nav.pose[0]-x) < 1e-6
                          and abs(n.nav.pose[1]-y) < 1e-6
                          and abs(n.nav.pose[2]-yaw) < 1e-6 for n in (coordinator, planner)))
        count = len(commands)
        until(lambda: len(commands) >= count + 3)

    def resolve(future):
        until(future.done)
        return future.result()

    def send(index, count=6):
        stamp = probe.get_clock().now().to_msg()
        req = FollowWaypointRoute.Goal(target_index=index)
        req.poses = [tracking_pose((i*.20, 0., .3 if i == 5 else 0.), stamp) for i in range(count)]
        handle = resolve(route.send_goal_async(req))
        assert handle.accepted
        return handle

    try:
        until(lambda: statuses and statuses[-1].state == 'idle')
        until(lambda: route.server_is_ready() and single.server_is_ready() and planner.nav.pose
              and len(planner.collision_inputs['front'].points))
        assert planner.count_publishers(PREFIX+'/mpc_result') == 0
        assert planner.count_publishers('/cmd_vel') == 0
        first = send(5)
        until(lambda: commands and commands[-1].linear.x > .08)
        assert planner.session.goal == (.20, 0.)
        old_id = bytes(first.goal_id.uuid).hex()
        x = .04  # 16 cm short with the correct heading.
        observe_pose()
        assert coordinator.navigation.active.command.sequence == 1
        x, y = .37, .25  # Beyond the target and outside its handoff radius.
        observe_pose()
        assert planner.session.goal == (.20, 0.) and coordinator.navigation.active.command.sequence == 1
        x, y, yaw = .22, .05, math.radians(11)
        observe_pose()
        coordinator.navigation.result(CurrentGoalResult(goal_id=old_id, sequence=1, reached=True))
        assert coordinator.navigation.active.command.sequence == 1
        yaw = math.radians(9)
        until(lambda: planner.session.goal == (.4, 0.) and any(m.sequence == 2 for m in issued))
        y = 0.
        assert [m.sequence for m in issued if m.goal_id == old_id and not m.cancel] == [0, 1, 2]
        assert not any(m.goal_id == old_id and m.sequence == 1 and m.reached for m in replies)
        coordinator.navigation.result(CurrentGoalResult(goal_id=old_id, sequence=1, reached=True))
        assert coordinator.navigation.active.command.sequence == 2
        x, yaw = .18, 0.
        observe_pose()
        previous = first.get_result_async()
        reverse = send(0)
        assert resolve(previous).status == GoalStatus.STATUS_ABORTED
        until(lambda: planner.current and planner.current.goal_id == bytes(reverse.goal_id.uuid).hex()
              and planner.session.goal == (0., 0.))
        assert planner.current.follow_segment
        reply = resolve(reverse.cancel_goal_async())
        assert reply.goals_canceling and resolve(reverse.get_result_async()).status == GoalStatus.STATUS_CANCELED
        until(lambda: planner.route_id is None and planner.session.goal is None)
        assert planner.last_translation == (0., 0.)

        x = .2
        until(lambda: coordinator.nav.pose[0] == x and planner.nav.pose[0] == x)
        active = send(5)
        until(lambda: planner.route_id is not None)
        ordinary = resolve(single.send_goal_async(NavigateLocalGoal.Goal(
            pose=tracking_pose((.4,0.,0.), probe.get_clock().now().to_msg()))))
        assert ordinary.accepted and resolve(active.get_result_async()).status == GoalStatus.STATUS_ABORTED
        final = send(5)
        assert resolve(ordinary.get_result_async()).status == GoalStatus.STATUS_ABORTED
        until(lambda: planner.route_id is not None)
        for i in range(2, 6):
            until(lambda: planner.session.goal and abs(planner.session.goal[0] - i*.20) < 1e-6)
            if i < 5:
                x = i*.20
        until(lambda: planner.nav.pose and abs(planner.nav.pose[0] - x) < .001)
        result = final.get_result_async()
        x, yaw = .96, .3
        observe_pose()
        assert not result.done()
        x, yaw = .98, .3 + math.radians(2.5)
        observe_pose()
        assert planner.sequence.phase == 'rotate_to_yaw' and not result.done()
        x = 1.035  # A brief overshoot during final yaw exceeds final XY tolerance.
        observe_pose()
        assert coordinator.navigation.active.route.final_pose_control and not result.done()
        x = 1.
        observe_pose()
        assert planner.sequence.phase == 'rotate_to_yaw' and not result.done()
        yaw = .3
        outcome = resolve(result)
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED and outcome.result.success
        until(lambda: statuses[-1].state == 'succeeded')
        assert (statuses[-1].last_reached_waypoint, statuses[-1].approaching_waypoint) == (6, 0)

        # Cross both intersections in each direction. XY or heading alone cannot release them.
        x, yaw = 2.2, 0.
        observe_pose()
        for end, gates in [(8, (11, 10)), (11, (10, 11))]:
            trip = send(end, count=12)
            trip_id = bytes(trip.goal_id.uuid).hex()
            for gate in gates:
                until(lambda: statuses[-1].goal_id == trip_id and statuses[-1].approaching_waypoint == gate)
                target = (gate - 1) * .2
                x, yaw = target + .06, 0.
                observe_pose()
                assert statuses[-1].approaching_waypoint == gate
                x, yaw = target, math.radians(6)
                observe_pose()
                assert statuses[-1].approaching_waypoint == gate
                yaw = 0.
                until(lambda: statuses[-1].last_reached_waypoint == gate)
                assert statuses[-1].side == ('shelf' if gate == 10 else 'table')
            x = end * .2
            assert resolve(trip.get_result_async()).status == GoalStatus.STATUS_SUCCEEDED

        x, y, yaw = .2, -4., 0.
        observe_pose()
        distant = send(3)
        target_x = .6
        length = math.hypot(target_x-x, y)
        step = (x + 2.5*(target_x-x)/length, y + 2.5*(-y)/length)
        until(lambda: planner.session.goal and math.dist(planner.session.goal, step) < 1e-6)
        until(lambda: statuses[-1].goal_id == bytes(distant.goal_id.uuid).hex()
              and statuses[-1].approaching_waypoint == 4)
        assert statuses[-1].last_reached_waypoint == 0 and statuses[-1].side == 'unknown'
        assert not planner.current.follow_segment
        x, y = step
        until(lambda: planner.session.goal and math.dist(planner.session.goal, (target_x, 0.)) < 1e-6)
        assert planner.current.sequence == 1 and not planner.current.follow_segment
        x, y = target_x, 0.
        assert resolve(distant.get_result_async()).status == GoalStatus.STATUS_SUCCEEDED
        until(lambda: statuses[-1].state == 'succeeded')
        assert statuses[-1].last_reached_waypoint == 4

        x = -1.
        until(lambda: coordinator.nav.pose[0] == x and planner.nav.pose[0] == x)
        blocked = True
        held = send(0)
        until(lambda: planner.session.reason.startswith('blocked:'))
        assert not planner.current.follow_segment
        blocked_sequence = coordinator.navigation.active.command.sequence
        outcome = resolve(held.get_result_async())
        assert outcome.status == GoalStatus.STATUS_ABORTED and 'closest reachable' in outcome.result.message
        assert not any(m.goal_id == bytes(held.goal_id.uuid).hex() and m.sequence > blocked_sequence for m in issued)
        assert planner.last_translation == (0., 0.)

        blocked = False
        x, yaw = 1., .3
        until(lambda: coordinator.nav.pose[0] == x and planner.nav.pose[0] == x)
        stale = send(0)
        until(lambda: planner.route_id is not None)
        fresh = False
        outcome = resolve(stale.get_result_async())
        assert outcome.status == GoalStatus.STATUS_ABORTED and 'odometry' in outcome.result.message
        until(lambda: planner.route_id is None)
        until(lambda: statuses[-1].state == 'aborted')
        assert statuses[-1].approaching_waypoint == 0
        print('PASS: odometry handoff at 15 cm and 10 degrees, final arrival at 3 cm and 2 degrees, '
              'embedded MPC, reverse, cross-action replacement, cancellation, '
              'terminal yaw, blocked route and stale odometry')
    finally:
        coordinator.navigation.close()
        executor.shutdown()
        for node in (coordinator, planner, probe):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
