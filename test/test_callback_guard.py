"""Planner callback errors end the goal with the error; processes keep serving."""
import os
import signal
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
rclpy = pytest.importorskip('rclpy')

from action_msgs.msg import GoalStatus  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from local_planner.msg import CurrentGoal, CurrentGoalResult  # noqa: E402
from local_planner_interfaces.action import FollowWaypointRoute, NavigateLocalGoal  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

import callback_guard  # noqa: E402
from goal_action_server import ACTION_NAME, RESULT, ROUTE_ACTION_NAME, tracking_pose  # noqa: E402

TIMEOUT_S = 10.


@pytest.fixture
def ros(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '226')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    rclpy.init(args=[])
    nodes = []
    executor = MultiThreadedExecutor(num_threads=4)
    stop = threading.Event()

    def add(node):
        nodes.append(node)
        executor.add_node(node)
        return node

    spinner = threading.Thread(target=callback_guard.spin,
                               args=(executor, rclpy.logging.get_logger('guard_test'), 'test'),
                               kwargs=dict(keep_running=lambda: not stop.is_set()), daemon=True)
    try:
        yield add, spinner
    finally:
        stop.set()
        if spinner.is_alive():
            spinner.join(5)
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()


def wait(predicate, timeout=TIMEOUT_S):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(.01)


def result(future):
    wait(future.done)
    return future.result()


def pose_goal(node, x=1.):
    goal = NavigateLocalGoal.Goal()
    goal.pose = tracking_pose((x, 0., 0.), node.get_clock().now().to_msg())
    return goal


def test_planner_error_aborts_navigation_with_message_and_next_goal_is_served(ros):
    from orin_goal_coordinator import GoalCoordinator

    add, spinner = ros
    coordinator = add(GoalCoordinator())
    probe = add(rclpy.create_node('guard_probe'))
    spinner.start()
    client = ActionClient(probe, NavigateLocalGoal, ACTION_NAME)
    assert client.wait_for_server(timeout_sec=TIMEOUT_S)

    handle = result(client.send_goal_async(pose_goal(probe)))
    assert handle.accepted
    wait(lambda: coordinator.navigation.active is not None)
    coordinator.callback_failed('GoalCoordinator callback error: KeyError: odometry')
    reply = result(handle.get_result_async())
    assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
    assert reply.result.message == 'GoalCoordinator callback error: KeyError: odometry'
    assert coordinator.navigation.active is None

    second = result(client.send_goal_async(pose_goal(probe, 2.)))
    assert second.accepted  # Still serving.
    wait(lambda: coordinator.navigation.active is not None)
    second.cancel_goal_async()
    assert result(second.get_result_async()).status == GoalStatus.STATUS_CANCELED


def test_goal_start_error_aborts_and_leaves_no_active_goal(ros, monkeypatch):
    from orin_goal_coordinator import GoalCoordinator

    add, spinner = ros
    coordinator = add(GoalCoordinator())
    probe = add(rclpy.create_node('guard_probe_route'))
    spinner.start()
    navigation = coordinator.navigation
    calls = []
    make_route = navigation.make_route

    def failing_once(request):
        calls.append(request)
        if len(calls) == 2:  # First call validates the goal, second builds it on accept.
            raise RuntimeError('route sampler unavailable')
        return make_route(request)

    monkeypatch.setattr(navigation, 'make_route', failing_once)
    client = ActionClient(probe, FollowWaypointRoute, ROUTE_ACTION_NAME)
    assert client.wait_for_server(timeout_sec=TIMEOUT_S)
    stamp = probe.get_clock().now().to_msg()
    goal = FollowWaypointRoute.Goal(poses=[tracking_pose((x, 0., 0.), stamp) for x in (0., 1.)], target_index=1)
    handle = result(client.send_goal_async(goal))
    assert handle.accepted
    reply = result(handle.get_result_async())
    assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
    assert reply.result.message.endswith('(goal start): RuntimeError: route sampler unavailable')
    assert navigation.active is None


def test_basic_planner_error_stops_and_reports_current_goal(ros):
    from orin_basic_coordinator import BasicPlanner

    add, spinner = ros
    planner = add(BasicPlanner())
    probe = add(rclpy.create_node('guard_probe_result'))
    replies = []
    probe.create_subscription(CurrentGoalResult, RESULT, replies.append, 10)
    spinner.start()
    wait(lambda: planner.result_pub.get_subscription_count() >= 1)
    planner.current = CurrentGoal(goal_id='a' * 32, sequence=4, pose=PoseStamped())
    planner.callback_failed('BasicPlanner callback error: ValueError: bad scan')
    wait(lambda: replies)
    assert replies[-1].goal_id == 'a' * 32 and replies[-1].sequence == 4
    assert not replies[-1].reached and replies[-1].message == 'BasicPlanner callback error: ValueError: bad scan'
    assert planner.current is None and planner.session.goal is None


def test_run_node_keeps_serving_and_calls_callback_failed(monkeypatch, tmp_path):
    from rclpy.node import Node
    import planner_process

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '227')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    seen = dict(ticks=0, failures=[], stopped=False)

    class Flaky(Node):
        def __init__(self):
            super().__init__('flaky_planner')
            self.create_timer(.01, self.tick)

        def tick(self):
            seen['ticks'] += 1
            if seen['ticks'] <= 2:
                raise ZeroDivisionError('bad sample')
            if seen['ticks'] == 6:
                os.kill(os.getpid(), signal.SIGINT)  # run_node's own stop request.

        def callback_failed(self, reason):
            seen['failures'].append(reason)

        def stop(self):
            seen['stopped'] = True

    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        planner_process.run_node(Flaky)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    assert seen['ticks'] >= 6 and seen['stopped']
    assert seen['failures'] == ['Flaky callback error: ZeroDivisionError: bad sample'] * 2
