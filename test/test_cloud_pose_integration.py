"""Full-cloud inputs, pose MPC admission and blocked-goal behavior."""
import json
import math
from types import SimpleNamespace as NS
import numpy as np
import pytest
from test_astribot_local_mpc import boundary


@pytest.mark.parametrize('case', ['drive', 'collision', 'no_path', 'stale', 'terminal'])
def test_library_tracks_world_path_and_goal_yaw(boundary, case):
    from local_planner_node import LocalPlanner
    state, _, commands = boundary
    state.backend = 'library'
    pose = (0., 0., math.pi/2)
    goal = (0., 0.) if case == 'terminal' else (1., 0.)
    state.ready = lambda now: pose
    state.session.begin(goal, 1)
    state.sequence.begin(goal, math.pi, concurrent_yaw=True)
    path = np.array([[0., 0.], [.2, 0.]])
    if case != 'stale':
        state.session.accept(2, path[:1] if case == 'no_path' else path, 10.)
    if case == 'collision':
        state.points = np.array([[0., -.299]])
    LocalPlanner.tick(state)
    cmd = commands[-1]
    assert abs(cmd.linear.x) < 1e-9
    if case == 'drive':
        assert cmd.linear.y < 0. and cmd.angular.z > 0.
    elif case == 'terminal':
        assert cmd.linear.y == 0. and cmd.angular.z > 0.
    else:
        assert cmd.linear.y == cmd.angular.z == 0.


def test_all_filtered_returns_survive_projection_even_at_same_bearing():
    from local_planner_core import obstacle_points
    xyz=np.array([[.8,0.,.1],[1.,0.,.6],[1.2,0.,1.6],
                  [1.,0.,0.],[1.,0.,2.],[.1,0.,.5],[np.nan,0.,1.]])
    np.testing.assert_allclose(obstacle_points(xyz,np.eye(4)),[[.8,0.],[1.,0.],[1.2,0.]])


@pytest.mark.parametrize('backend', ['mpc', 'library'])
def test_final_yaw_only_then_succeeds(boundary, backend):
    from local_planner_node import LocalPlanner
    state, _, commands = boundary
    state.backend = backend
    state.sequence.begin((1., 0.), .6, concurrent_yaw=True)
    state.ready = lambda now: (.99, 0., 0.)
    LocalPlanner.tick(state)
    assert state.sequence.phase == 'rotate_to_yaw'
    assert commands[-1].linear.x == commands[-1].linear.y == 0.
    assert commands[-1].angular.z > 0.
    state.ready = lambda now: (.99, 0., .58)
    LocalPlanner.tick(state)
    assert state.session.goal is None and commands[-1].angular.z == 0.


@pytest.mark.parametrize('two_way', [True, False])
def test_library_rear_goal_uses_yaml_direction_mode(boundary, two_way):
    from local_planner_node import LocalPlanner
    from geometry_msgs.msg import PoseStamped
    state, _, commands = boundary
    state.backend, state.two_way_drive, state.ignore_lidar = 'library', two_way, True
    state.nav.fields = lambda now: dict(position_navigation=(0.,0.,0.), navigation_age_ms=0.)
    state.sources = lambda: ()
    state.get_logger = lambda: NS(info=lambda _: None)
    state.get_clock = lambda: NS(now=lambda: NS(nanoseconds=1_000_000_000))
    goal = PoseStamped()
    goal.header.frame_id, goal.header.stamp.sec = 'map', 1
    goal.pose.position.x, goal.pose.orientation.w = -1., 1.
    LocalPlanner.goal(state, goal)
    state.session.accept(state.cloud_stamp+1, np.array([[0., 0.], [-.2, 0.]]), 10.05)
    state.last_command_time = 10.
    LocalPlanner.tick(state)
    if two_way:
        assert commands[-1].linear.x < 0. and commands[-1].angular.z == 0.
    else:
        assert commands[-1].linear.x == 0. and abs(commands[-1].angular.z) > 0.


def test_obstacle_pose_request_keeps_every_point_and_yaw(boundary):
    from local_planner_node import LocalPlanner
    from local_planner.msg import MpcRequest
    from builtin_interfaces.msg import Time
    state,_,_=boundary
    sent=[];state.ignore_lidar=False
    state.sequence.begin((1.,0.),.8,concurrent_yaw=True)
    state.points=np.column_stack((np.linspace(.8,2.,100),np.ones(100)))
    state.last_yaw_rate=.03;state.mpc_request_stamp=0;state.mpc_request_type=MpcRequest
    state.get_clock=lambda:NS(now=lambda:NS(nanoseconds=2_000_000_000,to_msg=lambda:Time(sec=2)))
    state.mpc_requests_pub=NS(publish=sent.append)
    LocalPlanner.send_mpc_request(state,(0.,0.,0.),10.)
    assert sent[0].plan_yaw and sent[0].goal_yaw==pytest.approx(.8)
    assert sent[0].previous_yaw_rate==.03
    np.testing.assert_allclose([[p.x,p.y] for p in sent[0].obstacles],state.points)


@pytest.mark.parametrize('previous_yaw',[0.,.1,-.1])
def test_blocked_pose_result_stops_and_keeps_goal(boundary,previous_yaw):
    from local_planner_node import LocalPlanner
    state,result,commands=boundary
    state.ignore_lidar=False;state.last_yaw_rate=previous_yaw
    state.sequence.begin((1.,0.),1.,concurrent_yaw=True)
    state.mpc_requests[1000000000]=((0.,0.,0.),10.,1,(0.,0.,0.))
    result.blocked=True;result.command.linear.x=0.;result.path.poses=result.path.poses[:1]
    result.error='obstacle inside clearance'
    reports=[]
    state.status=NS(publish=lambda msg: reports.append(json.loads(msg.data)))
    state.mpc_result(result)
    assert state.session.goal==(1.,0.)
    LocalPlanner.tick(state)
    assert state.session.goal==(1.,0.)
    assert (commands[-1].linear.x,commands[-1].linear.y,commands[-1].angular.z)==(0.,0.,0.)
    assert reports[-1]['state']=='stopped for collision'
    assert reports[-1]['reason']=='blocked: obstacle inside clearance'


@pytest.mark.parametrize('previous_yaw',[0.,.1,-.1])
def test_obstacle_pose_waiting_does_not_use_proportional_yaw(boundary,previous_yaw):
    from local_planner_node import LocalPlanner
    state,_,commands=boundary
    state.ignore_lidar=False;state.last_yaw_rate=previous_yaw
    state.sequence.begin((1.,0.),1.,concurrent_yaw=True)
    LocalPlanner.tick(state)
    assert commands[-1].angular.z==0.


def test_closest_reachable_result_finishes_and_late_replies_cannot_resume(boundary):
    state, result, commands = boundary
    state.sequence.begin((1., 0.), 1., concurrent_yaw=True)
    state.ready = lambda now: (.65, 0., 0.)
    state.mpc_requests[1000000000] = ((.65, 0., 0.), 10., 1, (0., 0., 0.))
    result.blocked = True
    result.error = 'closest reachable point'
    result.command.linear.x = 0.
    result.path.poses = result.path.poses[:1]
    state.mpc_result(result)
    assert state.session.goal is None
    assert state.session.reason == 'closest reachable point; 0.350 m remaining'
    assert commands[-1] == type(commands[-1])()
    state.mpc_result(result)
    assert len(commands) == 1


def test_collision_check_catches_obstacle_between_prediction_samples():
    from local_planner_core import path_collision_free
    path=np.array([[0.,0.],[.2,0.]])
    assert not path_collision_free(path,np.array([[.1,.299]]))
    assert not path_collision_free(path,np.array([[.1,.300]]))
    assert path_collision_free(path,np.array([[.1,.301]]))
    assert not path_collision_free(path,np.array([[np.nan,0.]]))


def test_mpc_dispatches_alongside_obstacle_outside_clearance(boundary):
    from local_planner_node import LocalPlanner
    state,result,commands=boundary
    state.points=np.array([[0.,.301]])
    state.mpc_result(result)
    LocalPlanner.tick(state)
    assert commands[-1].linear.x > 0.


def test_wider_configured_clearance_invalidates_the_same_prediction(boundary):
    from local_planner_node import LocalPlanner
    state, result, commands = boundary
    state.chassis_clearance_m = .4
    state.points = np.array([[0., .35]])
    state.mpc_result(result)
    LocalPlanner.tick(state)
    assert commands[-1] == type(commands[-1])()


def test_projected_cloud_preserves_stamp_and_all_xyz_points():
    from local_planner_core import projected_obstacle_cloud,cloud_xyz,FRAME
    from std_msgs.msg import Header
    from builtin_interfaces.msg import Time
    header=Header(stamp=Time(sec=12,nanosec=34),frame_id='livox_frame')
    result=projected_obstacle_cloud(np.array([[1.,2.],[3.,4.]]),header)
    assert result.header.stamp==header.stamp and result.header.frame_id==FRAME
    np.testing.assert_allclose(cloud_xyz(result),[[1.,2.,0.],[3.,4.,0.]])


def test_occupied_requested_pose_inside_arrival_tolerance_stays_pending(boundary):
    from local_planner_node import LocalPlanner
    state, _, commands = boundary
    state.session.begin((.02, 0.), 1)
    state.sequence.begin((.02, 0.), 0., concurrent_yaw=True)
    state.points = np.array([[.315, 0.]])
    LocalPlanner.tick(state)
    assert state.session.goal == (.02, 0.)
    assert commands[-1].linear.x == 0.
    state.points = np.empty((0, 2))
    LocalPlanner.tick(state)
    assert state.session.goal is None


def test_limited_diagonal_command_preserves_bypass_direction(boundary):
    from local_planner_core import collision_free
    state, _, _ = boundary
    command = (.014, -.000407)
    cloud = np.array([[.018864, -.300775]])
    assert collision_free(command[0], 0., cloud, vy=command[1])
    vx, vy = state.bounded_mpc_command(*command, 10.05)
    assert collision_free(vx, 0., cloud, vy=vy)
