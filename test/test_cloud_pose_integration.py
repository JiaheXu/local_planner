"""Full-cloud inputs, pose MPC admission and blocked-goal behavior."""
import json
import math
from types import SimpleNamespace as NS
import numpy as np
import pytest
from test_astribot_local_mpc import boundary


def test_historical_hit_writes_original_beam_and_feedback_after_base_moves(tmp_path):
    import logging
    import struct
    from collision_recording import CollisionRecorder
    from receipt_feedback import CollisionCloud, ObstacleHistory
    from sensor_msgs.msg import JointState
    from test_collision_feedback import cloud

    recorder = CollisionRecorder(tmp_path, logging.getLogger(__name__))
    recorder.lidar_offset_ns = 37_000_000_000
    first = 40_000_000_000
    mount = np.eye(4)
    mount[:3, 3] = [.1, .625, .1]
    front, rear = [CollisionCloud(side, mount, None) for side in ('front', 'rear')]
    history = ObstacleHistory(front, rear, 10., .03)
    joints = JointState(name=['elbow'], position=[.7])
    joints.header.stamp.sec = 3
    recorder.joints, recorder.joints_received = joints, 1.
    recorder.gripper = dict(closure_percent=24., active=True, stamp_monotonic_ns=10**9, stamp_utc_ns=3*10**9)
    def observe(scan, now, xyz, pose, stamp):
        # Padded organized row, big endian and independent per-return capture times.
        msg = cloud(stamp=5, xyz=xyz)
        msg.is_bigendian = True
        msg.height, msg.width = 2, len(xyz)//2
        msg.point_step, msg.row_step = 20, 20*msg.width+4
        msg.fields.append(NS(name='timestamp', offset=12, datatype=8, count=1))
        msg.data = b''.join(b''.join(struct.pack('>fffd', *xyz[i], stamp+i*1_000_000)
            for i in range(start,start+msg.width))+bytes(4) for start in range(0,len(xyz),msg.width))
        assert scan.receive(msg, now=now, fusion=True)
        scan.scan_context.update(recorder.scan_feedback(now), pose=pose)
        history.observe(scan, now, pose)

    start = (2., 1., math.pi/2)
    observe(rear, 1., [[math.nan,0.,0.], [0.,0.,0.], [.42,-.625,.65], [.42,-.625,.95]], start, first)
    recorder.gripper = dict(closure_percent=92., active=False, stamp_monotonic_ns=2*10**9, stamp_utc_ns=4*10**9)
    recorder.joints = JointState(name=['elbow'], position=[1.4])
    pose = (2., 1.25, math.pi/2)
    for scan in (front,rear):
        observe(scan, 2., [[1.5,-.625,.4]]*4, pose, first+10**9)
    history.update_view(2., pose)
    idx = int(np.argmin(np.linalg.norm(history.points,axis=1)))
    assert history.hit_source(idx) == 'historical'
    np.testing.assert_allclose(history.points[idx], [.27, 0.], atol=1e-6)
    node = NS(collision_inputs={'both': history}, selected_lidar='both', backend='mpc', dispatch=False,
              sequence=NS(phase='drive', target_yaw=0.), nav=NS(pose=pose, stamp=1), session=NS(goal=(2.,1.5)),
              chassis_clearance_m=.3, last_translation=(0.,0.), last_yaw_rate=0., owner_status={})
    recorder.record(node, 'blocked', pose, history.points, [], hit=dict(source='historical',point_index=idx))
    recorder.close()
    origin = json.loads(next(tmp_path.glob('*/state.json')).read_text())['hit']['origin']
    assert (origin['sensor'], origin['raw_point_index'], origin['livox_point_ns']) == ('rear',2,first+2_000_000)
    assert origin['point_utc_ns'] == 3_002_000_000 and origin['scan_header_ns'] == 5
    assert origin['scan_first_point_ns'] == first
    np.testing.assert_allclose(origin['xyz_payload_m'], [.42,-.625,.65])
    np.testing.assert_allclose(origin['xyz_chassis_at_scan_m'], [.52,0.,.75])
    assert origin['chassis_pose_map_at_scan_receipt'] == list(start)
    assert origin['left_gripper']['closure_percent'] == 24. and origin['left_gripper']['active']
    assert origin['left_gripper']['time_matched'] and origin['left_gripper']['minus_point_ms'] == -2.
    assert origin['joint_state']['positions_rad'] == [.7]
    assert recorder.scan_feedback(5.) == dict(gripper=None,joints=None)
    assert recorder.hit_origin(history.origin_row(0))['left_gripper']['closure_percent'] == 92.
    history.update_view(12., pose)
    assert len(history.points) == 0 and len(history.saved_origins) == 0


def test_collision_bundle_records_one_scene_per_episode(boundary, tmp_path):
    import logging
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import Header
    from local_planner_node import LocalPlanner
    from local_planner_core import projected_obstacle_cloud
    from collision_recording import CollisionRecorder

    state, _, commands = boundary
    recorder = state.collision_recorder = CollisionRecorder(tmp_path, logging.getLogger(__name__))
    recorder.odom = Odometry()
    recorder.receive_joints(JointState(name=['left_elbow'], position=[.75]))
    state.nav.pose = (.5, .1, .25)
    state.last_yaw_rate = 0.
    state.ready = lambda now: state.nav.pose
    state.mpc_path = np.array([[.5,.1],[.6,.1]])
    state.points = np.array([[.24,.03]])
    raw = projected_obstacle_cloud(state.points, Header())
    state.collision_inputs['front'] = NS(last_message=raw, stamp=1, received=10.,
        mount=np.eye(4), lidar_origin=(0.,0.,0.), max_elevation_deg=60.,
        error=None, problem=lambda *_: None)
    for _ in range(2):
        LocalPlanner.tick(state)
    state.points = np.array([[2., 0.]])
    state.mpc_received = 10.05
    state.mpc_cloud_stamp = state.cloud_stamp = 1
    state.session.reason = 'C++ MPC tracking'
    LocalPlanner.tick(state)
    state.points = np.array([[.27,.02]])
    LocalPlanner.tick(state)
    recorder.close()
    assert commands[-1].linear.x == 0.
    events = list(tmp_path.iterdir())
    assert len(events) == 2 and all(not p.name.startswith('.') for p in events)
    positions = []
    for event in events:
        with np.load(event/'scene.npz', allow_pickle=False) as scene:
            positions.append(scene['obstacles_xy_chassis'][0,0])
            np.testing.assert_allclose(scene['front_xyz_payload'], [[.24,.03,0.]], atol=1e-6)
        meta = json.loads((event/'state.json').read_text())
        assert meta['current_chassis_pose_map'] == [.5,.1,.25] and meta['hit']['point_index'] == 0
        assert meta['goal_xy_map'] == [1.,0.] and meta['clearance_m'] == .30
        assert deserialize_message((event/'joint_states.cdr').read_bytes(), JointState).name == ['left_elbow']
        assert deserialize_message((event/'odometry.cdr').read_bytes(), Odometry) == recorder.odom
    assert sorted(positions) == [.24, .27]


def test_mpc_collision_capture_uses_the_cloud_from_the_blocked_request(boundary):
    from unittest.mock import Mock
    from geometry_msgs.msg import Twist
    state, result, _ = boundary
    recorder = state.collision_recorder = Mock()
    request_cloud = np.array([[.29, 0.]])
    state.mpc_requests[1000000000] += (request_cloud,)
    state.points = np.array([[.85, 0.]])
    result.blocked, result.error = True, 'current footprint occupied'
    result.command = Twist()
    result.path.poses = result.path.poses[:1]
    state.mpc_result(result)
    recorder.record.assert_called_once()
    assert recorder.record.call_args.args[3] is request_cloud
    assert recorder.record.call_args.kwargs['request_stamp'] == 1000000000


def test_swept_hit_reports_original_point_and_segment_distance():
    from local_planner_core import collision_free
    cloud = np.array([[3., 3.], [.43, .02], [.42, 0.]])
    hits = []
    assert not collision_free(.1, 0., cloud, clearance=.3, hits=hits)
    index, distance, limit = hits[0]
    assert index == 2 and distance <= limit == .3
    assert np.linalg.norm(cloud[index]) > limit  # Outside the stationary footprint.
    assert collision_free(0., 0., cloud, clearance=.3)


def test_collision_stop_marks_same_rear_return_as_log(boundary):
    from builtin_interfaces.msg import Time
    from local_planner_node import LocalPlanner
    from visualization_msgs.msg import Marker
    state, _, commands = boundary
    state.selected_lidar = 'both'
    state.points = np.array([[.8, 0.], [-.29, 0.]])
    state.collision_inputs['front'] = NS(points=state.points[:1], problem=lambda *_: None)
    state.cloud_topics = {}
    markers, reports = [], []
    state.collision_hit_pub = NS(publish=markers.append)
    state.publish_collision_hit = LocalPlanner.publish_collision_hit.__get__(state)
    state.status = NS(publish=lambda msg: reports.append(json.loads(msg.data)))
    state.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: Time(sec=10)))
    state.ready = lambda now: (1., 2., math.pi / 2)
    LocalPlanner.tick(state)
    assert commands[-1] == type(commands[-1])()
    assert 'rear LiDAR, current footprint, chassis xy=(-0.290, +0.000) m' in reports[-1]['collision_hit']
    marker = markers[-1]
    assert marker.action == Marker.ADD and marker.type == Marker.CUBE and marker.header.frame_id == 'map'
    assert (marker.pose.position.x, marker.pose.position.y) == pytest.approx((1., 1.71))
    assert (marker.scale.x, marker.scale.y, marker.scale.z) == (.05,) * 3
    assert marker.color.r == marker.color.a == 1. and marker.color.g < marker.color.b < 1.
    assert marker.lifetime.nanosec == 750_000_000
    state.points = state.points[:1]
    LocalPlanner.tick(state)
    assert markers[-1].action == Marker.DELETE and reports[-1]['collision_hit'] is None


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


@pytest.mark.parametrize('distance,speed', [(1.,.15), (.10001,.15), (.10,.10), (.031,.10), (.029,0.)])
def test_library_speed_uses_goal_distance_and_preserves_yaw(boundary,distance,speed):
    from local_planner_node import LocalPlanner
    state, _, commands = boundary
    state.backend = 'library'
    state.session.begin((distance,0.),1)
    state.sequence.begin((distance,0.),1.,concurrent_yaw=True)
    state.session.accept(2,np.array([[0.,0.],[.01,-.01]]),10.)
    state.last_translation = (.15/math.sqrt(2),-.15/math.sqrt(2))
    LocalPlanner.tick(state)
    cmd=commands[-1]
    magnitude=math.hypot(cmd.linear.x,cmd.linear.y)
    assert magnitude == pytest.approx(speed) and magnitude <= speed
    assert cmd.angular.z == pytest.approx(.20)


def test_all_filtered_returns_survive_projection_even_at_same_bearing():
    from local_planner_core import obstacle_points
    xyz=np.array([[.8,0.,.2],[1.,0.,.6],[1.2,0.,1.6],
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


def test_closest_reachable_result_finishes_and_late_replies_cannot_resume(boundary, monkeypatch):
    import local_planner_node as module
    state, result, commands = boundary
    state.sequence.begin((1., 0.), 1., concurrent_yaw=True)
    state.ready = lambda now: (.65, 0., 0.)
    state.mpc_requests[1000000000] = ((.65, 0., 0.), 10., 1, (0., 0., 0.))
    result.blocked = True
    result.error = 'closest reachable point'
    result.command.linear.x = 0.
    result.path.poses = result.path.poses[:1]
    state.mpc_result(result)
    assert state.session.goal is not None
    for stamp in (10.05, 11.05, 12.05, 13.05):
        monkeypatch.setattr(module.time, 'monotonic', lambda: stamp)
        state.nav.received = state.mpc_received = stamp
        module.LocalPlanner.tick(state)
    assert state.session.goal is None
    assert state.session.reason.startswith('closest reachable point; 0.350 m remaining')
    assert commands[-1] == type(commands[-1])()
    count = len(commands)
    state.mpc_result(result)
    assert len(commands) == count


@pytest.mark.parametrize('excursion', [(0.21, 0., 0.), (0., 0., .21)])
def test_unreachable_requires_three_seconds_without_xy_or_yaw_progress(excursion):
    from local_planner_core import PathSession
    session = PathSession()
    session.begin((1., 0.), 1)
    session.reason = 'blocked: front collision envelope'
    for t, pose in [(0., (0.,0.,0.)), (1., (0.,0.,0.)), (2., excursion),
                    (3., excursion), (4., excursion)]:
        assert not session.stalled_at_obstacle(pose, t, 2.)
    assert session.stalled_at_obstacle(excursion, 5., 2.)


@pytest.mark.parametrize('clear_reason', ['C++ MPC tracking', 'waiting: C++ MPC result'])
def test_waypoint_abort_requires_uninterrupted_blockage(clear_reason):
    from local_planner_core import PathSession
    session = PathSession()
    pose = (0., 0., 0.)
    session.reason = 'blocked: front collision envelope'
    for t in (0., 1., 2.):
        assert not session.stalled_at_obstacle(pose, t, 1.)
    # A clear planner tick can arrive before the next odometry sample.
    session.reason = clear_reason
    assert not session.stalled_at_obstacle(pose, 2., 1.)
    session.reason = 'blocked: front collision envelope'
    for t in (2.5, 3., 4., 5., 5.49):
        assert not session.stalled_at_obstacle(pose, t, 1.)
    assert session.stalled_at_obstacle(pose, 5.5, 1.)


def test_blocked_yaw_wrap_and_repeated_odometry():
    from local_planner_core import PathSession
    session = PathSession()
    session.reason = 'blocked: no local path'
    for t, yaw in [(0.,3.13),(1.,-3.13),(1.,-3.13),(2.,3.13)]:
        assert not session.stalled_at_obstacle((0., 0., yaw), t, 2.)
    assert session.stalled_at_obstacle((0.,0.,-3.13), 3., 2.)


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
