import numpy as np
import pytest

from receipt_feedback import CollisionCloud
from test_collision_feedback import cloud
from local_planner_core import collision_free


def test_nearby_3d_returns_use_chassis_xy_keep_height_and_show_filter_decision(monkeypatch):
    from types import SimpleNamespace as NS
    from builtin_interfaces.msg import Time
    from local_planner_node import LocalPlanner
    from local_planner_core import cloud_xyz
    mount = np.eye(4)
    mount[:3, 3] = [.25, 0., .125]
    scans = {side: CollisionCloud(side, mount, None, nearby_display_radius_m=.5)
             for side in ('front', 'rear')}
    pose = (2., 3., np.pi/2)
    now = [7.]
    monkeypatch.setattr('local_planner_node.time.monotonic', lambda: now[0])
    messages = []
    state = NS(collision_inputs=scans, nearby_scans={}, selected_lidar=None,
               nav=NS(fields=lambda t: {'position_navigation': pose}),
               publish_footprint_clearance=lambda: None, nearby_display=NS(publish=messages.append),
               get_clock=lambda: NS(now=lambda: NS(to_msg=Time)))
    # Two returns on the same bearing; height does not enter the radius test.
    LocalPlanner.cloud(state, cloud(xyz=[[.25, 0., 1.], [.251, 0., .25],
                                         [.125, 0., .25], [0., 0., 0.]]), 'front')
    LocalPlanner.cloud(state, cloud(xyz=[[-.75, 0., .5]]), 'rear')
    LocalPlanner.publish_nearby_returns(state)
    result = messages[-1]
    assert result.header.frame_id == 'map'
    np.testing.assert_allclose(cloud_xyz(result), [[2., 3.5, 1.125], [2., 3.375, .375], [2., 2.5, .625]])
    np.testing.assert_array_equal(np.frombuffer(result.data, '<u4').reshape(-1,4)[:,3],
                                  [0xff9b25, 0x30d9fa, 0xff9b25])
    np.testing.assert_allclose(scans['front'].points, [[.5,0.],[.501,0.]])
    now[0] += 2.01
    LocalPlanner.publish_nearby_returns(state)
    assert messages[-1].width == 0


def test_merged_map_history_moves_with_odometry_and_expires_at_ten_seconds():
    import math
    from receipt_feedback import ObstacleHistory
    mount = np.eye(4)
    mount[1, 3] = .625
    front, rear = [CollisionCloud(side, mount, None) for side in ('front', 'rear')]
    history = ObstacleHistory(front, rear, 10., .03)

    def receive(scan, now, points, pose):
        assert scan.receive(cloud(stamp=int(now*1e9), xyz=points), now=now, fusion=True)
        history.observe(scan, now, pose)

    start = (2., 3., math.pi/2)
    receive(front, 1., [[.73, -.625, .3], [.74, -.625, .3]], start)
    receive(rear, 1.1, [[.731, -.625, .3]], start)
    assert len(history.saved) == 1  # Same cell within one scan and across sensors.
    history.update_view(1.1, start)
    assert history.live_count == 3  # Keep exact live geometry at the hard collision gate.
    assert not history.problem(1.1, None)
    np.testing.assert_allclose(history.saved[0], [2., 3.73], atol=1e-6)

    pose = (2., 3.50, 0.)
    for scan in (front, rear):
        receive(scan, 10., [[1., -.625, .25]], pose)
    history.update_view(10.999, pose)
    report = history.footprint_clearance(10.999, publishers=1)
    assert report['state'] == 'inside_clearance'
    np.testing.assert_allclose(report['nearest_xy_m'], [0., .23], atol=1e-6)
    hits = []
    assert not collision_free(0., 0., history.points, clearance=.30, hits=hits)
    assert history.hit_source(hits[-1][0]) == 'historical'
    history.update_view(11., pose)
    assert history.footprint_clearance(11., publishers=1)['state'] == 'clear'
    assert history.footprint_clearance(12.01, publishers=1)['state'] == 'unknown'
    history.update_view(12.01, pose)
    assert len(history.map_points) == 1  # Still visible with stale scans; cannot authorize motion.
    history.update_view(20., pose)
    assert len(history.points) == len(history.saved) == 0
    history.observe(front, 20., None)
    assert 'front' not in history.live


def test_history_display_uses_map_frame_and_clears_expired_points():
    from types import SimpleNamespace as NS
    from builtin_interfaces.msg import Time
    from local_planner_core import cloud_xyz
    from local_planner_node import LocalPlanner
    from receipt_feedback import ObstacleHistory
    import time
    now = time.monotonic()
    front, rear = [CollisionCloud(side, np.eye(4), None) for side in ('front', 'rear')]
    history = ObstacleHistory(front, rear, 10., .03)
    front.receive(cloud(xyz=[[.71, 0., .25]]), now=now)
    history.observe(front, now, (2., 3., 0.))
    messages = []
    state = NS(collision_inputs={'both': history}, obstacles=NS(publish=messages.append),
               nav=NS(fields=lambda now: {'position_navigation': (2., 3.2, 0.)}),
               get_clock=lambda: NS(now=lambda: NS(to_msg=Time)))
    LocalPlanner.publish_history_cloud(state)
    assert messages[-1].header.frame_id == 'map'
    np.testing.assert_allclose(cloud_xyz(messages[-1]), [[2.71, 3., 0.]])
    history.clear()
    LocalPlanner.publish_history_cloud(state)
    assert messages[-1].width == 0 and messages[-1].header.frame_id == 'map'


def test_confirmed_map_obstacle_survives_expiry_and_reappears_with_original_source():
    from receipt_feedback import ObstacleHistory
    front, rear = [CollisionCloud(side, np.eye(4), None) for side in ('front', 'rear')]
    history = ObstacleHistory(front, rear, 10., .03)

    def observe(t, chassis_x, returns):
        msg = cloud(stamp=int(t * 1e9), xyz=[[x - chassis_x, y, .3] for x, y in returns])
        assert front.receive(msg, now=t, fusion=True)
        history.observe(front, t, (chassis_x, 0., 0.))

    # Anchor A crosses a cell boundary within 3 cm. B is in the same cell
    # as its later return but more than 3 cm away diagonally. C has a long gap.
    observe(1., 0., [(1.019, 0.), (1.201, .001), (1.6, 0.)])
    for t in np.arange(1.5, 4.5, .5):
        observe(t, .125, [(1.044, 0.), (1.229, .029)])
    assert not history.confirmed.any()  # Exactly 3 s is still provisional.
    observe(4.25, .125, [(1.044, 0.), (1.6, 0.)])
    history.update_view(50., (10., 0., 0.))
    assert not len(history.points)
    history.update_view(51., (1., 0., 0.))
    np.testing.assert_allclose(history.points, [[.019, 0.]], atol=1e-6)
    assert history.hit_source(0) == 'historical'
    assert history.origin_row(0)['scan']['scan_header_ns'] == 10**9
    assert history.problem(51., None)
    history.clear()
    history.update_view(52., (1., 0., 0.))
    assert not len(history.points)


def test_front_neighbor_filter_uses_3d_before_xy_and_the_footprint_check():
    sample = CollisionCloud('front', np.eye(4), None, neighbor_radius_m=.05)
    # Same XY but separated in height: each near return is a singleton.
    sample.receive(cloud(xyz=[[.41, 0, .2], [.41, 0, .3], [.8, 0, .2], [.83, 0, .22]]), now=1.)
    np.testing.assert_allclose(sample.points, [[.8, 0], [.83, 0]], atol=1e-6)
    assert sample.footprint_clearance(1., publishers=1, clearance=.45)['state'] == 'clear'
    assert collision_free(0., 0., sample.points, clearance=.45)
    # A supported pair inside the same 0.45 m clearance still blocks motion.
    sample.receive(cloud(stamp=2_000_000_000, xyz=[[.41, 0, .2], [.42, 0, .22]]), now=2.)
    assert sample.footprint_clearance(2., publishers=1, clearance=.45)['points_inside'] == 2
    assert not collision_free(0., 0., sample.points, clearance=.45)


def test_cluster_minimum_removes_triple_and_preserves_thin_connected_obstacle():
    sample = CollisionCloud('front', np.eye(4), None, neighbor_radius_m=.05, cluster_min_points=6)
    triple = [[.41, 0, .2], [.42, 0, .2], [.43, 0, .2]]
    chain = [[.41, 0, z] for z in (.4, .44, .48, .52, .56, .60)]
    sample.receive(cloud(xyz=triple + chain), now=1.)
    np.testing.assert_allclose(sample.points, np.asarray(chain)[:, :2], atol=1e-6)
    assert sample.footprint_clearance(1., publishers=1, clearance=.45)['points_inside'] == 6
    sample.receive(cloud(stamp=2_000_000_000, xyz=triple), now=2.)
    assert sample.footprint_clearance(2., publishers=1)['state'] == 'unknown'


def test_all_singletons_replace_prior_cloud_and_report_unknown():
    sample = CollisionCloud('front', np.eye(4), None, neighbor_radius_m=.05)
    sample.receive(cloud(xyz=[[.41, 0, .2], [.42, 0, .2]]), now=1.)
    sample.receive(cloud(stamp=2_000_000_000, xyz=[[.41, 0, .2], [1., 0, .3]]), now=2.)
    assert not len(sample.points)
    assert sample.problem(2., None)
    report = sample.footprint_clearance(2., publishers=1)
    assert report['state'] == 'unknown' and report['scan_stamp_ns'] == '2000000000'
    sample.receive(cloud(stamp=3_000_000_000, xyz=[[.8, 0, .2], [.81, 0, .2]]), now=3.)
    assert sample.problem(3., None) is None


def test_fusion_replaces_each_scan_independently_and_filters_before_merging():
    from receipt_feedback import CombinedCollisionCloud
    front, rear = [CollisionCloud(side,np.eye(4),None,neighbor_radius_m=.05) for side in ('front','rear')]
    combined = CombinedCollisionCloud(front,rear)
    front.receive(cloud(stamp=4_000_000_000,xyz=[[.8,0,.2],[.81,0,.2],[.41,0,.2]]),now=1.)
    combined.refresh(1., 10_000_000_000)
    assert combined.problem(1.,None)
    assert combined.points[:,0].tolist()==pytest.approx([.8,.81])
    rear.receive(cloud(stamp=1_000_000_000,xyz=[[-.41,0,.2],[-.42,0,.2],[.412,0,.2]]),now=1.1)
    combined.refresh(1.1, 10_100_000_000)
    assert combined.footprint_clearance(1.1,publishers=1,clearance=.45)['points_inside']==2
    stamp = combined.stamp
    rear.receive(cloud(stamp=2_000_000_000,xyz=[[-.6,0,.2],[-.62,0,.2]]),now=1.2)
    combined.refresh(1.2, 10_200_000_000)
    assert combined.stamp>stamp and combined.points[:,0].tolist()==pytest.approx([.8,.81,-.6,-.62])
    from collision_feedback import choose_collision_source
    streams={'front':front,'rear':rear}
    checked=[]
    assert choose_collision_source(streams,1.2,None,mode='both',check_publishers=checked.append)=='both'
    assert checked==['front','rear']
    with pytest.raises(ValueError,match='front'):
        choose_collision_source(streams,3.1,None,mode='both')
    assert combined.footprint_clearance(1.2,publishers=1,clearance=.45)['state']=='clear'
    assert combined.footprint_clearance(3.1,publishers=1)['state']=='unknown'


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('angle_limit', [45, 60.0])
def test_merged_scans_filter_elevation_from_each_lidar_before_xy_projection(sign, angle_limit):
    from receipt_feedback import CombinedCollisionCloud

    mount = np.eye(4)
    mount[:3, 3] = [1., .2, 1.]
    front, rear = [CollisionCloud(side, mount, None, max_elevation_deg=angle_limit) for side in ('front', 'rear')]
    expected = []
    for sensor, origin in ((front, np.zeros(3)), (rear, np.array([-.00707112, -.49288284, .084]))):
        rays = np.array([[r, 0., sign*r*np.tan(np.deg2rad(angle))]
                         for r, angle in ((.25, angle_limit-.1), (.26, angle_limit+.1))])
        xyz = rays + origin
        expected.append((xyz[0] + mount[:3, 3])[:2])
        sensor.receive(cloud(xyz=xyz), now=1., fusion=True)
    merged = CombinedCollisionCloud(front, rear)
    merged.refresh(1., 1_000_000_000)
    np.testing.assert_allclose(merged.points, expected, atol=1e-6)


def test_merged_filter_includes_radial_and_elevation_boundaries():
    import math
    from local_planner_core import obstacle_points
    radius = np.array([.399, .4, .401])
    xyz = np.column_stack((radius, np.zeros(3), radius * math.tan(math.radians(60.))))
    np.testing.assert_allclose(obstacle_points(xyz, np.eye(4), filter_steep_returns=True), xyz[1:, :2])


def test_merged_steep_return_cannot_supply_a_cluster_neighbor():
    front = CollisionCloud('front', np.eye(4), None, neighbor_radius_m=.05)
    front.receive(cloud(xyz=[[.41, 0., 1.52], [.41, 0., 1.54]]), now=1., fusion=True)
    assert not len(front.points)
    assert front.footprint_clearance(1., publishers=1)['state'] == 'unknown'


def test_dual_livox_uses_latest_acquisition_despite_bad_header_and_expires_replays():
    import struct
    from types import SimpleNamespace
    from receipt_feedback import CombinedCollisionCloud

    def packet(header, capture, x):
        msg = cloud(stamp=header, xyz=[[x, 0., .2]])
        msg.fields.append(SimpleNamespace(name='timestamp', offset=12, datatype=8, count=1))
        msg.data += struct.pack('<d', capture)
        msg.point_step = msg.row_step = 20
        return msg

    front, rear = [CollisionCloud(side, np.eye(4), None) for side in ('front', 'rear')]
    merged = CombinedCollisionCloud(front, rear)
    front.receive(packet(100, 1000., .8), now=1., fusion=True)
    for i, header in enumerate((999999999999, 999999999999, 0)):
        rear.receive(packet(header, 1000.+i, -.6-i*.1), now=1.+i*.1, fusion=True)
        merged.refresh(1.+i*.1, 500+i)
        assert merged.problem(1.+i*.1, None) is None
        assert merged.stamp == 500+i
        assert merged.points[:, 0] == pytest.approx([.8, -.6-i*.1])
    for capture in (1002., 1001.):
        rear.receive(packet(9000, capture, -.4), now=3., fusion=True)
        assert rear.received == 1.2 and rear.points[0, 0] == pytest.approx(-.8)
    front.receive(packet(101, 2000., .9), now=3.3, fusion=True)
    assert 'rear' in merged.problem(3.3, None)
    rear.receive(packet(0, 1003., -.7), now=3.4, fusion=True)
    merged.refresh(3.4, 800)
    assert merged.problem(3.4, None) is None
    assert merged.points[:, 0] == pytest.approx([.9, -.7])


def test_footprint_uses_latest_filtered_front_points():
    sample = CollisionCloud('front', np.eye(4), None)
    sample.receive(cloud(xyz=[[.1, 0, .2], [.42, 0, .2], [1., .1, .2]]), now=4.)
    report = sample.footprint_clearance(4.1, publishers=1)
    assert report['radius_m'] == .30
    assert report['state'] == 'clear'
    assert report['points_inside'] == 0
    assert report['nearest_xy_m'] == pytest.approx([.42, 0.])
    assert report['nearest_m'] == pytest.approx(.42)
    wider = sample.footprint_clearance(4.1, publishers=1, clearance=.45)
    assert (wider['radius_m'], wider['state'], wider['points_inside']) == (.45, 'inside_clearance', 1)
    assert report['scan_stamp_ns'] == '1000000000'
    # Use an exact double to exercise the inclusive boundary.
    sample.points = np.array([[.3, 0.]])
    assert sample.footprint_clearance(4.2, publishers=1)['state'] == 'inside_clearance'
    sample.receive(cloud(stamp=2000000000, xyz=[[.52, 0, .2]]), now=5.)
    assert sample.footprint_clearance(5., publishers=1)['state'] == 'clear'
    for now, publishers in [(7.1, 1), (5.1, 2), (5.1, 0)]:
        report = sample.footprint_clearance(now, publishers=publishers)
        assert report['state'] == 'unknown' and report['nearest_m'] is None


def test_no_scan_empty_filtered_scan_and_invalid_frame_are_unknown():
    sample = CollisionCloud('front', np.eye(4), None)
    assert sample.footprint_clearance(1., publishers=1)['state'] == 'unknown'
    sample.receive(cloud(xyz=[[.1, 0., .1]]), now=2.)
    assert sample.footprint_clearance(2., publishers=1)['state'] == 'unknown'
    sample.receive(cloud(stamp=2000000000), now=3.)
    sample.receive(cloud(stamp=3000000000, frame='wrong'), now=3.1)
    assert sample.footprint_clearance(3.1, publishers=1)['state'] == 'unknown'
