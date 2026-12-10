import numpy as np
import pytest

from receipt_feedback import CollisionCloud
from test_collision_feedback import cloud
from local_planner_core import collision_free


def test_front_neighbor_filter_uses_3d_before_xy_and_the_footprint_check():
    sample = CollisionCloud('front', np.eye(4), None, neighbor_radius_m=.05)
    # Same XY but separated in height: each near return is a singleton.
    sample.receive(cloud(xyz=[[.31, 0, .2], [.31, 0, .3], [.8, 0, .2], [.83, 0, .22]]), now=1.)
    np.testing.assert_allclose(sample.points, [[.8, 0], [.83, 0]], atol=1e-6)
    assert sample.footprint_clearance(1., publishers=1, clearance=.35)['state'] == 'clear'
    assert collision_free(0., 0., sample.points, clearance=.35)
    # A supported pair inside the same 0.35 m clearance still blocks motion.
    sample.receive(cloud(stamp=2_000_000_000, xyz=[[.31, 0, .2], [.32, 0, .22]]), now=2.)
    assert sample.footprint_clearance(2., publishers=1, clearance=.35)['points_inside'] == 2
    assert not collision_free(0., 0., sample.points, clearance=.35)


def test_cluster_minimum_removes_triple_and_preserves_thin_connected_obstacle():
    sample = CollisionCloud('front', np.eye(4), None, neighbor_radius_m=.05, cluster_min_points=6)
    triple = [[.31, 0, .2], [.32, 0, .2], [.33, 0, .2]]
    chain = [[.31, 0, z] for z in (.4, .44, .48, .52, .56, .60)]
    sample.receive(cloud(xyz=triple + chain), now=1.)
    np.testing.assert_allclose(sample.points, np.asarray(chain)[:, :2], atol=1e-6)
    assert sample.footprint_clearance(1., publishers=1, clearance=.35)['points_inside'] == 6
    sample.receive(cloud(stamp=2_000_000_000, xyz=triple), now=2.)
    assert sample.footprint_clearance(2., publishers=1)['state'] == 'unknown'


def test_all_singletons_replace_prior_cloud_and_report_unknown():
    sample = CollisionCloud('front', np.eye(4), None, neighbor_radius_m=.05)
    sample.receive(cloud(xyz=[[.31, 0, .2], [.32, 0, .2]]), now=1.)
    sample.receive(cloud(stamp=2_000_000_000, xyz=[[.31, 0, .2], [1., 0, .3]]), now=2.)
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
    front.receive(cloud(stamp=4_000_000_000,xyz=[[.8,0,.2],[.81,0,.2],[.31,0,.2]]),now=1.)
    combined.refresh(1., 10_000_000_000)
    assert combined.problem(1.,None)
    assert combined.points[:,0].tolist()==pytest.approx([.8,.81])
    rear.receive(cloud(stamp=1_000_000_000,xyz=[[-.31,0,.2],[-.32,0,.2],[.312,0,.2]]),now=1.1)
    combined.refresh(1.1, 10_100_000_000)
    assert combined.footprint_clearance(1.1,publishers=1,clearance=.35)['points_inside']==2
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
    assert combined.footprint_clearance(1.2,publishers=1,clearance=.35)['state']=='clear'
    assert combined.footprint_clearance(3.1,publishers=1)['state']=='unknown'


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
    sample.receive(cloud(xyz=[[.1, 0, .2], [.32, 0, .2], [1., .1, .2]]), now=4.)
    report = sample.footprint_clearance(4.1, publishers=1)
    assert report['radius_m'] == .30
    assert report['state'] == 'clear'
    assert report['points_inside'] == 0
    assert report['nearest_xy_m'] == pytest.approx([.32, 0.])
    assert report['nearest_m'] == pytest.approx(.32)
    wider = sample.footprint_clearance(4.1, publishers=1, clearance=.40)
    assert (wider['radius_m'], wider['state'], wider['points_inside']) == (.40, 'inside_clearance', 1)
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
