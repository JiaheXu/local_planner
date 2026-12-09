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
    combined.refresh(1.)
    assert combined.problem(1.,None)
    assert combined.points[:,0].tolist()==pytest.approx([.8,.81])
    rear.receive(cloud(stamp=1_000_000_000,xyz=[[-.31,0,.2],[-.32,0,.2],[.312,0,.2]]),now=1.1)
    combined.refresh(1.1)
    assert combined.footprint_clearance(1.1,publishers=1,clearance=.35)['points_inside']==2
    stamp = combined.stamp
    rear.receive(cloud(stamp=2_000_000_000,xyz=[[-.6,0,.2],[-.62,0,.2]]),now=1.2)
    combined.refresh(1.2)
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
