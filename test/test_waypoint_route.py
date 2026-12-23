import json
import math
from pathlib import Path

import pytest

from waypoint_route import WaypointRoute, within_pose_tolerance


def test_handoff_requires_both_limits_and_wraps_heading():
    yaw = math.radians(10)
    target = (0., 0., 0.)
    assert within_pose_tolerance((.15, 0., yaw), target, .15, yaw)
    assert not within_pose_tolerance((.151, 0., 0.), target, .15, yaw)
    assert not within_pose_tolerance((0., 0., yaw + .001), target, .15, yaw)
    assert within_pose_tolerance((0., 0., math.pi-.05), (0., 0., -math.pi+.05), .15, yaw)


@pytest.mark.parametrize('start,end,step', [(0, -1, 1), (-1, 0, -1), (17, 9, -1), (6, 6, 1)])
def test_recorded_queue(start, end, step):
    data = json.loads((Path(__file__).resolve().parents[1]/'config/plane_test_waypoints.json').read_text())
    poses = [(*p['position'][:2], 2*math.atan2(*p['orientation_xyzw'][2:])) for p in data['poses']]
    start %= len(poses)
    end %= len(poses)
    route = WaypointRoute(poses, end)
    route.start(poses[start])
    for i in range(start, end + step, step):
        pose = poses[i]
        route.observe(pose)
        assert route.target_arc == route.arc[i]
        if i != end:
            route.advance(pose)
    assert route.final and route.sample(route.target_arc) == pytest.approx(poses[end])


def test_join_and_track_one_connected_leg_at_a_time():
    route = WaypointRoute([(0., 0., 3.), (.2, 0., -3.), (.2, .2, -2.)], 2)
    route.start((.08, -.10, 0.))
    assert route.joining
    assert route.sample(route.target_arc) == route.poses[0]
    assert route.remaining == pytest.approx(math.hypot(.08, .10) + .4)
    route.observe((.4, -.3, 0.))  # Still targeting the original entry after a detour.
    assert route.target_arc == route.arc[0]
    pose = (0., -.15, 0.)
    route.observe(pose)
    assert route.target_arc == route.arc[0]
    route.observe(route.poses[0])
    route.advance(route.poses[0])
    assert route.target_arc == route.arc[1]
    route.observe((.15, .31, 0.))
    assert route.target_arc == route.arc[1] and route.segment_index == 0
    assert route.remaining == pytest.approx(math.hypot(.05, .31) + .2)


@pytest.mark.parametrize('target,entry', [(0, 0), (2, 1)])
def test_equidistant_entry_prefers_shorter_remaining_route(target, entry):
    route = WaypointRoute([(0.,0.,0.), (.25,0.,0.), (.5,0.,0.)], target)
    route.start((.125, 0., 0.))
    assert route.target_arc == route.arc[entry]


def test_distant_entry_is_also_the_destination():
    route = WaypointRoute([(0.,0.,0.), (1.,0.,.4)], 1)
    route.start((1., -6., .2))
    assert route.final and not route.joining
    assert route.command_target((1., -6., .2)) == ((1., -3.5, .2), True)
    assert route.command_target((1., -1., .2)) == (route.poses[1], False)
    assert route.target_arc == route.arc[1]


def test_invalid_route():
    with pytest.raises(ValueError):
        WaypointRoute([(0,0,0), (0,0,1)], 1)
    with pytest.raises(ValueError):
        WaypointRoute([(0,0,0), (1,0,0)], 2)


@pytest.mark.parametrize('entry,end,expected', [(8, 13, [10, 11, 13]), (13, 8, [11, 10, 8]),
                                             (8, 11, [10, 11]), (11, 8, [11, 10, 8]),
                                             (12, 13, [13])])
def test_off_route_approach_preserves_crossed_intersections(entry, end, expected):
    poses = [(float(i), 0., 0.) for i in range(15)]
    route = WaypointRoute(poses, end-1)
    route.start((poses[entry-1][0], 2., 0.))
    assert [route.arc.index(s)+1 for s in route.pending] == expected


@pytest.mark.parametrize('distance,direct', [(.149999, False), (.15, False), (.150001, True)])
def test_selection_uses_starting_xy_distance_only(distance, direct):
    poses = [(0., 0., 0.), (1., 0., .5), (1., 1., 1.)]
    route = WaypointRoute(poses, 2)
    route.start((0., distance, math.pi))
    assert route.pending == ([route.end] if direct else route.arc)
    assert route.command_target((0., distance, math.pi)) == (poses[-1 if direct else 0], False)
    if direct:
        route.observe(poses[1])
        assert route.final and route.target_waypoint == 3 and route.direction == 0


def test_waypoint_8_to_7_final_turn_retains_pose_control():
    data = json.loads((Path(__file__).resolve().parents[1]/'config/plane_test_waypoints.json').read_text())
    poses = [(*p['position'][:2], 2*math.atan2(*p['orientation_xyzw'][2:])) for p in data['poses']]
    route = WaypointRoute(poses, 6)
    start, end = poses[7], poses[6]
    route.start(start)
    route.advance(start)
    midpoint = tuple((a+b)/2 for a,b in zip(start,end))
    route.observe((midpoint[0], midpoint[1]+.05, midpoint[2]))
    assert route.target_arc == route.arc[6] and route.segment_index == 6
    route.observe((end[0]-.02, end[1], end[2]-.678))
    assert route.final_pose_control
    route.observe((end[0]-.035, end[1], end[2]-.389))
    assert route.remaining == pytest.approx(.035)
    route.start(start)
    assert not route.final_pose_control


def test_final_alignment_uses_configured_position_tolerance():
    route = WaypointRoute([(0.,0.,0.), (1.,0.,1.)], 1, goal_position_tolerance=.015)
    route.start(route.poses[0])
    route.advance(route.poses[0])
    route.observe((.98,0.,0.))
    assert not route.final_pose_control
    route.observe((.99,0.,0.))
    assert route.final_pose_control


def test_corner_detour_keeps_final_waypoint_active():
    route = WaypointRoute([(0.,0.,0.), (.5,0.,0.), (.5,.5,0.)], 2)
    route.start(route.poses[0])
    route.advance(route.poses[0])
    pose = (.36, 0., 0.)
    route.observe(pose)
    route.advance(pose)
    route.observe((.43, .25, 0.))
    route.observe((.76, .52, 0.))
    assert route.command_target((.76, .52, 0.)) == (route.poses[2], False)
    assert route.final and not route.final_pose_control and route.segment_index == 1


@pytest.mark.parametrize('distance,cap', [(.10001,.15), (.10,.1), (.05,.1), (.03,0.)])
def test_dispatch_slowdown(distance, cap):
    from local_planner_core import limit_goal_velocity
    assert limit_goal_velocity((.2,0.), (0.,0.,0.), (distance,0.)) == pytest.approx((cap,0.))


def test_short_legs_keep_each_recorded_pose_including_entry():
    route = WaypointRoute([(0.,0.,0.), (.1,0.,0.), (.1,.1,.9)], 2)
    route.start((0.,0.,0.))
    for pose in route.poses[:-1]:
        assert not route.final
        assert route.command_target(pose) == (pose, False)
        route.advance(pose)
    assert route.final and route.command_target(route.poses[-1]) == (route.poses[-1], False)
