#!/usr/bin/python3
"""Replay recorded chassis odometry through the global planner, entirely offline."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from waypoint_route import WaypointRoute, within_pose_tolerance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path, help='odometry CSV aligned to the route map (x,y,qx,qy,qz,qw)')
    parser.add_argument('--route', type=Path, default=ROOT/'config/plane_test_waypoints.json')
    parser.add_argument('--config', type=Path, default=ROOT/'config/astribot.yaml')
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    navigation = config['/**']['ros__parameters']
    routing = config['/astribot_global_planner']['ros__parameters']
    xy_tolerance = navigation['goal_position_tolerance_m']
    yaw_tolerance = navigation['goal_yaw_tolerance_rad']
    data = json.loads(args.route.read_text())
    if data['frame_id'] != 'map':
        raise ValueError('expected map waypoints')
    poses = []
    for waypoint in data['poses']:
        _, _, z, w = waypoint['orientation_xyzw']
        poses.append((*waypoint['position'][:2], 2*math.atan2(z, w)))
    samples = []
    with args.trajectory.open(newline='') as stream:
        for row in csv.DictReader(stream):
            x, y, qx, qy, qz, qw = (float(row[key]) for key in ('x','y','qx','qy','qz','qw'))
            yaw = math.atan2(2*(qw*qz + qx*qy), 1-2*(qy*qy + qz*qz))
            samples.append((x, y, yaw))
    if not samples:
        raise ValueError('no chassis odometry samples')
    # The saved route can be ordered either way relative to the bag.
    last = len(poses)-1
    forward = math.dist(samples[0][:2], poses[0][:2]) <= math.dist(samples[0][:2], poses[last][:2])
    for observations, index in ((samples, last if forward else 0), (samples[::-1], 0 if forward else last)):
        route = WaypointRoute(poses, index, goal_position_tolerance=xy_tolerance,
                              entry_radius=routing.get('route_entry_radius_m', .15), entry_step=routing['route_entry_step_m'])
        route.start(observations[0])
        reached = False
        target, temporary = route.command_target(observations[0])
        for obs in observations:
            route.observe(obs)
            if route.final and not temporary:
                if within_pose_tolerance(obs, target, xy_tolerance, yaw_tolerance):
                    reached = True
                    break
            elif within_pose_tolerance(obs, target, routing['waypoint_handoff_position_m'],
                                       routing['waypoint_handoff_yaw_rad']):
                if not temporary:
                    route.advance(obs)
                target, temporary = route.command_target(obs)
        xy_error = math.dist(obs[:2], poses[index][:2])
        yaw_error = abs(math.remainder(obs[2] - poses[index][2], math.tau))
        print(f'{len(observations)} odometry samples, target sphere {index+1}, direction {route.direction:+d}, '
              f'remaining distance {route.remaining:.3f} m, endpoint error {xy_error:.3f} m / {yaw_error:.3f} rad')
        if not reached or xy_error > xy_tolerance or yaw_error > yaw_tolerance:
            raise SystemExit('Recorded endpoint outside planner tolerance')


if __name__ == '__main__':
    main()
