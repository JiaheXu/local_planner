"""Closed-loop Astribot route simulation with a static map and shadow Twist feedback."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from local_planner_interfaces.action import FollowWaypointRoute, NavigateLocalGoal
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'python'))
from goal_action_server import ACTION_NAME, ROUTE_ACTION_NAME, tracking_pose
from local_planner_core import OBSTACLE_MIN_Z_M, OBSTACLE_MAX_Z_M, front_mount, rear_cloud_mount
from local_planner_node import ODOM, FRONT, REAR, PREFIX
from orin_basic_coordinator import BasicPlanner
from orin_goal_coordinator import GoalCoordinator


def read_xyz(path):
    """Load binary, unorganized, scalar float32 PCDs, including FAST-LIO XYZI."""
    header = {}
    with path.open('rb') as stream:
        for line in stream:
            fields = line.decode('ascii').strip().split()
            if fields and not fields[0].startswith('#'):
                header[fields[0]] = fields[1:]
            if fields == ['DATA', 'binary']:
                break
        names = header['FIELDS']
        if (header.get('DATA') != ['binary'] or header['SIZE'] != ['4']*len(names)
                or header['TYPE'] != ['F']*len(names) or header['COUNT'] != ['1']*len(names)):
            raise ValueError('expected binary float32 PCD with scalar fields')
        data = np.frombuffer(stream.read(), '<f4').reshape(int(header['POINTS'][0]), len(names))
    xyz = data[:, [names.index(k) for k in 'xyz']]
    return xyz[np.isfinite(xyz).all(axis=1)].astype(float)


def segment_distances(point, starts, deltas):
    t = np.clip(((point-starts)*deltas).sum(axis=1)/(deltas*deltas).sum(axis=1), 0., 1.)
    return np.linalg.norm(point-starts-t[:, None]*deltas, axis=1)


class Chassis:
    def __init__(self, pose):
        self.pose = np.array(pose)
        self.velocity = (0., 0., 0.)
        self.last = self.receipt = time.monotonic()

    def integrate(self):
        now = time.monotonic()
        dt = max(0., min(now, self.receipt+.2)-self.last)
        self.last = now
        vx, vy, omega = self.velocity
        turn = omega*dt
        distance_factor = dt*np.sinc(turn/(2*math.pi))
        heading = self.pose[2]+turn/2
        c, s = math.cos(heading), math.sin(heading)
        self.pose += (distance_factor*(c*vx-s*vy), distance_factor*(s*vx+c*vy), turn)

    def command(self, msg):
        self.integrate()
        self.receipt = self.last
        self.velocity = (msg.linear.x, msg.linear.y, msg.angular.z)


def simulate(args):
    xyz = read_xyz(args.pcd)
    if args.projected:
        # This capture already passed the live height filter and was flattened for RViz.
        if np.any(xyz[:, 2] != 0):
            raise ValueError('--projected requires a flattened obstacle PCD')
        xyz[:, 2] = .30
    obstacles = xyz[(xyz[:, 2] >= OBSTACLE_MIN_Z_M) & (xyz[:, 2] <= OBSTACLE_MAX_Z_M), :2]
    if len(obstacles) == 0:
        raise ValueError('no PCD returns in the chassis collision height band')
    data = json.loads((ROOT/'config/plane_test_waypoints.json').read_text())
    poses = np.array([(*w['position'][:2], 2*math.atan2(*w['orientation_xyzw'][2:])) for w in data['poses']])
    goal_index = 0 if args.reverse else len(poses)-1
    chassis = Chassis(poses[-1 if args.reverse else 0])
    xy = poses[:, :2]
    deltas = np.diff(xy, axis=0)
    params = yaml.safe_load((ROOT/'config/astribot.yaml').read_text())
    settings = params['/**']['ros__parameters'] | params['/astribot_orin_planner']['ros__parameters']
    rclpy.init(args=['--ros-args', '--params-file', str(ROOT/'config/astribot.yaml')])
    settings['embedded_mpc'] = True
    if args.cost_weight is not None:
        settings['route_obstacle_cost_weight'] = args.cost_weight
    planner = BasicPlanner(parameter_overrides=[Parameter(k, value=v) for k,v in settings.items()])
    coordinator = GoalCoordinator()
    probe = rclpy.create_node('pcd_chassis_simulation')
    executor = SingleThreadedExecutor()
    for node in (probe, planner, coordinator):
        executor.add_node(node)
    client = (ActionClient(probe, NavigateLocalGoal, ACTION_NAME) if args.direct
              else ActionClient(probe, FollowWaypointRoute, ROUTE_ACTION_NAME))
    odom = probe.create_publisher(Odometry, ODOM, qos_profile_sensor_data)
    scanners = [(probe.create_publisher(PointCloud2, topic, qos_profile_sensor_data), mount)
                for topic, mount in [(FRONT, front_mount()), (REAR, rear_cloud_mount())]]
    probe.create_subscription(Twist, PREFIX+'/cmd_vel_shadow', chassis.command, 1)
    fields = [PointField(name=n, offset=4*i, datatype=7, count=1) for i,n in enumerate('xyz')]
    trace = []
    started = None

    def sensors():
        chassis.integrate()
        x, y, yaw = chassis.pose
        stamp = probe.get_clock().now().to_msg()
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'map', 'astribot_viz_chassis'
        msg.header.stamp = stamp
        msg.pose.pose = tracking_pose(chassis.pose, stamp).pose
        odom.publish(msg)
        # Ideal 360-degree visibility with disjoint front and rear hemispheres.
        c, s = math.cos(yaw), math.sin(yaw)
        base = xyz.copy()
        base[:, :2] = (xyz[:, :2] - [x, y]) @ [[c, -s], [s, c]]
        base = base[np.linalg.norm(base[:, :2], axis=1) <= 4.]
        for (pub, mount), mask in zip(scanners, (base[:,0] >= 0., base[:,0] < 0.)):
            raw = ((base[mask]-mount[:3,3]) @ mount[:3,:3]).astype('<f4')
            scan = PointCloud2(height=1, width=len(raw), point_step=12, row_step=len(raw)*12)
            scan.header.frame_id, scan.header.stamp = 'livox_frame', stamp
            scan.fields = fields
            scan.data = raw.tobytes()
            pub.publish(scan)
        if started is not None:
            trace.append((time.monotonic()-started, x, y, yaw, *chassis.velocity,
                          segment_distances(chassis.pose[:2], xy[:-1], deltas).min(),
                          np.linalg.norm(obstacles-chassis.pose[:2], axis=1).min(),
                          len(planner.points)))

    probe.create_timer(.10, sensors)
    def wait_for(condition, seconds):
        deadline = time.monotonic()+seconds
        while not condition():
            if time.monotonic() > deadline:
                raise RuntimeError(f'simulation wait failed: {planner.session.reason}')
            executor.spin_once(timeout_sec=.01)
    try:
        wait_for(lambda: client.server_is_ready() and planner.nav.pose is not None and
                 all(len(planner.collision_inputs[side].points) for side in ('front','rear')), 10.)
        assert planner.embedded_solver and planner.count_publishers(PREFIX+'/mpc_result') == 0
        assert not planner.dispatch and planner.collision_lidar == 'both' and planner.collision_checks_enabled
        assert planner.count_publishers('/cmd_vel') == 0
        started = time.monotonic()
        sensors()
        stamp = probe.get_clock().now().to_msg()
        if args.direct:
            req = NavigateLocalGoal.Goal(pose=tracking_pose(poses[goal_index], stamp))
        else:
            req = FollowWaypointRoute.Goal(poses=[tracking_pose(p, stamp) for p in poses], target_index=goal_index)
        sent = client.send_goal_async(req)
        wait_for(sent.done, 5.)
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError('simulation goal rejected')
        result = handle.get_result_async()
        deadline = started + args.seconds
        wait_for(lambda: result.done() or time.monotonic() >= deadline, args.seconds+1.)
        timed_out = not result.done()
        reason = planner.session.reason if timed_out else result.result().result.message
        if timed_out:
            # Preserve the planner's state before canceling the simulation request.
            canceled = handle.cancel_goal_async()
            wait_for(canceled.done, 3.)
            wait_for(result.done, 3.)
        wait_for(lambda: chassis.velocity == (0., 0., 0.), 2.)
        sensors()
        samples = np.array(trace)
        # Independent minimum distance along every sampled XY chord, against all
        # height-eligible map returns, including those rejected by the LiDAR filter.
        clearance = samples[:,8].min()
        for a,b in zip(samples[:-1,1:3], samples[1:,1:3]):
            delta = b-a
            if delta@delta > 0.:
                t = np.clip(np.einsum('ij,j->i', obstacles-a,delta)/(delta@delta), 0., 1.)
                clearance = min(clearance, np.linalg.norm(obstacles-a-t[:,None]*delta, axis=1).min())
        endpoint = poses[goal_index]
        outcome = result.result()
        report = dict(map=args.pcd.name, direction='reverse' if args.reverse else 'forward',
                      success=outcome.status == GoalStatus.STATUS_SUCCEEDED and outcome.result.success,
                      reason=reason, timed_out=timed_out, duration_s=trace[-1][0],
                      cost_weight=settings['route_obstacle_cost_weight'] if args.cost_weight is None else args.cost_weight,
                      final_x_m=chassis.pose[0], final_y_m=chassis.pose[1],
                      endpoint_xy_m=math.dist(chassis.pose[:2],endpoint[:2]),
                      endpoint_yaw_rad=abs(math.remainder(chassis.pose[2]-endpoint[2], math.tau)),
                      max_cross_track_m=samples[:,7].max(), min_center_distance_m=clearance,
                      clearance_required_m=planner.chassis_clearance_m,
                      min_margin_m=clearance-planner.chassis_clearance_m, map_points=len(xyz),
                      height_eligible_points=len(obstacles), max_speed_m_s=np.linalg.norm(samples[:,4:6], axis=1).max())
        args.output.mkdir(parents=True, exist_ok=True)
        report['mode'] = 'direct' if args.direct else 'route'
        base = args.output/(args.pcd.stem+'_'+report['direction']+('_direct' if args.direct else ''))
        with base.with_suffix('.csv').open('w') as out:
            writer=csv.writer(out)
            writer.writerow(('time_s','x','y','yaw','vx','vy','wz','cross_track_m','center_distance_m','planner_points'))
            writer.writerows(trace)
        base.with_suffix('.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report), flush=True)
        return (report['success'] and report['min_margin_m'] > 0
                and report['endpoint_xy_m'] <= settings['goal_position_tolerance_m']
                and report['endpoint_yaw_rad'] <= settings['goal_yaw_tolerance_rad'])
    finally:
        coordinator.navigation.close()
        executor.shutdown()
        for node in (probe, coordinator, planner):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('--projected', action='store_true', help='input is the filtered 2D obstacle display')
    parser.add_argument('--seconds', type=float, default=180., help='observation limit for each route')
    parser.add_argument('--cost-weight', type=float, help='simulation-only soft obstacle penalty override')
    parser.add_argument('--reverse', action='store_true')
    parser.add_argument('--direct', action='store_true', help='send only the endpoint as a 2D goal')
    parser.add_argument('--output', type=Path, default=ROOT/'outputs/plane-test-simulation')
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') not in ('220','221'):
        parser.error('Use ROS_LOCALHOST_ONLY=1 and isolated ROS_DOMAIN_ID 220 or 221')
    raise SystemExit(0 if simulate(parser.parse_args()) else 1)
