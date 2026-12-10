"""Independent stamped front/rear collision observations, with no ROS ownership."""
import math
import numpy as np
from local_planner_core import cloud_xyz, obstacle_points

MAX_CLOUD_AGE_S = 2.
MAX_CLOUD_AGE_NS = 2_000_000_000


class CollisionCloud:
    def __init__(self, side, mount, clock, *, neighbor_radius_m=0., cluster_min_points=2):
        self.side, self.mount, self.clock = side, mount, clock
        if not math.isfinite(neighbor_radius_m) or neighbor_radius_m < 0.:
            raise ValueError('LiDAR neighbor radius must be finite and nonnegative')
        self.neighbor_radius_m = neighbor_radius_m
        if type(cluster_min_points) is not int or not 2 <= cluster_min_points <= 16:
            raise ValueError('LiDAR cluster minimum must be an integer from 2 to 16')
        self.cluster_min_points = cluster_min_points
        self.stamp, self.received = 0, -math.inf
        self.fault, self.error = False, f'waiting for {side} cloud'
        self.points = np.empty((0, 2))

    def store_scan(self, message, stamp, now):
        points = obstacle_points(cloud_xyz(message), self.mount, neighbor_radius_m=self.neighbor_radius_m,
                                 cluster_min_points=self.cluster_min_points)
        self.points, self.stamp, self.received = points, stamp, now
        self.error = (f'{self.side}: no supported obstacle returns'
                      if self.neighbor_radius_m > 0 and not len(points) else '')

    def receive(self, message, *, now):
        try:
            if self.fault:
                raise ValueError('cloud clock fault latched; restart after checking timing')
            stamp = message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec
            if stamp <= self.stamp:
                self.fault = True
                raise ValueError('cloud timestamp did not advance')
            if message.header.frame_id != 'livox_frame':
                raise ValueError('unqualified cloud frame; expected livox_frame')
            problem = self.clock.reference_problem(now)
            if problem:
                raise ValueError(problem)
            if not -.1e9 <= self.clock.reference_stamp-stamp <= MAX_CLOUD_AGE_NS:
                raise ValueError('cloud timestamp stale/future relative to odometry')
            self.store_scan(message, stamp, now)
        except (ValueError, TypeError) as exc:
            self.error = f'{self.side}: {exc}'

    def problem(self, now, odom_stamp):
        if self.error:
            return self.error
        if self.fault or not 0 <= now-self.received <= MAX_CLOUD_AGE_S:
            return f'{self.side} cloud stale or clock fault'
        problem = self.clock.reference_problem(now)
        if problem:
            return f'{self.side}: {problem}'
        if not -.1e9 <= self.clock.reference_stamp-self.stamp <= MAX_CLOUD_AGE_NS:
            return f'{self.side} cloud source time is stale/future'
        if abs(odom_stamp-self.stamp) > MAX_CLOUD_AGE_NS:
            return f'{self.side} cloud and FAST-LIO pose are not time-aligned'
        return None


def choose_collision_source(streams, now, odom_stamp, *, check_publishers=None, mode='front'):
    """Choose only at a goal boundary; publisher ambiguity always fails closed."""
    if mode not in ('front', 'rear', 'auto', 'both'):
        raise ValueError('collision_lidar must be front, rear, auto or both')
    errors = []
    for side in (('front', 'rear') if mode in ('auto', 'both') else (mode,)):
        problem = streams[side].problem(now, odom_stamp)
        if problem:
            errors.append(problem)
            continue
        if check_publishers is not None:
            check_publishers(side)
        if mode != 'both':
            return side
    if mode == 'both' and not errors:
        return 'both'
    raise ValueError('No usable collision LiDAR: ' + '; '.join(errors))
