"""Independent stamped front/rear collision observations, with no ROS ownership."""
import math
import numpy as np
from local_planner_core import DEFAULT_LIDAR_MAX_ELEVATION_DEG, cloud_xyz, filter_obstacle_scan, rear_lidar_origin

MAX_CLOUD_AGE_S = 2.
MAX_CLOUD_AGE_NS = 2_000_000_000
ORIGIN_DTYPE = np.dtype([('raw_index', 'i4'), ('xyz', 'f4', 3), ('point_ns', 'f8'), ('scan', object)])


class CollisionCloud:
    def __init__(self, side, mount, clock, *, neighbor_radius_m=0., cluster_min_points=2,
                 nearby_display_radius_m=0., max_elevation_deg=DEFAULT_LIDAR_MAX_ELEVATION_DEG,
                 self_mask=None):
        self.side, self.mount, self.clock = side, mount, clock
        if type(max_elevation_deg) not in (int, float) or not 0 < max_elevation_deg < 90:
            raise ValueError('lidar_max_elevation_deg must be a number strictly between 0 and 90')
        self.max_elevation_deg = max_elevation_deg
        self.self_mask = self_mask
        self.lidar_origin = rear_lidar_origin() if side == 'rear' else (0., 0., 0.)
        if not math.isfinite(neighbor_radius_m) or neighbor_radius_m < 0.:
            raise ValueError('LiDAR neighbor radius must be finite and nonnegative')
        self.neighbor_radius_m = neighbor_radius_m
        if type(cluster_min_points) is not int or not 2 <= cluster_min_points <= 16:
            raise ValueError('LiDAR cluster minimum must be an integer from 2 to 16')
        self.cluster_min_points = cluster_min_points
        self.stamp, self.received = 0, -math.inf
        self.fault, self.error = False, f'waiting for {side} cloud'
        self.points = np.empty((0, 2))
        self.origins = np.empty(0, dtype=ORIGIN_DTYPE)
        self.nearby_display_radius_m = nearby_display_radius_m
        self.nearby_xyzrgb = np.empty((0, 4), dtype='<f4')

    def store_scan(self, message, stamp, now, *, filter_steep_returns=False, capture_ns=None):
        raw = cloud_xyz(message)
        base, distance, keep, indices = filter_obstacle_scan(
            raw, self.mount, neighbor_radius_m=self.neighbor_radius_m,
            cluster_min_points=self.cluster_min_points, filter_steep_returns=filter_steep_returns,
            lidar_origin=self.lidar_origin, sensor=self.side, max_elevation_deg=self.max_elevation_deg,
            self_mask=self.self_mask, capture_ns=capture_ns, return_indices=True)
        origins = np.empty(len(indices), dtype=ORIGIN_DTYPE)
        origins['raw_index'], origins['xyz'] = indices, raw[indices]
        origins['point_ns'] = np.nan
        fields = [f for f in message.fields if f.name == 'timestamp']
        if (len(fields) == 1 and fields[0].datatype == 8 and fields[0].count == 1
                and 0 <= fields[0].offset <= message.point_step - 8):
            stamps = np.ndarray((message.height, message.width),
                dtype='>f8' if message.is_bigendian else '<f8', buffer=message.data,
                offset=fields[0].offset, strides=(message.row_step, message.point_step))
            origins['point_ns'] = stamps.reshape(-1)[indices]
        self.scan_context = dict(sensor=self.side, frame=message.header.frame_id, scan_header_ns=stamp,
                                 scan_capture_ns=capture_ns, mount=self.mount, emitter=self.lidar_origin)
        origins['scan'].fill(self.scan_context)
        self.origins = origins
        points = base[keep, :2]
        if self.nearby_display_radius_m > 0.:
            near = distance <= self.nearby_display_radius_m
            xyzrgb = np.empty((np.count_nonzero(near), 4), dtype='<f4')
            xyzrgb[:, :3] = base[near]
            xyzrgb[:, 3].view('<u4')[:] = np.where(keep[near], 0xff9b25, 0x30d9fa)
            self.nearby_xyzrgb = xyzrgb
        self.points, self.stamp, self.received = points, stamp, now
        self.last_message = message
        self.error = (f'{self.side}: no supported obstacle returns'
                      if self.neighbor_radius_m > 0 and not len(points) else '')

    def origin_row(self, index):
        return self.origins[index]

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
