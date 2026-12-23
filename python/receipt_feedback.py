"""PC testing: each validated sensor stream expires 2 s after local receipt.

Header clocks are never compared to each other or to the PC clock. Source stamps
are retained for diagnostics. Dual Livox fusion checks per-point acquisition time.
"""
import math
import struct
import numpy as np
from scipy.spatial import cKDTree
from navigation_feedback import NavigationFeedback as ReferenceNavigation
from navigation_feedback import validate_navigation as validate_reference
from collision_feedback import ORIGIN_DTYPE, CollisionCloud as ReferenceCloud
from local_planner_core import CLOUD_MPC_CLEARANCE_M, FRAME, world_path

MAX_AGE_S = 2.


class NavigationFeedback(ReferenceNavigation):
    def receive_reference(self, message, *, now):
        if self.clock_fault:
            return
        stamp = message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec
        if not math.isfinite(now) or (self.reference_received is not None and now < self.reference_received):
            self.clock_fault = True
            self.reference_error = 'odometry monotonic clock regressed/invalid'
            return
        if stamp <= 0 or (self.reference_stamp is not None and stamp <= self.reference_stamp):
            self.clock_fault = self.reference_stamp is not None and stamp < self.reference_stamp
            self.reference_error = 'non-advancing odometry timestamp'
            return
        self.reference_stamp, self.reference_received = stamp, now
        self.reference_error, self.reference_ready = None, True

    def reference_problem(self, now):
        if self.clock_fault or self.reference_error:
            return self.reference_error or 'odometry clock fault latched'
        if not self.reference_ready:
            return 'waiting for odometry'
        if not 0 <= now-self.reference_received <= MAX_AGE_S:
            return 'odometry not received within the last 2 s'
        return None

    def fields(self, now):
        result = super().fields(now)
        result['navigation_receipt_only'] = True
        return result


def validate_navigation(status):
    if status.get('navigation_receipt_only') is not True:
        return validate_reference(status)
    pose, age = status.get('position_navigation'), status.get('navigation_age_ms')
    if (pose is None or len(pose) != 3 or not all(math.isfinite(v) for v in pose)
            or type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= MAX_AGE_S*1000):
        raise ValueError('Missing/invalid/stale FAST-LIO navigation pose: '
                         + str(status.get('navigation_error') or 'requires receipt within 2 s'))
    return tuple(pose)


class FootprintClearance:
    def footprint_clearance(self, now, *, publishers, clearance=CLOUD_MPC_CLEARANCE_M):
        """Estimate current XY clearance using the entire filtered cloud."""
        reason = self.problem(now, None)
        if publishers != 1:
            reason = f'expected one {self.side} cloud publisher, found {publishers}'
        report = dict(state='unknown', source=self.side, frame_id=FRAME,
                      radius_m=clearance,
                      scan_stamp_ns=str(self.stamp) if self.stamp else None,
                      nearest_m=None, nearest_xy_m=None, points_inside=None)
        if reason or not len(self.points):
            return dict(report, reason=reason or 'no retained obstacle returns')
        distances = np.hypot(self.points[:, 0], self.points[:, 1])
        i = int(np.argmin(distances))
        inside = int(np.count_nonzero(distances <= clearance))
        return dict(report, state='inside_clearance' if inside else 'clear',
                    nearest_m=float(distances[i]), nearest_xy_m=self.points[i].tolist(),
                    points_inside=inside)

class CombinedCollisionCloud(FootprintClearance):
    """Latest filtered points from each sensor, already in the same chassis frame."""
    side = 'both'

    def __init__(self, front, rear):
        self.front, self.rear = front, rear
        self.points = np.empty((0, 2))
        self.stamp = 0
        self.received = -math.inf

    def problem(self, now, odom_stamp):
        return self.front.problem(now, odom_stamp) or self.rear.problem(now, odom_stamp)

    def refresh(self, now, fusion_stamp_ns):
        self.received = min(self.front.received, self.rear.received)
        usable = [s.points for s in (self.front, self.rear) if not s.problem(now, None)]
        self.points = np.concatenate(usable) if usable else np.empty((0, 2))
        self.stamp = max(self.stamp + 1, fusion_stamp_ns)


class ObstacleHistory(CombinedCollisionCloud):
    """Merged live scans and temporary or confirmed map-frame returns."""
    def __init__(self, front, rear, lifetime, cell_size, confirm_s=3., max_gap_s=.5):
        super().__init__(front, rear)
        self.lifetime, self.cell_size = lifetime, cell_size
        self.confirm_s, self.max_gap_s = confirm_s, max_gap_s
        self.clear()

    def clear(self):
        self.live = {}
        self.saved = np.empty((0, 2))
        self.saved_origins = np.empty(0, dtype=ORIGIN_DTYPE)
        self.view_origins = ()
        self.inserted = np.empty(0)
        self.seen_since = np.empty(0)
        self.last_seen = np.empty(0)
        self.confirmed = np.empty(0, dtype=bool)
        self.points = self.map_points = np.empty((0, 2))
        self.front_count = self.live_count = 0

    def problem(self, now, odom_stamp):
        return (super().problem(now, odom_stamp)
                or (None if len(self.live) == 2 else 'waiting for scans with fresh chassis odometry'))

    def expire(self, now):
        tracking = now - self.last_seen <= self.max_gap_s
        keep = self.confirmed | tracking | (now - self.inserted < self.lifetime)
        if not keep.all():
            self.inserted, self.saved = self.inserted[keep], self.saved[keep]
            self.saved_origins = self.saved_origins[keep]
            self.seen_since, self.last_seen = self.seen_since[keep], self.last_seen[keep]
            self.confirmed = self.confirmed[keep]

    def observe(self, scan, now, pose):
        """Only called for the emitting sensor, after acquisition and filtering checks."""
        if pose is None or scan.problem(now, None):
            self.live.pop(scan.side, None)
            return
        points = world_path(scan.points, pose)
        self.live[scan.side] = points
        self.expire(now)
        if not len(points):
            return
        # Match against fixed map positions so a moving return cannot drag its anchor.
        lo, hi = points.min(axis=0) - self.cell_size, points.max(axis=0) + self.cell_size
        local = np.flatnonzero(np.all((self.saved >= lo) & (self.saved <= hi), axis=1))
        new = np.arange(len(points))
        if len(local):
            distances, nearest = cKDTree(self.saved[local]).query(
                points, distance_upper_bound=np.nextafter(self.cell_size, np.inf))
            matched = distances <= self.cell_size
            seen = local[np.unique(nearest[matched])]
            interrupted = seen[now - self.last_seen[seen] > self.max_gap_s]
            self.seen_since[interrupted] = now
            self.last_seen[seen] = now
            self.confirmed[seen] |= now - self.seen_since[seen] > self.confirm_s
            new = np.flatnonzero(~matched)
        # Seed at most one new anchor per map cell per scan, retaining its source.
        cells = np.floor(points[new] / self.cell_size).astype(np.int64, order='C')
        _, indices = np.unique(cells.view(np.dtype((np.void, cells.itemsize * 2))).ravel(),
                               return_index=True)
        new = new[np.sort(indices)]
        if len(new):
            self.saved = np.concatenate((self.saved, points[new]))
            self.saved_origins = np.concatenate((self.saved_origins, scan.origins[new]))
            self.inserted = np.append(self.inserted, np.full(len(new), now))
            self.seen_since = np.append(self.seen_since, np.full(len(new), now))
            self.last_seen = np.append(self.last_seen, np.full(len(new), now))
            self.confirmed = np.append(self.confirmed, np.zeros(len(new), dtype=bool))

    def update_view(self, now, pose):
        self.expire(now)
        live = [self.live.get(s.side, np.empty((0, 2))) if not s.problem(now, None)
                else np.empty((0, 2)) for s in (self.front, self.rear)]
        self.front_count, self.live_count = len(live[0]), len(live[0]) + len(live[1])
        # Representatives from the two current scans are already present at full resolution.
        older = np.ones(len(self.inserted), dtype=bool)
        for scan, points in zip((self.front, self.rear), live):
            if len(points):
                older &= self.inserted != scan.received
        if pose is None:
            self.points = self.map_points = np.empty((0, 2))
            self.view_origins = ()
            return
        delta = self.saved - pose[:2]
        older &= np.einsum('ij,ij->i', delta, delta) <= 4.**2
        saved = self.saved[older]
        # Snapshot the same source rows as this view, including duplicate-cell selection and range culling.
        self.view_origins = (self.front.origins, self.rear.origins, self.saved_origins, np.flatnonzero(older))
        self.map_points = np.concatenate((*live, saved))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        self.points = (self.map_points - pose[:2]) @ np.array([[c, -s], [s, c]])

    def hit_source(self, index):
        if index >= self.live_count:
            return 'historical'
        return 'front' if index < self.front_count else 'rear'

    def origin_row(self, index):
        front, rear, saved, older = self.view_origins
        if index < self.front_count:
            return front[index]
        if index < self.live_count:
            return rear[index - self.front_count]
        return saved[older[index - self.live_count]]


def acquisition_time(message, header_stamp):
    """Return (first-point capture ns, True) for Livox and (header ns, False) for XYZ."""
    fields = [f for f in message.fields if f.name == 'timestamp']
    if fields:
        field = fields[0]
        if (len(fields) != 1 or field.datatype != 8 or field.count != 1
                or not 0 <= field.offset <= message.point_step - 8
                or len(message.data) < message.point_step):
            raise ValueError('invalid Livox point timestamp layout')
        first, = struct.unpack_from('>d' if message.is_bigendian else '<d',
                                    message.data, field.offset)
        if not math.isfinite(first) or first <= 0:
            raise ValueError('invalid Livox first-point acquisition time')
        return int(first), True
    return header_stamp, False


class CollisionCloud(FootprintClearance, ReferenceCloud):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.using_point_time = None
        self.last_capture_ns = 0

    def receive(self, message, *, now, fusion=False):
        try:
            if self.fault:
                raise ValueError('cloud clock fault latched; restart after checking timing')
            stamp = message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec
            if not math.isfinite(now) or now < self.received:
                self.fault = True
                raise ValueError('cloud monotonic clock regressed/invalid')
            if message.header.frame_id != 'livox_frame':
                raise ValueError('unqualified cloud frame; expected livox_frame')
            capture_ns = stamp
            if fusion:
                capture_ns, using_point_time = acquisition_time(message, stamp)
                if self.using_point_time is not None and self.using_point_time != using_point_time:
                    raise ValueError('cloud acquisition timestamp schema changed')
                if capture_ns <= self.last_capture_ns:
                    return False  # Replay or out-of-order scan cannot renew receipt freshness.
            elif stamp <= self.stamp:
                self.fault = True
                raise ValueError('cloud timestamp did not advance')
            self.store_scan(message, stamp, now, filter_steep_returns=fusion,
                            capture_ns=capture_ns if fusion and using_point_time else None)
            if fusion:
                self.last_capture_ns = capture_ns
                self.using_point_time = using_point_time
            return True
        except (ValueError, TypeError) as exc:
            self.error = f'{self.side}: {exc}'

    def problem(self, now, odom_stamp):
        if self.error:
            return self.error
        if self.fault or not 0 <= now-self.received <= MAX_AGE_S:
            return f'{self.side} cloud not received within the last 2 s or clock fault'
        return None
