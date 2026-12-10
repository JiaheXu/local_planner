"""PC testing: each validated sensor stream expires 2 s after local receipt.

Header clocks are never compared to each other or to the PC clock. Source stamps
are retained for diagnostics. Dual Livox fusion checks per-point acquisition time.
"""
import math
import struct
import numpy as np
from navigation_feedback import NavigationFeedback as ReferenceNavigation
from navigation_feedback import validate_navigation as validate_reference
from collision_feedback import CollisionCloud as ReferenceCloud
from local_planner_core import CLOUD_MPC_CLEARANCE_M, FRAME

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
            self.store_scan(message, stamp, now)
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
