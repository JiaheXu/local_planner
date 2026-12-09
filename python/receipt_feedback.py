"""PC testing: each validated sensor stream expires 2 s after local receipt.

Header clocks are never compared to each other or to the PC clock. Source stamps
remain unchanged and must advance for sensor replay checks.
"""
import math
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

    def refresh(self, now):
        self.received = min(self.front.received, self.rear.received)
        usable = [s.points for s in (self.front, self.rear) if not s.problem(now, None)]
        self.points = np.concatenate(usable) if usable else np.empty((0, 2))
        # Identify every revision, even if the other sensor's timestamp is newer.
        self.stamp = max(self.stamp + 1, self.front.stamp, self.rear.stamp)


class CollisionCloud(FootprintClearance, ReferenceCloud):
    def receive(self, message, *, now):
        try:
            if self.fault:
                raise ValueError('cloud clock fault latched; restart after checking timing')
            stamp = message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec
            if stamp <= self.stamp:
                self.fault = True
                raise ValueError('cloud timestamp did not advance')
            if not math.isfinite(now) or now < self.received:
                self.fault = True
                raise ValueError('cloud monotonic clock regressed/invalid')
            if message.header.frame_id != 'livox_frame':
                raise ValueError('unqualified cloud frame; expected livox_frame')
            self.store_scan(message, stamp, now)
        except (ValueError, TypeError) as exc:
            self.error = f'{self.side}: {exc}'

    def problem(self, now, odom_stamp):
        if self.error:
            return self.error
        if self.fault or not 0 <= now-self.received <= MAX_AGE_S:
            return f'{self.side} cloud not received within the last 2 s or clock fault'
        return None
