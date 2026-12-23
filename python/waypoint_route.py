"""Ordered waypoint targets and remaining route distance in map coordinates."""
from bisect import bisect_left, bisect_right
import math

SHELF_INTERSECTION = 10
TABLE_INTERSECTION = 11
INTERSECTIONS = (SHELF_INTERSECTION, TABLE_INTERSECTION)


def within_pose_tolerance(pose, target, position_tolerance, yaw_tolerance):
    return (math.dist(pose[:2], target[:2]) <= position_tolerance
            and abs(math.remainder(target[2] - pose[2], math.tau)) <= yaw_tolerance)


class WaypointRoute:
    def __init__(self, poses, target_index, *, entry_radius=.15, entry_step=2.5,
                 goal_position_tolerance=.03):
        self.goal_position_tolerance = goal_position_tolerance
        self.entry_radius = entry_radius
        self.entry_step = entry_step
        self.poses = tuple(tuple(pose) for pose in poses)
        if not 0 <= target_index < len(self.poses) or len(self.poses) < 2:
            raise ValueError('route needs at least two poses and a valid target index')
        if any(len(p) != 3 or not all(map(math.isfinite, p)) for p in self.poses):
            raise ValueError('invalid planar waypoint')
        self.arc = [0.]
        for a, b in zip(self.poses, self.poses[1:]):
            length = math.dist(a[:2], b[:2])
            if length < 1e-8 or not math.isfinite(self.arc[-1] + length):
                raise ValueError('invalid route segment length')
            self.arc.append(self.arc[-1] + length)
        self.end = self.arc[target_index]
        self.target_distance = 0.
        self.direction = 0
        self.joining = False
        self.pending = []
        self.index = 0
        self.final_pose_control = False

    def segment(self, s):
        return min(len(self.poses) - 2, bisect_right(self.arc, s) - 1)

    def sample(self, s):
        i = self.segment(s)
        t = (s - self.arc[i]) / (self.arc[i+1] - self.arc[i])
        x, y, yaw = self.poses[i]
        nx, ny, nyaw = self.poses[i+1]
        return (x + t*(nx-x), y + t*(ny-y),
                math.remainder(yaw + t*math.remainder(nyaw-yaw, math.tau), math.tau))

    def start(self, pose):
        entry = min(range(len(self.poses)), key=lambda i: (
            math.dist(pose[:2], self.poses[i][:2]), abs(self.end - self.arc[i])))
        s = self.arc[entry]
        self.direction = 1 if self.end >= s else -1
        lo, hi = sorted((s, self.end))
        if math.dist(pose[:2], self.poses[entry][:2]) <= self.entry_radius:
            ordered = self.arc if self.direction > 0 else reversed(self.arc)
            self.pending = [arc for arc in ordered if lo <= arc <= hi]
        else:
            # Off-route approaches still visit each crossed station entrance in order.
            gates = [self.arc[n-1] for n in INTERSECTIONS if n <= len(self.arc)
                     and lo <= self.arc[n-1] <= hi and self.arc[n-1] != self.end]
            self.pending = gates[::self.direction] + [self.end]
            if not gates:
                self.direction = 0
        self.index = 0
        self.final_pose_control = False
        self.observe(pose)

    @property
    def target_arc(self):
        return self.pending[self.index]

    @property
    def target_waypoint(self):
        """One-based number in the original pose list, including on reverse trips."""
        return bisect_left(self.arc, self.target_arc) + 1

    @property
    def remaining(self):
        return self.target_distance + abs(self.end - self.target_arc)

    @property
    def segment_index(self):
        previous = self.pending[max(0, self.index - 1)]
        return self.segment(min(previous, self.target_arc))

    def command_target(self, pose):
        target = self.sample(self.target_arc)
        distance = math.dist(pose[:2], target[:2])
        if self.index == 0 and distance > self.entry_step:
            scale = self.entry_step / distance
            return (pose[0] + scale*(target[0]-pose[0]),
                    pose[1] + scale*(target[1]-pose[1]), pose[2]), True
        return target, False

    @property
    def final(self):
        return self.index == len(self.pending) - 1

    def observe(self, pose):
        """Update feedback from the chassis pose to the currently commanded waypoint."""
        self.target_distance = math.dist(pose[:2], self.sample(self.target_arc)[:2])
        near = self.target_distance <= self.goal_position_tolerance
        if self.final and near:
            self.final_pose_control = True
        self.joining = self.direction != 0 and self.index == 0 and not near and not self.final_pose_control

    def advance(self, pose):
        self.index += 1
        self.observe(pose)
