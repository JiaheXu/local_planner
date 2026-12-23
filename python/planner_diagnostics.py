"""Read-only terminal diagnostics; never changes control or publishes commands."""
import math
import time


def number(value, unit='', digits=0):
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return 'n/a'
    return f'{value:.{digits}f}{unit}'


def vector(value):
    if value is None:
        return 'n/a'
    x, y, yaw = (number(v, digits=1) for v in value)
    return f'[{x} {y}, {yaw}]'


class PlannerDiagnostics:
    def __init__(self, write):
        self.write = write
        self.last_time = -math.inf
        self.last_state = None

    def emit(self, now, *, status, owner, nav, goal, lidar_age_ms, owner_age_ms):
        target = tuple(goal) if goal is not None else None
        key = (target, status.get('active'), status.get('phase'), status.get('reason'),
               owner.get('armed'), owner.get('mode'), owner.get('selected_source'),
               nav.get('navigation_error'))
        if key == self.last_state and now-self.last_time < 1.:
            return
        self.last_time, self.last_state = now, key
        phase = status.get('phase', 'idle')
        reason = status.get('reason') or phase
        if target is not None:
            x, y = target
            description = f'have a goal x:{x:.3f} y:{y:.3f} (map, m)'
        else:
            description = 'idle; waiting for next goal'
        if status.get('active'):
            description += f'; {phase}' if reason == phase else f'; {phase}; {reason}'
            if status.get('collision_hit'):
                description += f"; holding zero velocity; {status['collision_hit']}"
            if status.get('goal_distance_m') is not None:
                description += (f"; distance={number(status['goal_distance_m'], ' m', 3)}"
                                f"; yaw_error={number(status.get('goal_yaw_error_rad'), ' rad', 3)}")
        elif nav.get('navigation_error'):
            description += f"; {nav['navigation_error']}"
        elif (status.get('dispatch', True) and status.get('owner_status_required', True)
              and owner.get('armed') is not True):
            description += f"; base disabled ({owner.get('reason', 'waiting for owner')})"
        elif target is not None:
            description += '; waiting for navigation'
        # Keep even multiline errors on a single terminal line.
        description = ' '.join(description.split())
        self.write(f"[{time.strftime('%H-%M:%S')}]: cmd_vel:{vector(status.get('command'))} "
                   f"status: {description}")
