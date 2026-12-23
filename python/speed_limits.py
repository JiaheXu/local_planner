"""Normal navigation limits for translation (m/s) and yaw (rad/s)."""
NORMAL_SPEED = 0.15
NORMAL_YAW_RATE = 0.20


def speed_limit(distance_m):
    return 0.10 if distance_m <= 0.10 else NORMAL_SPEED


def yaw_speed_limit(heading_error_rad):
    return 0.10 if abs(heading_error_rad) <= 0.10 else NORMAL_YAW_RATE
