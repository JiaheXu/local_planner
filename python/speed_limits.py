"""Normal navigation limits for translation (m/s) and yaw (rad/s)."""
NORMAL_SPEED = 0.20


def speed_limit(distance_m):
    return 0.10 if distance_m <= 0.10 else NORMAL_SPEED
