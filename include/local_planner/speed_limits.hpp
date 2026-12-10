#pragma once

namespace local_planner {
constexpr double kNormalSpeed = 0.20;
// Translation in m/s and yaw in rad/s use the same two numerical limits.
constexpr double speed_limit(double distance_m) {
  return distance_m <= 0.10 ? 0.10 : kNormalSpeed;
}
}  // namespace local_planner
