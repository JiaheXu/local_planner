#pragma once

namespace local_planner {
constexpr double kNormalSpeed = 0.15;
constexpr double kNormalYawRate = 0.20;
// Translational speed cap in m/s.
constexpr double speed_limit(double distance_m) {
  return distance_m <= 0.10 ? 0.10 : kNormalSpeed;
}
// Angular speed cap in rad/s for a signed shortest-angle error.
constexpr double yaw_speed_limit(double heading_error_rad) {
  return heading_error_rad >= -0.10 && heading_error_rad <= 0.10 ? 0.10 : kNormalYawRate;
}
}  // namespace local_planner
