#pragma once

#include <cmath>

namespace slicer_navigation {

inline double wheelSpeedScale(double forward, double yaw, double wheel_speed_limit, double turn_arm, double turn_slip = 0.) {
  // Nominal differential wheel speed plus measured-turn reserve.
  const double linear = std::abs(forward) + turn_arm * std::abs(yaw);
  const double quadratic = turn_slip * yaw * yaw;
  if (linear + quadratic <= wheel_speed_limit) return 1.;
  // Radial intersection with the convex envelope keeps the sampled curvature.
  return 2. * wheel_speed_limit /
      (linear + std::sqrt(linear * linear + 4. * quadratic * wheel_speed_limit));
}

}  // namespace slicer_navigation
