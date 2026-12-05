#pragma once

#include <cmath>

namespace slicer_navigation {

inline double wheelSpeedScale(double forward, double yaw, double wheel_speed_limit, double turn_arm) {
  // max(|forward - turn|, |forward + turn|) over the two sides.
  const double peak = std::abs(forward) + turn_arm * std::abs(yaw);
  return peak > wheel_speed_limit ? wheel_speed_limit / peak : 1.;
}

}  // namespace slicer_navigation
