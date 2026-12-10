#include <slicer_navigation/wheel_speed_limit.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void near(double actual, double expected, const char* description) {
  if (std::abs(actual - expected) > 1e-9 || !std::isfinite(actual)) {
    throw std::runtime_error(description);
  }
}
}  // namespace

int main() {
  using slicer_navigation::wheelSpeedScale;
  constexpr double limit = .55;
  constexpr double arm = .32;
  near(wheelSpeedScale(.55, 0., limit, arm), 1., "preserve the requested straight cruise");
  near(wheelSpeedScale(.24, .8, limit, arm), 1., "preserve an attainable turn");
  near(wheelSpeedScale(0., 1., limit, arm), 1., "preserve an attainable in-place turn");
  near(wheelSpeedScale(0., 0., limit, arm), 1., "preserve a stop");
  near(wheelSpeedScale(.80, 0., limit, arm), .55 / .80, "bound over-limit straight speed");

  for (double v : {-.55, .55}) {
    for (double w : {-.7, .7}) {
      const double scale = wheelSpeedScale(v, w, limit, arm);
      const double shaped_v = v * scale;
      const double shaped_w = w * scale;
      near(std::max(std::abs(shaped_v - arm * shaped_w), std::abs(shaped_v + arm * shaped_w)),
           limit, "bound the faster side for either turn direction");
      near(shaped_w / shaped_v, w / v, "preserve the collision-checked curvature");
    }
  }
  constexpr double nominal_arm = .16, slip = .32;
  for (double v : {-.55, .55}) {
    for (double w : {-.25, .25, -.7, .7, -1., 1.}) {
      const double scale = wheelSpeedScale(v, w, limit, nominal_arm, slip);
      const double shaped_v = v * scale, shaped_w = w * scale;
      near(std::abs(shaped_v) + nominal_arm * std::abs(shaped_w) + slip * shaped_w * shaped_w,
           limit, "bound quadratic wheel envelope");
      near(shaped_w / shaped_v, w / v, "preserve quadratic curvature");
      if (std::abs(w) < .7 && w != 0.) {
        if (!(scale > wheelSpeedScale(v, w, limit, arm)))
          throw std::runtime_error("shallow turn should retain more speed");
      }
    }
  }
  if (wheelSpeedScale(.55, 1., limit, nominal_arm, slip) > wheelSpeedScale(.55, 1., limit, arm))
    throw std::runtime_error("retain full-turn reserve");
  std::cout << "Wheel limit preserves curvature and turn reserve\n";
}
