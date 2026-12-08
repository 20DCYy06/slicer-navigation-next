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
  std::cout << "Wheel limit preserves straight cruise and constrains turns in both directions\n";
}
