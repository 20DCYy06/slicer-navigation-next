#include "geometry.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace {

using namespace se2;

constexpr double pi = 3.14159265358979323846;
constexpr Footprint footprint{-0.175, 0.105, -0.180, 0.180};

void check(bool condition, const char* description) {
    if (!condition) {
        std::cerr << description << '\n';
        std::exit(1);
    }
}

Grid clearMap() {
    return {100, 100, 0.02, -1.0, -1.0, std::vector<char>(10000, '.')};
}

void setCell(Grid& map, double x, double y, char state) {
    const int col = static_cast<int>(std::floor((x - map.x0) / map.resolution));
    const int row = static_cast<int>(std::floor((y - map.y0) / map.resolution));
    map.cells[row * map.width + col] = state;
}

void checkArcEndpoint() {
    const Pose endpoint = advance({0.0, 0.0, 0.0}, {-pi / 2, pi / 2});
    check(std::hypot(endpoint.x + 1.0, endpoint.y + 1.0) < 1e-12 &&
              std::abs(endpoint.yaw - pi / 2) < 1e-12,
          "reverse arc must reach its continuous differential-drive endpoint");
}

void checkCellAreaAndAsymmetry() {
    Grid map = clearMap();
    setCell(map, 0.13, 0.01, '#');
    const Collision collision(map, footprint);
    check(collision.poseFree({0.0, 0.0, 0.0}),
          "a cell within the circumscribed radius can clear the front bumper");
    check(std::abs(collision.clearance({0.0, 0.0, 0.0}, 0.2) - 0.015) < 1e-12,
          "face clearance must use actual occupied area");
    check(!collision.poseFree({0.015, 0.0, 0.0}),
          "touching the full extent of an occupied cell must collide");
    check(!collision.poseFree({0.0, 0.0, pi}),
          "the same cell must collide with the longer rear bumper");
}

void checkGlobalBoundaryAndUnknown() {
    Grid map = clearMap();
    setCell(map, 0.01, 0.01, '?');
    const Collision cautious(map, footprint);
    const Collision exploratory(map, footprint, false);
    check(!cautious.poseFree({0.0, 0.0, 0.0}), "strict geometry must block unknown");
    check(exploratory.poseFree({0.0, 0.0, 0.0}), "unknown policy must be explicit");
    check(!exploratory.poseFree({0.895, 0.0, 0.0}),
          "touching the exterior of the supplied grid must collide");
}

void checkSpinFullSweep() {
    Grid map = clearMap();
    setCell(map, -0.25, 0.01, '#');
    const Collision collision(map, footprint);
    const Pose from{0, 0, 0};
    const Motion spin{0, pi / 2};
    check(collision.poseFree(from) && collision.poseFree(advance(from, spin)),
          "spin test requires both endpoints to be free");
    check(!collision.sweepFree(from, spin),
          "a rear corner must collide with a cell between spin endpoints");
    check(collision.sweepClearance(from, spin, 0.2) == 0.0,
          "a continuous collision must yield zero sweep clearance");
}

void checkOffsetTurnFullSweep() {
    Grid map = clearMap();
    setCell(map, 0.27, 0.09, '#');
    const Collision collision(map, footprint);
    const Pose from{0, 0, 0};
    const Motion arc{0.7, pi / 2};
    check(collision.poseFree(from) && collision.poseFree(advance(from, arc)),
          "moving arc test requires both endpoints to be free");
    check(!collision.sweepFree(from, arc), "an occupied cell must block the interior of an arc");
}

void checkTrackingWall() {
    Grid map = clearMap();
    for (double x = -0.9; x < 0.91; x += 0.02) {
        setCell(map, x, 0.21, '#');
    }
    const Collision collision(map, footprint);
    const Pose from{-0.5, 0, 0};
    const Motion line{1, 0};
    check(collision.sweepFree(from, line),
          "the full straight sweep must fit beside a wall 2 cm from the body");
    check(std::abs(collision.sweepClearance(from, line, 0.2) - 0.02) < 1e-12,
          "a straight sweep can give exact wall clearance");
}

void checkMeasuredCloseSpinClearance() {
    Grid map = clearMap();
    map.x0 -= 0.002;
    map.y0 -= 0.002;
    setCell(map, 0.19, 0.19, '#');
    const Collision collision(map, footprint);
    const Pose from{0, 0, 0};
    const Motion spin{0, pi};
    const double radial_gap = std::hypot(0.178, 0.178) - std::hypot(0.175, 0.18);
    check(collision.sweepFree(from, spin), "the rear corner must clear the occupied cell");
    const double bound = collision.sweepClearance(from, spin, 0.2);
    check(bound > 0 && bound <= radial_gap + 1e-12,
          "a certified close spin should report a positive conservative clearance");
}

}  // namespace

int main() {
    checkArcEndpoint();
    checkCellAreaAndAsymmetry();
    checkGlobalBoundaryAndUnknown();
    checkSpinFullSweep();
    checkOffsetTurnFullSweep();
    checkTrackingWall();
    checkMeasuredCloseSpinClearance();
    std::cout << "Continuous footprint geometry checks passed\n";
}
