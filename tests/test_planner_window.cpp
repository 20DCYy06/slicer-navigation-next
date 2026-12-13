#include <slicer_navigation/planner_window.h>
#include <costmap_2d/cost_values.h>

#include <cassert>
#include <cmath>

int main() {
  using namespace costmap_2d;
  using slicer_navigation::copyPlannerWindow;
  Costmap2D full(900, 900, .05, -23.15, 7.42, NO_INFORMATION), window;
  full.setCost(290, 290, LETHAL_OBSTACLE);
  full.setCost(609, 609, INSCRIBED_INFLATED_OBSTACLE);
  full.setCost(450, 450, FREE_SPACE);
  copyPlannerWindow(full, window);
  assert(window.getSizeInCellsX() == 320 && window.getSizeInCellsY() == 320);
  assert(window.getResolution() == full.getResolution());
  assert(window.getCost(0, 0) == LETHAL_OBSTACLE);
  assert(window.getCost(319, 319) == INSCRIBED_INFLATED_OBSTACLE);
  assert(window.getCost(160, 160) == FREE_SPACE);
  assert(window.getCost(159, 160) == NO_INFORMATION);
  double x, y, wx, wy;
  full.mapToWorld(450, 450, x, y);
  full.updateOrigin(-22.62, 7.16);
  copyPlannerWindow(full, window);
  unsigned int mx, my;
  assert(window.worldToMap(x, y, mx, my));
  window.mapToWorld(mx, my, wx, wy);
  assert(std::abs(x - wx) < 1e-9 && std::abs(y - wy) < 1e-9);
  assert(window.getCost(mx, my) == FREE_SPACE);
  assert(window.getCost(160, 160) == NO_INFORMATION);
  assert(full.getSizeInCellsX() == 900 && full.getSizeInCellsY() == 900);
  Costmap2D small(80, 60, .10, 2., -1., LETHAL_OBSTACLE);
  copyPlannerWindow(small, window);
  assert(window.getSizeInCellsX() == 80 && window.getSizeInCellsY() == 60);
  assert(window.getCost(79, 59) == LETHAL_OBSTACLE);
}
