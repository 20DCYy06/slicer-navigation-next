#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/cost_values.h>

namespace slicer_navigation {

inline void buildPlanningClearanceMap(const costmap_2d::Costmap2D& source,
                                      costmap_2d::Costmap2D& planning, double radius) {
  const unsigned subdivisions = source.getResolution() > .05 + 1e-6 ? 2 : 1;
  const double step = source.getResolution() / subdivisions;
  const unsigned width = source.getSizeInCellsX(), height = source.getSizeInCellsY();
  const unsigned columns = width * subdivisions, rows = height * subdivisions;
  if (planning.getSizeInCellsX() != columns || planning.getSizeInCellsY() != rows ||
      planning.getResolution() != step || planning.getOriginX() != source.getOriginX() ||
      planning.getOriginY() != source.getOriginY()) {
    planning.resizeMap(columns, rows, step, source.getOriginX(), source.getOriginY());
  }
  const auto* original = source.getCharMap();
  auto* cells = planning.getCharMap();
  for (unsigned y = 0; y < height; ++y) {
    auto* row = cells + y * subdivisions * columns;
    for (unsigned x = 0; x < width; ++x) {
      std::fill_n(row + x * subdivisions, subdivisions, original[y * width + x]);
    }
    for (unsigned extra = 1; extra < subdivisions; ++extra) {
      std::copy_n(row, columns, row + extra * columns);
    }
  }

  // Old Navfn places integer nodes at the grid corner. Use geometric distance
  // from that point to each original lethal square, including its entire area.
  // With this margin, even a diagonal segment between two admitted integer
  // nodes clears the disk: the nearer endpoint is at most half a diagonal
  // along the segment from the projection of any obstacle point.
  // Fractional gradient steps still come from the native potential field. The
  // integer bound is not a proof of clearance for every fractional traceback.
  const double distance_squared = radius * radius + step * step * .5;
  const int span = static_cast<int>(std::ceil(std::sqrt(distance_squared) / step));
  const int seed_size = static_cast<int>(subdivisions);
  std::vector<std::pair<int, int>> offsets;
  for (int dy = -span; dy <= seed_size + span; ++dy) {
    for (int dx = -span; dx <= seed_size + span; ++dx) {
      const double gap_x = std::max({0, -dx, dx - seed_size}) * step;
      const double gap_y = std::max({0, -dy, dy - seed_size}) * step;
      if (gap_x * gap_x + gap_y * gap_y <= distance_squared) offsets.emplace_back(dx, dy);
    }
  }
  for (unsigned y = 0; y < height; ++y) {
    for (unsigned x = 0; x < width; ++x) {
      if (original[y * width + x] != costmap_2d::LETHAL_OBSTACLE) continue;
      const int seed_x = x * subdivisions, seed_y = y * subdivisions;
      for (const auto& offset : offsets) {
        const int mx = seed_x + offset.first, my = seed_y + offset.second;
        if (mx >= 0 && my >= 0 && mx < static_cast<int>(columns) && my < static_cast<int>(rows)) {
          cells[my * columns + mx] = costmap_2d::LETHAL_OBSTACLE;
        }
      }
    }
  }
}

inline bool pointClearsLethalSquares(const costmap_2d::Costmap2D& source,
                                    double x, double y, double distance_squared) {
  const double radius = std::sqrt(distance_squared);
  const double ox = source.getOriginX(), oy = source.getOriginY(), step = source.getResolution();
  int lo_x, lo_y, hi_x, hi_y;
  source.worldToMapEnforceBounds(x - radius, y - radius, lo_x, lo_y);
  source.worldToMapEnforceBounds(x + radius, y + radius, hi_x, hi_y);
  for (int my = std::max(0, lo_y - 1); my <= hi_y; ++my) {
    for (int mx = std::max(0, lo_x - 1); mx <= hi_x; ++mx) {
      if (source.getCost(mx, my) != costmap_2d::LETHAL_OBSTACLE) continue;
      const double left = ox + mx * step, bottom = oy + my * step;
      const double dx = std::max({0., left - x, x - (left + step)});
      const double dy = std::max({0., bottom - y, y - (bottom + step)});
      if (dx * dx + dy * dy <= distance_squared) return false;
    }
  }
  return true;
}

}  // namespace slicer_navigation
