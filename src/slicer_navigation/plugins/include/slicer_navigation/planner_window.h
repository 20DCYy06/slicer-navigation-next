#pragma once

#include <algorithm>
#include <cmath>
#include <costmap_2d/costmap_2d.h>

namespace slicer_navigation {

constexpr int kPlannerWindowMeters = 16;

// The rolling local map is centred on the robot. Keep the original 16 m
// scoring extent, including inflation and unknown cells, without resampling.
// The caller holds both grid locks during the copy.
inline void copyPlannerWindow(const costmap_2d::Costmap2D& src, costmap_2d::Costmap2D& dst) {
  const double resolution = src.getResolution();
  const auto cells = static_cast<unsigned int>(std::ceil(kPlannerWindowMeters / resolution));
  const auto w = std::min(cells, src.getSizeInCellsX());
  const auto h = std::min(cells, src.getSizeInCellsY());
  const auto x = (src.getSizeInCellsX() - w) / 2;
  const auto y = (src.getSizeInCellsY() - h) / 2;
  const double ox = src.getOriginX() + x * resolution;
  const double oy = src.getOriginY() + y * resolution;
  if (dst.getOriginX() != ox || dst.getOriginY() != oy || dst.getResolution() != resolution ||
      dst.getSizeInCellsX() != w || dst.getSizeInCellsY() != h) {
    dst.resizeMap(w, h, resolution, ox, oy);
  }
  for (unsigned int row = 0; row < h; ++row) {
    std::copy_n(src.getCharMap() + src.getIndex(x, y + row), w, dst.getCharMap() + row * w);
  }
}

}  // namespace slicer_navigation
