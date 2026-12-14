#include <chrono>
#include <algorithm>
#include <functional>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "nav2_smac_planner/a_star.hpp"
#include "nav2_ros_common/node_utils.hpp"

int main(int argc, char ** argv)
{
  using namespace nav2_smac_planner;
  using Timer = std::chrono::steady_clock;
  SearchInfo info;
  info.lattice_filepath = nav2::get_package_share_directory("nav2_smac_planner") +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json";
  info.minimum_turning_radius = 10.0;
  info.analytic_expansion_max_length = argc == 1 ? 0.0 : std::atof(argv[1]);
  const int count = argc < 3 ? 1 : std::atoi(argv[2]);
  AStarAlgorithm<NodeLattice> a(MotionModel::STATE_LATTICE, info);
  int limit = 20000;
  a.initialize(false, limit, 1000, 100, 10.0, 81, 16);
  nav2_costmap_2d::Costmap2D map(100, 100, 0.05, 0, 0, 0);
  GridCollisionChecker checker(nullptr, 72, nullptr);
  checker.setCostmap(&map);
  checker.setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);
  auto solve = [&](const char * name, float sx, float sy, unsigned int sh,
      float gx, float gy, unsigned int gh, int trials) {
      for (int trial = 0; trial < trials; ++trial) {
        a.setCollisionChecker(&checker);
        a.setStart(sx, sy, sh);
        a.setGoal(gx, gy, gh);
        NodeLattice::CoordinateVector path;
        int n = 0;
        const auto begin = Timer::now();
        bool ok = a.createPath(path, n, 0.0, [](){return false;});
        double us = std::chrono::duration<double, std::micro>(Timer::now() - begin).count();
        int hits = 0;
        for (const auto & p : path) {
          if (p.x < 0 || p.y < 0 || p.x >= 100 || p.y >= 100 ||
            map.getCost(static_cast<unsigned int>(p.x), static_cast<unsigned int>(p.y)) >= 254)
          {
            ++hits;
          }
        }
        std::printf("%s,%d,%d,%zu,%d,%.2f\n", name, ok, n, path.size(), hits, us);
        if (!trial) {
          std::fprintf(stderr, "%s", name);
          for (auto it = path.rbegin(); it != path.rend(); ++it) {
            std::fprintf(stderr, " (%.4f,%.4f,%.4f)", it->x, it->y, it->theta);
          }
          std::fprintf(stderr, "\n");
        }
      }
    };
  map.setCost(20, 23, 254);
  solve("goal", 17.5f, 22.5f, 1, 24.5f, 24.5f, 0, 1);
  solve("short", 21.5f, 24.5f, 0, 24.5f, 24.5f, 0, 1);
  map.setCost(20, 23, 0);
  solve("free", 10.5f, 20.5f, 0, 80.5f, 75.5f, 2, count);
  for (unsigned int x = 35; x <= 49; ++x) {
    for (unsigned int y = 23; y <= 55; ++y) {
      map.setCost(x, y, 254);
    }
  }
  solve("island", 10.5f, 20.5f, 0, 80.5f, 75.5f, 2, count);
  solve("detour", 22.5f, 38.5f, 0, 62.5f, 42.5f, 0, count);
}
