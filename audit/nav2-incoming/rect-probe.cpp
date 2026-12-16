// Standalone evidence, not needed by the upstream regression.
// Build against nav2_smac_planner with the test_a_star flags.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <cstdlib>
#include <string>
#include "nav2_smac_planner/a_star.hpp"
#include "nav2_ros_common/node_utils.hpp"

int main(int argc, char ** argv)
{
  using Node = nav2_smac_planner::NodeLattice;
  Node::NodeContext context;
  nav2_smac_planner::SearchInfo info;
  info.lattice_filepath = nav2::get_package_share_directory("nav2_smac_planner") +
    "/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json";
  info.allow_reverse_expansion = false;
  unsigned int width = 50;
  context.motion_table.initMotionModel(width, info);
  if (argc > 1) {
    info.minimum_turning_radius = 10.0;
    info.analytic_expansion_max_length = std::atof(argv[1]);
    std::puts("front,cell_y,field,max_length,valid,expansions,i,x,y,yaw,grid_hit,grid_bin,perimeter_hit,fill_hit");
  } else {
    std::puts("rear,front,cell_x,cell_y,field,straight_start,curve_start,end,straight,curve,"
      "straight_then_curve,curve_then_straight");
  }
  for (const double front : {0.115, 0.105}) {
    const double rear = front - 0.28;
    nav2_costmap_2d::Footprint shape(4);
    shape[0].x = rear;
    shape[1].x = front;
    shape[2].x = front;
    shape[3].x = rear;
    shape[0].y = shape[1].y = -0.18;
    shape[2].y = shape[3].y = 0.18;
    for (int side : {-1, 1}) {
      const int block_y = 24 + 2 * side;
      const int angle = side > 0 ? 2 : 14;
      const int parent_y = 24 - 3 * side;
      for (int field = 0; field < 3; ++field) {
        // Cost 1 everywhere forces the native footprint check. The second
        // obstacle case adds a simple radial cost field with a broad-phase gate.
        nav2_costmap_2d::Costmap2D grid(width, width, 0.05, 0.0, 0.0, 1);
        auto cost = [front](double distance) -> unsigned char {
            if (distance == 0.) {return 254;}
            if (distance <= front) {return 253;}
            if (distance > .4) {return 0;}
            return static_cast<unsigned char>(252. * std::exp(-8. * (distance - front)));
          };
        if (field == 1) {
          grid.setCost(16, block_y, nav2_costmap_2d::LETHAL_OBSTACLE);
        } else if (field == 2) {
          for (int y = 0; y < static_cast<int>(width); ++y) {
            for (int x = 0; x < static_cast<int>(width); ++x) {
              grid.setCost(x, y, cost(.05 * std::hypot(x - 16, y - block_y)));
            }
          }
        }
        nav2_smac_planner::GridCollisionChecker checker(nullptr, 72, nullptr);
        checker.setCostmap(&grid);
        checker.setFootprint(shape, false, field == 2 ?
          cost(.05 * std::ceil(std::hypot(rear, .18) / .05)) : 1.);
        if (argc > 1) {
          using namespace nav2_smac_planner;
          AStarAlgorithm<Node> search(MotionModel::STATE_LATTICE, info);
          int limit = 20000;
          search.initialize(false, limit, 1000, 100, 10.0, 41, 16);
          search.setCollisionChecker(&checker);
          search.setStart(16.5f, parent_y + .5f, angle);
          search.setGoal(24.5f, 24.5f, 0);
          Node::CoordinateVector path;
          int expansions = 0;
          const bool ok = search.createPath(path, expansions, 0.0, [](){return false;});
          std::string label = std::to_string(front) + "," + std::to_string(block_y) + "," +
            std::to_string(field) + "," + argv[1] + "," + (ok ? "1," : "0,") +
            std::to_string(expansions);
          if (path.empty()) {
            std::printf("%s,-1,,,,,,,\n", label.c_str());
          }
          int n = 0;
          for (auto it = path.rbegin(); it != path.rend(); ++it) {
            double wx, wy;
            grid.mapToWorldContinuous(it->x, it->y, wx, wy);
            if (std::abs(wx - it->x * .05) > 1e-5 || std::abs(wy - it->y * .05) > 1e-5) {
              return 6;
            }
            const float bin = std::fmod(it->theta, 2.0 * M_PI) / (2.0 * M_PI / 72);
            if (!(bin >= 0 && bin < 72)) {
              std::fprintf(stderr, "Bad yaw bin %.9f from %.10f\n", bin, it->theta);
              return 7;
            }
            const bool hit = checker.inCollision(it->x, it->y, bin, false);
            const auto lethal = nav2_costmap_2d::LETHAL_OBSTACLE;
            const bool outline = checker.footprintCostAtPose(wx, wy, it->theta, shape) >= lethal;
            const bool fill = checker.footprintFillCostAtPose(wx, wy, it->theta, shape) >= lethal;
            std::printf("%s,%d,%.8f,%.8f,%.8f,%d,%d,%d,%d\n",
              label.c_str(), n++, it->x, it->y, it->theta,
              hit, static_cast<int>(bin), outline, fill);
          }
          continue;
        }
        Node straight(Node::getIndex(21, 24, 0, width, 16), &context);
        Node curve(Node::getIndex(16, parent_y, angle, width, 16), &context);
        straight.setPose(Node::Coordinates(21.5f, 24.5f, 0));
        curve.setPose(Node::Coordinates(16.5f, parent_y + .5f, angle));
        Node child(Node::getIndex(24, 24, 0, width, 16), &context);
        child.setPose(Node::Coordinates(24.5f, 24.5f, 0));
        bool a = straight.isNodeValid(false, &checker);
        bool b = curve.isNodeValid(false, &checker);
        bool c = child.isNodeValid(false, &checker);
        std::function<bool(const uint64_t &, Node * &)> get_child =
          [&child](const uint64_t & index, Node * & node) {
            node = &child;
            return index == child.getIndex();
          };
        auto reaches = [&](Node & parent) {
            Node::NodeVector neighbors;
            parent.getNeighbors(get_child, &checker, false, neighbors);
            return !neighbors.empty();
          };
        child.reset();
        const bool s = reaches(straight);
        const bool sc = reaches(curve);
        child.reset();
        const bool d = reaches(curve);
        const bool cs = reaches(straight);
        std::printf("%.3f,%.3f,16,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
          rear, front, block_y, field, a, b, c, s, d, sc, cs);
      }
    }
  }
  return 0;
}
