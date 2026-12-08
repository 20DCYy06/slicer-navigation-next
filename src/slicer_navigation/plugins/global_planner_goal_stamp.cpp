#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>

#include <boost/thread/locks.hpp>
#include <costmap_2d/cost_values.h>
#include <global_planner/planner_core.h>
#include <pluginlib/class_list_macros.hpp>

namespace slicer_navigation {

class GlobalPlannerWithGoalStamp final : public global_planner::GlobalPlanner {
 public:
  void initialize(std::string name, costmap_2d::Costmap2DROS* costmap) override {
    layers_ = costmap->getLayeredCostmap();
    GlobalPlanner::initialize(name, costmap);
  }

  bool makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override {
    auto target = goal;
    bool projected_exit = false;
    if (layers_->isRolling()) {
      const auto& point = goal.pose.position;
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        plan.clear();
        return false;
      }
      costmap_2d::Costmap2D snapshot;
      int inset;
      {
        boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
        inset = std::max(1, static_cast<int>(
            std::ceil(layers_->getCircumscribedRadius() / costmap_->getResolution())));
        if (!withinWindow(*costmap_, point, inset)) snapshot = *costmap_;
      }
      if (snapshot.getSizeInCellsX()) {
        geometry_msgs::Point previous_exit;
        bool has_previous;
        {
          std::lock_guard<std::mutex> lock(exit_mutex_);
          has_previous = !goal.header.stamp.isZero() &&
              previous_goal_stamp_ == goal.header.stamp && previous_frame_ == goal.header.frame_id;
          previous_exit = previous_exit_;
        }
        if (!rollingExit(snapshot, inset, start.pose.position, point, target.pose.position,
                         has_previous ? &previous_exit : nullptr)) {
          plan.clear();
          return false;
        }
        projected_exit = true;
      }
    }
    const bool planned = GlobalPlanner::makePlan(start, target, plan);
    // A route to the window edge still belongs to the original request.
    if (planned && !plan.empty()) {
      plan.back().header.stamp = goal.header.stamp;
      if (projected_exit && !goal.header.stamp.isZero()) {
        std::lock_guard<std::mutex> lock(exit_mutex_);
        previous_goal_stamp_ = goal.header.stamp;
        previous_frame_ = goal.header.frame_id;
        previous_exit_ = target.pose.position;
      }
    }
    return planned;
  }

 private:
  static bool withinWindow(const costmap_2d::Costmap2D& map,
                           const geometry_msgs::Point& point, int inset = 0) {
    const double x = (point.x - map.getOriginX()) / map.getResolution();
    const double y = (point.y - map.getOriginY()) / map.getResolution();
    return x >= inset && y >= inset && x < static_cast<int>(map.getSizeInCellsX()) - inset
        && y < static_cast<int>(map.getSizeInCellsY()) - inset;
  }

  bool rollingExit(costmap_2d::Costmap2D& map, int inset, const geometry_msgs::Point& start,
                   const geometry_msgs::Point& goal, geometry_msgs::Point& exit,
                   const geometry_msgs::Point* previous_exit) const {
    const int width = map.getSizeInCellsX(), height = map.getSizeInCellsY();
    const double resolution = map.getResolution();
    const int right = width - inset - 1, top = height - inset - 1;
    unsigned int sx, sy;
    if (!withinWindow(map, start, inset) || right <= inset || top <= inset) return false;
    map.worldToMap(start.x, start.y, sx, sy);
    const auto free = [&](int cell) {
      const auto cost = map.getCharMap()[cell];
      return cost < costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
          (allow_unknown_ && cost == costmap_2d::NO_INFORMATION);
    };
    const int seed = sy * width + sx;
    if (!free(seed)) return false;
    geometry_msgs::Point lower, upper;
    map.mapToWorld(inset, inset, lower.x, lower.y);
    map.mapToWorld(right, top, upper.x, upper.y);
    auto nearest = goal;
    const double gx = goal.x - start.x, gy = goal.y - start.y;
    double fraction = 1.;
    if (gx != 0.) fraction = std::min(fraction, ((gx > 0. ? upper.x : lower.x) - start.x) / gx);
    if (gy != 0.) fraction = std::min(fraction, ((gy > 0. ? upper.y : lower.y) - start.y) / gy);
    fraction = std::max(0., fraction);
    nearest.x = std::max(lower.x, std::min(upper.x, start.x + fraction * gx));
    nearest.y = std::max(lower.y, std::min(upper.y, start.y + fraction * gy));
    // A reachable straight connection avoids traversing the rest of the grid.
    const double dx = nearest.x - start.x, dy = nearest.y - start.y;
    const int samples = std::max(1, static_cast<int>(std::ceil(2. * std::hypot(dx, dy) / resolution)));
    int sample = 1;
    for (; sample <= samples; ++sample) {
      unsigned int x, y;
      const double fraction = static_cast<double>(sample) / samples;
      if (!map.worldToMap(start.x + fraction * dx, start.y + fraction * dy, x, y) ||
          !free(y * width + x)) break;
    }
    if (sample > samples) {
      exit = nearest;
      return true;
    }

    // Explore the connected region once. The best reachable edge can be on
    // either side of a wall, even if getting there initially increases distance.
    std::vector<int> depth(static_cast<std::size_t>(width) * height, -1);
    std::vector<int> queue{seed};
    depth[seed] = 0;
    double best = std::numeric_limits<double>::infinity();
    bool found = false;
    for (std::size_t i = 0; i < queue.size(); ++i) {
      const int cell = queue[i], x = cell % width, y = cell / width;
      if (x == inset || x == right || y == inset || y == top) {
        geometry_msgs::Point candidate;
        map.mapToWorld(x, y, candidate.x, candidate.y);
        double distance = std::hypot(goal.x - candidate.x, goal.y - candidate.y)
            + .15 * resolution * depth[cell];
        if (previous_exit) {
          // A small tie-break prevents flipping between similarly ranked exits.
          // The previous exit never constrains the reachable set.
          distance += .04 * std::min(30., std::hypot(candidate.x - previous_exit->x,
                                                     candidate.y - previous_exit->y));
        }
        if (distance < best) {
          best = distance;
          exit = candidate;
          found = true;
        }
      }
      for (const int neighbor : {cell - 1, cell + 1, cell - width, cell + width}) {
        const int nx = neighbor % width, ny = neighbor / width;
        if (nx < inset || nx > right || ny < inset || ny > top ||
            depth[neighbor] >= 0 || !free(neighbor)) continue;
        depth[neighbor] = depth[cell] + 1;
        queue.push_back(neighbor);
      }
    }
    return found;
  }

  costmap_2d::LayeredCostmap* layers_ = nullptr;
  std::mutex exit_mutex_;
  ros::Time previous_goal_stamp_;
  std::string previous_frame_;
  geometry_msgs::Point previous_exit_;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::GlobalPlannerWithGoalStamp, nav_core::BaseGlobalPlanner)
