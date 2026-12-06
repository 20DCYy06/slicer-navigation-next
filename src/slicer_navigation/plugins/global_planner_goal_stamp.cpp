#include <algorithm>
#include <cmath>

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
    if (layers_->isRolling()) {
      boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
      const auto& point = goal.pose.position;
      if (withinWindow(point)) {
        if (makeStraightPlan(start, goal, plan)) return true;
      } else if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                 !rollingExit(start.pose.position, point, target.pose.position)) {
        plan.clear();
        return false;
      }
    }
    const bool planned = GlobalPlanner::makePlan(start, target, plan);
    // A route to the window edge still belongs to the original request.
    if (planned && !plan.empty()) plan.back().header.stamp = goal.header.stamp;
    return planned;
  }

 private:
  bool withinWindow(const geometry_msgs::Point& point) const {
    const double x = (point.x - costmap_->getOriginX()) / costmap_->getResolution();
    const double y = (point.y - costmap_->getOriginY()) / costmap_->getResolution();
    return x >= 0. && y >= 0. && x < costmap_->getSizeInCellsX() && y < costmap_->getSizeInCellsY();
  }

  bool makeStraightPlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                        std::vector<geometry_msgs::PoseStamped>& plan) {
    if (!allow_unknown_ || start.header.frame_id != frame_id_ || goal.header.frame_id != frame_id_ ||
        !withinWindow(start.pose.position)) return false;

    const auto& from = start.pose.position;
    const double dx = goal.pose.position.x - from.x;
    const double dy = goal.pose.position.y - from.y;
    const double distance = std::hypot(dx, dy);
    // Require an observed start beyond the footprint before using the existing
    // permission to plan through unknown space farther along the corridor.
    constexpr double observed_prefix_m = 2.0;
    if (distance <= observed_prefix_m) return false;

    const double half_cell = costmap_->getResolution() * 0.5;
    const int samples = static_cast<int>(std::ceil(distance / half_cell));
    bool passes_unknown = false;
    for (int i = 0; i <= samples; ++i) {
      const double fraction = static_cast<double>(i) / samples;
      const double x = from.x + fraction * dx;
      const double y = from.y + fraction * dy;
      // Adjacent sample squares cover the segment, including corner crossings.
      unsigned int min_x, min_y, max_x, max_y;
      if (!costmap_->worldToMap(x - half_cell, y - half_cell, min_x, min_y) ||
          !costmap_->worldToMap(x + half_cell, y + half_cell, max_x, max_y)) return false;
      for (unsigned int my = min_y; my <= max_y; ++my) {
        for (unsigned int mx = min_x; mx <= max_x; ++mx) {
          const auto cost = costmap_->getCost(mx, my);
          if (cost == costmap_2d::FREE_SPACE) continue;
          if (cost != costmap_2d::NO_INFORMATION || fraction * distance <= observed_prefix_m) return false;
          passes_unknown = true;
        }
      }
    }
    if (!passes_unknown) return false;

    auto waypoint = start;
    waypoint.header.stamp = ros::Time::now();
    waypoint.pose.position.z = 0.;
    const double yaw = std::atan2(dy, dx);
    waypoint.pose.orientation.x = waypoint.pose.orientation.y = 0.;
    waypoint.pose.orientation.z = std::sin(yaw * .5);
    waypoint.pose.orientation.w = std::cos(yaw * .5);
    plan.clear();
    for (int i = 0; i < samples; i += 2) {
      const double fraction = static_cast<double>(i) / samples;
      waypoint.pose.position.x = from.x + fraction * dx;
      waypoint.pose.position.y = from.y + fraction * dy;
      plan.push_back(waypoint);
    }
    plan.push_back(goal);
    publishPlan(plan);
    return true;
  }

  bool rollingExit(const geometry_msgs::Point& start, const geometry_msgs::Point& goal,
                   geometry_msgs::Point& exit) const {
    const int width = costmap_->getSizeInCellsX(), height = costmap_->getSizeInCellsY();
    const double resolution = costmap_->getResolution();
    const int inset = std::max(1, static_cast<int>(std::ceil(layers_->getCircumscribedRadius() / resolution)));
    const int right = width - inset - 1, top = height - inset - 1;
    unsigned int sx, sy;
    if (!withinWindow(start) || right <= inset || top <= inset) return false;
    costmap_->worldToMap(start.x, start.y, sx, sy);
    const auto free = [&](int cell) {
      const auto cost = costmap_->getCharMap()[cell];
      return cost < costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
          (allow_unknown_ && cost == costmap_2d::NO_INFORMATION);
    };
    geometry_msgs::Point lower, upper;
    costmap_->mapToWorld(inset, inset, lower.x, lower.y);
    costmap_->mapToWorld(right, top, upper.x, upper.y);
    auto nearest = goal;
    nearest.x = std::max(lower.x, std::min(upper.x, goal.x));
    nearest.y = std::max(lower.y, std::min(upper.y, goal.y));
    // A reachable straight connection avoids traversing the rest of the grid.
    const double dx = nearest.x - start.x, dy = nearest.y - start.y;
    const int samples = std::max(1, static_cast<int>(std::ceil(2. * std::hypot(dx, dy) / resolution)));
    int sample = 1;
    for (; sample <= samples; ++sample) {
      unsigned int x, y;
      const double fraction = static_cast<double>(sample) / samples;
      if (!costmap_->worldToMap(start.x + fraction * dx, start.y + fraction * dy, x, y) ||
          !free(y * width + x)) break;
    }
    if (sample > samples) {
      exit = nearest;
      return true;
    }

    // Explore the connected region once. The best reachable edge can be on
    // either side of a wall, even if getting there initially increases distance.
    const int seed = sy * width + sx;
    std::vector<unsigned char> visited(static_cast<std::size_t>(width) * height);
    std::vector<int> queue{seed};
    visited[seed] = true;
    double best = std::hypot(goal.x - start.x, goal.y - start.y);
    bool found = false;
    for (std::size_t i = 0; i < queue.size(); ++i) {
      const int cell = queue[i], x = cell % width, y = cell / width;
      if (x == inset || x == right || y == inset || y == top) {
        geometry_msgs::Point candidate;
        costmap_->mapToWorld(x, y, candidate.x, candidate.y);
        const double distance = std::hypot(goal.x - candidate.x, goal.y - candidate.y);
        if (distance < best) {
          best = distance;
          exit = candidate;
          found = true;
        }
      }
      for (const int neighbor : {cell - 1, cell + 1, cell - width, cell + width}) {
        const int nx = neighbor % width, ny = neighbor / width;
        if (nx < inset || nx > right || ny < inset || ny > top ||
            visited[neighbor] || !free(neighbor)) continue;
        visited[neighbor] = true;
        queue.push_back(neighbor);
      }
    }
    return found;
  }

  costmap_2d::LayeredCostmap* layers_ = nullptr;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::GlobalPlannerWithGoalStamp, nav_core::BaseGlobalPlanner)
