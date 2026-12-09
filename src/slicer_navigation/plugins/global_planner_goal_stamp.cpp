#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>

#include <boost/thread/locks.hpp>
#include <costmap_2d/footprint.h>
#include <global_planner/planner_core.h>
#include <pluginlib/class_list_macros.hpp>

#include "include/slicer_navigation/planning_clearance.h"

namespace slicer_navigation {

class GlobalPlannerWithGoalStamp final : public global_planner::GlobalPlanner {
 public:
  void initialize(std::string name, costmap_2d::Costmap2DROS* costmap) override {
    if (initialized_) return;
    // The other native mode seeds four cells and fills potentials around the goal.
    // Keep the checked single seed and leave hard goal cells unreachable.
    if (!ros::NodeHandle("~/" + name).param("old_navfn_behavior", false)) {
      throw std::runtime_error("global clearance requires old_navfn_behavior=true");
    }
    XmlRpc::XmlRpcValue footprint_param;
    if (!ros::param::get("/ugv/motion/footprint", footprint_param)) {
      throw std::runtime_error("missing /ugv/motion/footprint for global clearance");
    }
    const auto footprint = costmap_2d::makeFootprintFromXMLRPC(footprint_param, "/ugv/motion/footprint");
    for (const auto& corner : footprint) {
      const auto radius = std::hypot(corner.x, corner.y);
      if (!std::isfinite(radius)) throw std::runtime_error("nonfinite /ugv/motion/footprint");
      body_radius_ = std::max(body_radius_, radius);
    }
    if (footprint.size() < 3 || body_radius_ == 0.) {
      throw std::runtime_error("invalid /ugv/motion/footprint");
    }
    layers_ = costmap->getLayeredCostmap();
    live_costmap_ = costmap->getCostmap();
    {
      boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*live_costmap_->getMutex());
      planning_costmap_ = *live_costmap_;
    }
    GlobalPlanner::initialize(name, &planning_costmap_, costmap->getGlobalFrameID());
  }

  bool makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override {
    // MoveBase may already hold the live map lock before entering the planner.
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> live_lock(*live_costmap_->getMutex());
    std::lock_guard<std::mutex> plan_lock(plan_mutex_);
    source_costmap_ = *live_costmap_;
    const bool rolling = layers_->isRolling();
    live_lock.unlock();
    plan.clear();
    if (source_costmap_.getSizeInCellsX() < 3 || source_costmap_.getSizeInCellsY() < 3 ||
        !(source_costmap_.getResolution() > 0.)) {
      return false;
    }
    buildPlanningClearanceMap(source_costmap_, planning_costmap_, body_radius_);
    const int inset = rolling ? std::max(1, static_cast<int>(
        std::ceil(body_radius_ / planning_costmap_.getResolution()))) : 0;

    auto target = goal;
    bool projected_exit = false;
    if (!endpointClear(start.pose.position)) {
      ROS_WARN_THROTTLE(1., "Global planner start violates hard clearance");
      return false;
    }
    if (inset > 0) {
      const auto& point = goal.pose.position;
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) return false;
      if (!withinWindow(planning_costmap_, point, inset)) {
        const bool has_previous = !goal.header.stamp.isZero() &&
            previous_goal_stamp_ == goal.header.stamp && previous_frame_ == goal.header.frame_id;
        if (!rollingExit(planning_costmap_, inset, start.pose.position, point, target.pose.position,
                         has_previous ? &previous_exit_ : nullptr)) {
          return false;
        }
        projected_exit = true;
      }
    }
    if (!endpointClear(target.pose.position)) {
      ROS_WARN_THROTTLE(1., "Global planner goal violates hard clearance");
      return false;
    }

    if (allow_unknown_) {
      // Feed native Dijkstra the same neutral cost for unknown and free cells.
      // Its start and border writes also stay in this private grid.
      auto* cells = planning_costmap_.getCharMap();
      const auto count = static_cast<std::size_t>(planning_costmap_.getSizeInCellsX())
          * planning_costmap_.getSizeInCellsY();
      std::replace(cells, cells + count, costmap_2d::NO_INFORMATION, costmap_2d::FREE_SPACE);
    }
    const bool planned = GlobalPlanner::makePlan(start, target, plan);
    // A route to the window edge still belongs to the original request.
    if (planned && !plan.empty()) {
      plan.back().header.stamp = goal.header.stamp;
      if (projected_exit && !goal.header.stamp.isZero()) {
        previous_goal_stamp_ = goal.header.stamp;
        previous_frame_ = goal.header.frame_id;
        previous_exit_ = target.pose.position;
      }
    }
    return planned;
  }

 private:
  bool traversable(unsigned char cost) const {
    return cost < costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1 ||
        (allow_unknown_ && cost == costmap_2d::NO_INFORMATION);
  }

  bool endpointClear(const geometry_msgs::Point& point) const {
    unsigned mx, my;
    if (!withinWindow(planning_costmap_, point, 1) ||
        !planning_costmap_.worldToMap(point.x, point.y, mx, my) ||
        !traversable(planning_costmap_.getCost(mx, my))) {
      return false;
    }
    // Native makePlan clears the verified start seed and appends the exact
    // goal. Check the physical endpoint and its connection to the native node.
    const double step = planning_costmap_.getResolution();
    const double dx = point.x - (planning_costmap_.getOriginX() + mx * step);
    const double dy = point.y - (planning_costmap_.getOriginY() + my * step);
    const double distance_squared = body_radius_ * body_radius_ + .25 * (dx * dx + dy * dy);
    return pointClearsLethalSquares(source_costmap_, point.x, point.y, distance_squared);
  }

  static bool withinWindow(const costmap_2d::Costmap2D& map,
                           const geometry_msgs::Point& point, int inset = 0) {
    const double x = (point.x - map.getOriginX()) / map.getResolution();
    const double y = (point.y - map.getOriginY()) / map.getResolution();
    return x >= inset && y >= inset && x < static_cast<int>(map.getSizeInCellsX()) - inset
        && y < static_cast<int>(map.getSizeInCellsY()) - inset;
  }

  bool rollingExit(const costmap_2d::Costmap2D& map, int inset, const geometry_msgs::Point& start,
                   const geometry_msgs::Point& goal, geometry_msgs::Point& exit,
                   const geometry_msgs::Point* previous_exit) const {
    const int width = map.getSizeInCellsX(), height = map.getSizeInCellsY();
    const double resolution = map.getResolution();
    const int right = width - inset - 1, top = height - inset - 1;
    unsigned int sx, sy;
    if (!withinWindow(map, start, inset) || right <= inset || top <= inset) return false;
    map.worldToMap(start.x, start.y, sx, sy);
    const auto free = [&](int cell) {
      return traversable(map.getCharMap()[cell]);
    };
    const int seed = sy * width + sx;
    if (!free(seed)) return false;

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
        if (distance < best && endpointClear(candidate)) {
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
  costmap_2d::Costmap2D* live_costmap_ = nullptr;
  costmap_2d::Costmap2D source_costmap_;
  costmap_2d::Costmap2D planning_costmap_;
  double body_radius_ = 0.;
  std::mutex plan_mutex_;
  ros::Time previous_goal_stamp_;
  std::string previous_frame_;
  geometry_msgs::Point previous_exit_;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::GlobalPlannerWithGoalStamp, nav_core::BaseGlobalPlanner)
