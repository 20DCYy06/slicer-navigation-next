#include <global_planner/planner_core.h>
#include <pluginlib/class_list_macros.hpp>

namespace slicer_navigation {

class GlobalPlannerWithGoalStamp final : public global_planner::GlobalPlanner {
 public:
  bool makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override {
    const bool planned = GlobalPlanner::makePlan(start, goal, plan);
    if (planned && !plan.empty()) {
      // The local planner uses the terminal stamp to identify the request that produced this path.
      plan.back().header.stamp = goal.header.stamp;
    }
    return planned;
  }
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::GlobalPlannerWithGoalStamp, nav_core::BaseGlobalPlanner)
