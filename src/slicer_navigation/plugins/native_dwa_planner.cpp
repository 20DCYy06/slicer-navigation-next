#include <slicer_navigation/PlannerVelocity.h>

#include <cmath>
#include <mutex>

#include <dwa_local_planner/dwa_planner_ros.h>
#include <pluginlib/class_list_macros.hpp>

namespace slicer_navigation {

class NativeDWAPlanner final : public dwa_local_planner::DWAPlannerROS {
 public:
  void initialize(std::string, tf2_ros::Buffer* tf,
                  costmap_2d::Costmap2DROS* costmap) override {
    if (isInitialized()) return;
    // The navigation server configures tolerances and subscribes under this namespace.
    DWAPlannerROS::initialize("DWAPlannerROS", tf, costmap);
    ros::NodeHandle node("~");
    command_pub_ = node.advertise<PlannerVelocity>("DWAPlannerROS/command", 1);
    goal_sub_ = node.subscribe("current_goal", 5, &NativeDWAPlanner::onGoal, this);
  }

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    if (plan.empty() || !DWAPlannerROS::setPlan(plan)) return false;
    plan_goal_ = plan.back();
    return true;
  }

  bool computeVelocityCommands(geometry_msgs::Twist& command) override {
    PlannerVelocity stamped;
    stamped.header.stamp = ros::Time::now();
    stamped.header.frame_id = "base_link";
    stamped.target_stamp = plan_goal_.header.stamp;
    geometry_msgs::Twist candidate;
    const bool valid = !currentGoalMatchesPlan() || DWAPlannerROS::computeVelocityCommands(candidate);
    if (valid) stamped.twist = candidate;
    command = stamped.twist;
    command_pub_.publish(stamped);
    return valid;
  }

  bool isGoalReached() override {
    return currentGoalMatchesPlan() && DWAPlannerROS::isGoalReached();
  }

 private:
  bool currentGoalMatchesPlan() {
    std::lock_guard<std::mutex> lock(goal_lock_);
    return current_goal_ && !plan_goal_.header.stamp.isZero() &&
        plan_goal_.header.stamp == current_goal_->header.stamp &&
        plan_goal_.header.frame_id == current_goal_->header.frame_id &&
        std::hypot(plan_goal_.pose.position.x - current_goal_->pose.position.x,
                   plan_goal_.pose.position.y - current_goal_->pose.position.y) <= 1e-6;
  }

  void onGoal(const geometry_msgs::PoseStamped::ConstPtr& goal) {
    std::lock_guard<std::mutex> lock(goal_lock_);
    current_goal_ = goal;
  }

  ros::Publisher command_pub_;
  std::mutex goal_lock_;
  geometry_msgs::PoseStamped::ConstPtr current_goal_;
  ros::Subscriber goal_sub_;
  geometry_msgs::PoseStamped plan_goal_;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::NativeDWAPlanner, nav_core::BaseLocalPlanner)
