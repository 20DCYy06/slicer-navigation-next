#include <slicer_navigation/PlannerVelocity.h>
#include <slicer_navigation/planner_window.h>
#include <slicer_navigation/wheel_speed_limit.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>

#include <boost/thread/locks.hpp>
#include <costmap_2d/cost_values.h>
#include <nav_core/base_local_planner.h>
#include <pluginlib/class_loader.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <pluginlib/class_list_macros.hpp>

namespace slicer_navigation {

class NativeTEBPlanner final : public nav_core::BaseLocalPlanner {
 public:
  void initialize(std::string, tf2_ros::Buffer* tf,
                  costmap_2d::Costmap2DROS* costmap) override {
    if (command_pub_) return;
    ros::NodeHandle node("~"), teb("~/TebLocalPlannerROS");
    teb.param("wheel_speed_limit_mps", wheel_speed_limit_, 0.);
    teb.param("wheel_turn_arm_m", wheel_turn_arm_, .16);
    teb.param("wheel_turn_slip_m_s", wheel_turn_slip_, 0.);
    if (!std::isfinite(wheel_speed_limit_) || wheel_speed_limit_ < 0. ||
        !std::isfinite(wheel_turn_arm_) || wheel_turn_arm_ <= 0. ||
        !std::isfinite(wheel_turn_slip_) || wheel_turn_slip_ < 0.) {
      throw std::invalid_argument("TEB wheel speed limit or turn arm is invalid");
    }
    teb.param("max_global_plan_lookahead_dist", lookahead_, 2.4);
    node.param("/ugv/motion/stop_linear_mps", stop_linear_, .01);
    if (!std::isfinite(lookahead_) || lookahead_ <= 0. ||
        !std::isfinite(stop_linear_) || stop_linear_ < 0.) {
      throw std::invalid_argument("Invalid TEB lookahead or linear stop threshold");
    }
    tf_ = tf;
    costmap_ = costmap;
    // TEB enumerates lethal cells each cycle. Bound its cost without altering Guard.
    // Supply a private, sensorless copy. move_base and Guard keep the full map.
    ros::NodeHandle window("~/planner_window");
    window.setParam("plugins", std::vector<std::string>{});
    window.setParam("global_frame", costmap->getGlobalFrameID());
    window.setParam("robot_base_frame", costmap->getBaseFrameID());
    window.setParam("transform_tolerance", costmap->getTransformTolerance());
    window.setParam("width", kPlannerWindowMeters);
    window.setParam("height", kPlannerWindowMeters);
    window.setParam("resolution", costmap->getCostmap()->getResolution());
    window.setParam("update_frequency", 0.);
    window.setParam("publish_frequency", 0.);
    window.setParam("footprint_padding", 0.);
    window_ = std::make_unique<costmap_2d::Costmap2DROS>("planner_window", *tf);
    refreshWindow();
    // Use the installed Noetic plugin, just like Scheme1. Keep its solver
    // and dynamic reconfigure server in the same namespace as our command.
    teb_ = loader_.createInstance("teb_local_planner/TebLocalPlannerROS");
    teb_->initialize("TebLocalPlannerROS", tf, window_.get());
    teb_params_ = teb;
    command_pub_ = node.advertise<PlannerVelocity>("TebLocalPlannerROS/command", 1);
    goal_sub_ = node.subscribe("current_goal", 5, &NativeTEBPlanner::onGoal, this);
  }

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    computed_ = false;
    tracking_ = false;
    if (plan.empty()) return false;
    plan_goal_ = plan.back();
    double tolerance;
    if (!teb_params_.getParamCached("xy_goal_tolerance", tolerance)) tolerance = .20;
    const double margin = costmap_->getCostmap()->getResolution();
    auto prefix = trackingPrefix(plan, std::max(lookahead_, tolerance + 2. * margin));
    tracking_ = prefix.size() >= 2 && teb_->setPlan(prefix);
    // A provisional global path may have no observed prefix yet. Let
    // move_base wait and replan while holding still.
    return true;
  }

  bool computeVelocityCommands(geometry_msgs::Twist& command) override {
    PlannerVelocity stamped;
    stamped.header.stamp = ros::Time::now();
    stamped.header.frame_id = "base_link";
    stamped.target_stamp = plan_goal_.header.stamp;
    geometry_msgs::Twist candidate;
    geometry_msgs::PoseStamped::ConstPtr goal;
    {
      std::lock_guard<std::mutex> lock(goal_lock_);
      goal = current_goal_;
    }
    computed_ = false;
    bool valid = !matchesPlan(goal);
    if (!valid && tracking_ && (tracksRealGoal(goal) || provisionalTargetAhead())) {
      refreshWindow();
      valid = teb_->computeVelocityCommands(candidate);
      // TEB needs a positive reverse bound internally. Field navigation is
      // forward only. Preserve in-place turns with sub-stop solver residuals.
      valid = valid && std::isfinite(candidate.linear.x) && std::isfinite(candidate.angular.z) &&
              candidate.linear.x >= -stop_linear_ && candidate.linear.y == 0.;
      if (valid && candidate.linear.x < 0.) candidate.linear.x = 0.;
      computed_ = valid;
    }
    if (valid) {
      if (wheel_speed_limit_ > 0.) {
        // Keep curvature when trading cruise speed for yaw authority.
        const double scale = wheelSpeedScale(candidate.linear.x, candidate.angular.z,
                                             wheel_speed_limit_, wheel_turn_arm_, wheel_turn_slip_);
        candidate.linear.x *= scale;
        candidate.angular.z *= scale;
      }
      stamped.twist = candidate;
    }
    command = stamped.twist;
    command_pub_.publish(stamped);
    return valid;
  }

  bool isGoalReached() override {
    geometry_msgs::PoseStamped::ConstPtr goal;
    {
      std::lock_guard<std::mutex> lock(goal_lock_);
      goal = current_goal_;
    }
    // TEB stores the result of its last compute call. Never transfer it
    // across a setPlan, or accept a clipped endpoint as the public goal.
    return computed_ && matchesPlan(goal) && tracksRealGoal(goal) && teb_->isGoalReached();
  }

 private:
  using Plan = std::vector<geometry_msgs::PoseStamped>;

  void refreshWindow() {
    auto& src = *costmap_->getCostmap();
    auto& dst = *window_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> full_lock(*src.getMutex());
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> window_lock(*dst.getMutex());
    copyPlannerWindow(src, dst);
    // The source footprint already includes the local costmap padding.
    if (window_->getRobotFootprint() != costmap_->getRobotFootprint())
      window_->setUnpaddedRobotFootprint(costmap_->getRobotFootprint());
  }

  Plan trackingPrefix(const Plan& plan, double remaining) {
    geometry_msgs::TransformStamped transform;
    try {
      transform = tf_->lookupTransform(costmap_->getGlobalFrameID(), plan.front().header.frame_id, ros::Time(0));
    } catch (const tf2::TransformException& error) {
      ROS_WARN_STREAM_THROTTLE(2., "TEB subgoal transform: " << error.what());
      return {};
    }
    auto& grid = *costmap_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*grid.getMutex());
    const auto clear = [&](double x, double y) {
      unsigned int mx, my;
      return grid.worldToMap(x, y, mx, my) && grid.getCost(mx, my) < costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    };
    geometry_msgs::PoseStamped from;
    tf2::doTransform(plan.front(), from, transform);
    if (!clear(from.pose.position.x, from.pose.position.y)) return {};

    // Optimize in the same odom snapshot used to check visibility. A new
    // map->odom transform may lag the controller pose by an EKF cycle.
    Plan prefix{from};
    tracking_goal_ = plan.front();
    for (std::size_t i = 1; i < plan.size() && remaining > 0.; ++i) {
      geometry_msgs::PoseStamped to;
      tf2::doTransform(plan[i], to, transform);
      const auto& origin = from.pose.position;
      const double dx = to.pose.position.x - origin.x, dy = to.pose.position.y - origin.y;
      const double length = std::hypot(dx, dy);
      const double fraction = length > remaining ? remaining / length : 1.;
      const int samples = std::max(1, static_cast<int>(std::ceil(2. * length * fraction / grid.getResolution())));
      int observed = 0;
      for (int j = 1; j <= samples; ++j) {
        const double t = fraction * j / samples;
        if (!clear(origin.x + t * dx, origin.y + t * dy)) break;
        observed = j;
      }
      if (observed == samples && fraction == 1.) {
        tracking_goal_ = plan[i];
        prefix.push_back(to);
      } else {
        if (observed > 0) {
          const double t = fraction * observed / samples;
          auto target = plan[i - 1];
          target.pose.position.x += t * (plan[i].pose.position.x - target.pose.position.x);
          target.pose.position.y += t * (plan[i].pose.position.y - target.pose.position.y);
          const auto yaw = std::atan2(plan[i].pose.position.y - plan[i - 1].pose.position.y,
                                     plan[i].pose.position.x - plan[i - 1].pose.position.x);
          target.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0., 0., 1.), yaw));
          tracking_goal_ = target;
          tf2::doTransform(target, to, transform);
          prefix.push_back(to);
        }
        break;
      }
      remaining -= length;
      from = to;
    }
    // Even with a free arrival heading TEB optimizes the final orientation.
    // Follow the incoming tangent instead of bending back toward the start yaw.
    lock.unlock();
    double yaw_tolerance;
    if (teb_params_.getParamCached("yaw_goal_tolerance", yaw_tolerance) && yaw_tolerance > M_PI) {
      auto& last = prefix.back().pose;
      for (auto it = prefix.rbegin() + 1; it != prefix.rend(); ++it) {
        const auto dx = last.position.x - it->pose.position.x;
        const auto dy = last.position.y - it->pose.position.y;
        if (std::hypot(dx, dy) < .10) continue;
        last.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0., 0., 1.), std::atan2(dy, dx)));
        break;
      }
    }
    return prefix;
  }

  bool matchesPlan(const geometry_msgs::PoseStamped::ConstPtr& goal) const {
    // Rolling-window plans end on a reachable edge but retain the real goal's stamp.
    return goal && !plan_goal_.header.stamp.isZero() &&
        plan_goal_.header.stamp == goal->header.stamp &&
        plan_goal_.header.frame_id == goal->header.frame_id;
  }

  bool tracksRealGoal(const geometry_msgs::PoseStamped::ConstPtr& goal) const {
    return std::hypot(tracking_goal_.pose.position.x - goal->pose.position.x,
                      tracking_goal_.pose.position.y - goal->pose.position.y) <= 1e-6;
  }

  bool provisionalTargetAhead() {
    // A clipped reference within XY tolerance needs a fresh global plan.
    geometry_msgs::PoseStamped robot, target;
    if (!costmap_->getRobotPose(robot)) return false;
    try {
      tf2::doTransform(tracking_goal_, target, tf_->lookupTransform(
          robot.header.frame_id, tracking_goal_.header.frame_id, ros::Time(0)));
    } catch (const tf2::TransformException&) {
      return false;
    }
    double tolerance;
    if (!teb_params_.getParamCached("xy_goal_tolerance", tolerance)) tolerance = .20;
    return std::hypot(robot.pose.position.x - target.pose.position.x,
                      robot.pose.position.y - target.pose.position.y) > tolerance;
  }

  void onGoal(const geometry_msgs::PoseStamped::ConstPtr& goal) {
    std::lock_guard<std::mutex> lock(goal_lock_);
    current_goal_ = goal;
  }

  tf2_ros::Buffer* tf_ = nullptr;
  costmap_2d::Costmap2DROS* costmap_ = nullptr;
  std::unique_ptr<costmap_2d::Costmap2DROS> window_;
  pluginlib::ClassLoader<nav_core::BaseLocalPlanner> loader_{"nav_core", "nav_core::BaseLocalPlanner"};
  boost::shared_ptr<nav_core::BaseLocalPlanner> teb_;
  bool computed_ = false;
  double stop_linear_ = .01;
  double lookahead_ = 0.;
  double wheel_speed_limit_ = 0.;
  double wheel_turn_arm_ = .16;
  double wheel_turn_slip_ = 0.;
  bool tracking_ = false;
  geometry_msgs::PoseStamped tracking_goal_;
  ros::NodeHandle teb_params_;
  ros::Publisher command_pub_;
  std::mutex goal_lock_;
  geometry_msgs::PoseStamped::ConstPtr current_goal_;
  ros::Subscriber goal_sub_;
  geometry_msgs::PoseStamped plan_goal_;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::NativeTEBPlanner, nav_core::BaseLocalPlanner)
