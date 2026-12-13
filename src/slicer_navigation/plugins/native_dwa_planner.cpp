#include <slicer_navigation/PlannerVelocity.h>
#include <slicer_navigation/dwa_window.h>
#include <slicer_navigation/wheel_speed_limit.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>

#include <boost/thread/locks.hpp>
#include <costmap_2d/cost_values.h>
#include <dwa_local_planner/dwa_planner_ros.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <pluginlib/class_list_macros.hpp>

namespace slicer_navigation {

class NativeDWAPlanner final : public dwa_local_planner::DWAPlannerROS {
 public:
  void initialize(std::string, tf2_ros::Buffer* tf,
                  costmap_2d::Costmap2DROS* costmap) override {
    if (isInitialized()) return;
    ros::NodeHandle node("~"), dwa("~/DWAPlannerROS");
    dwa.param("wheel_speed_limit_mps", wheel_speed_limit_, 0.);
    dwa.param("wheel_turn_arm_m", wheel_turn_arm_, .16);
    dwa.param("wheel_turn_slip_m_s", wheel_turn_slip_, 0.);
    if (!std::isfinite(wheel_speed_limit_) || wheel_speed_limit_ < 0. ||
        !std::isfinite(wheel_turn_arm_) || wheel_turn_arm_ <= 0. ||
        !std::isfinite(wheel_turn_slip_) || wheel_turn_slip_ < 0.) {
      throw std::invalid_argument("DWA wheel speed limit or turn arm is invalid");
    }
    tf_ = tf;
    costmap_ = costmap;
    // DWA propagates distances across its whole grid every control cycle.
    // Supply a private, sensorless copy. move_base and Guard keep the full map.
    ros::NodeHandle window("~/dwa_window");
    window.setParam("plugins", std::vector<std::string>{});
    window.setParam("global_frame", costmap->getGlobalFrameID());
    window.setParam("robot_base_frame", costmap->getBaseFrameID());
    window.setParam("transform_tolerance", costmap->getTransformTolerance());
    window.setParam("width", kDwaWindowMeters);
    window.setParam("height", kDwaWindowMeters);
    window.setParam("resolution", costmap->getCostmap()->getResolution());
    window.setParam("update_frequency", 0.);
    window.setParam("publish_frequency", 0.);
    window.setParam("footprint_padding", 0.);
    window_ = std::make_unique<costmap_2d::Costmap2DROS>("dwa_window", *tf);
    refreshWindow();
    DWAPlannerROS::initialize("DWAPlannerROS", tf, window_.get());
    double speed, horizon;
    dwa.param("max_vel_x", speed, .8);
    dwa.param("sim_time", horizon, 1.7);
    // Keep the target ahead of the predicted trajectories across a replan.
    lookahead_ = 2. * speed * horizon;
    dwa_params_ = dwa;
    command_pub_ = node.advertise<PlannerVelocity>("DWAPlannerROS/command", 1);
    goal_sub_ = node.subscribe("current_goal", 5, &NativeDWAPlanner::onGoal, this);
  }

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    if (plan.empty()) return false;
    plan_goal_ = plan.back();
    double tolerance;
    if (!dwa_params_.getParamCached("xy_goal_tolerance", tolerance)) tolerance = .20;
    const double margin = costmap_->getCostmap()->getResolution();
    auto prefix = trackingPrefix(plan, std::max(lookahead_, tolerance + 2. * margin));
    tracking_ = prefix.size() >= 2 && DWAPlannerROS::setPlan(prefix);
    if (tracking_) tracking_goal_ = prefix.back();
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
    bool valid = !matchesPlan(goal);
    if (!valid && tracking_ && (tracksRealGoal(goal) || provisionalTargetAhead())) {
      refreshWindow();
      valid = DWAPlannerROS::computeVelocityCommands(candidate);
    }
    if (valid) {
      if (wheel_speed_limit_ > 0.) {
        // Slowing both components preserves the constant-twist path checked by DWA.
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
    return tracking_ && matchesPlan(goal) && tracksRealGoal(goal) && DWAPlannerROS::isGoalReached();
  }

 private:
  using Plan = std::vector<geometry_msgs::PoseStamped>;

  void refreshWindow() {
    auto& src = *costmap_->getCostmap();
    auto& dst = *window_->getCostmap();
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> full_lock(*src.getMutex());
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> window_lock(*dst.getMutex());
    copyDwaWindow(src, dst);
    // The source footprint already includes the local costmap padding.
    if (window_->getRobotFootprint() != costmap_->getRobotFootprint())
      window_->setUnpaddedRobotFootprint(costmap_->getRobotFootprint());
  }

  Plan trackingPrefix(const Plan& plan, double remaining) {
    geometry_msgs::TransformStamped transform;
    try {
      transform = tf_->lookupTransform(costmap_->getGlobalFrameID(), plan.front().header.frame_id, ros::Time(0));
    } catch (const tf2::TransformException& error) {
      ROS_WARN_STREAM_THROTTLE(2., "DWA subgoal transform: " << error.what());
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

    Plan prefix{plan.front()};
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
        prefix.push_back(plan[i]);
      } else {
        if (observed > 0) {
          const double t = fraction * observed / samples;
          auto target = plan[i - 1];
          target.pose.position.x += t * (plan[i].pose.position.x - target.pose.position.x);
          target.pose.position.y += t * (plan[i].pose.position.y - target.pose.position.y);
          const auto yaw = std::atan2(plan[i].pose.position.y - plan[i - 1].pose.position.y,
                                     plan[i].pose.position.x - plan[i - 1].pose.position.x);
          target.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0., 0., 1.), yaw));
          prefix.push_back(target);
        }
        break;
      }
      remaining -= length;
      from = to;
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
    // DWA's normal goal handling latches XY when the reference ends within
    // tolerance. A clipped reference cannot use that terminal controller.
    geometry_msgs::PoseStamped robot, target;
    if (!costmap_->getRobotPose(robot)) return false;
    try {
      tf2::doTransform(tracking_goal_, target, tf_->lookupTransform(
          robot.header.frame_id, tracking_goal_.header.frame_id, ros::Time(0)));
    } catch (const tf2::TransformException&) {
      return false;
    }
    double tolerance;
    if (!dwa_params_.getParamCached("xy_goal_tolerance", tolerance)) tolerance = .20;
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
  double lookahead_ = 0.;
  double wheel_speed_limit_ = 0.;
  double wheel_turn_arm_ = .16;
  double wheel_turn_slip_ = 0.;
  bool tracking_ = false;
  geometry_msgs::PoseStamped tracking_goal_;
  ros::NodeHandle dwa_params_;
  ros::Publisher command_pub_;
  std::mutex goal_lock_;
  geometry_msgs::PoseStamped::ConstPtr current_goal_;
  ros::Subscriber goal_sub_;
  geometry_msgs::PoseStamped plan_goal_;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::NativeDWAPlanner, nav_core::BaseLocalPlanner)
