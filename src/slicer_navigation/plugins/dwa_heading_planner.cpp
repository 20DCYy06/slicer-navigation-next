#include <slicer_navigation/start_heading.h>
#include <slicer_navigation/field_commitment.h>
#include <slicer_navigation/PlannerVelocity.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>

#include <angles/angles.h>
#include <base_local_planner/goal_functions.h>
#include <costmap_2d/cost_values.h>
#include <dwa_local_planner/dwa_planner_ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pluginlib/class_list_macros.h>
#include <ros/param.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace slicer_navigation {

class HeadingDWAPlanner : public nav_core::BaseLocalPlanner {
 public:
  void initialize(std::string name, tf2_ros::Buffer* tf,
                  costmap_2d::Costmap2DROS* costmap) override {
    if (costmap_) return;
    tf_ = tf;
    costmap_ = costmap;
    ros::NodeHandle nh("~/" + name);
    xy_tolerance_param_ = nh.resolveName("xy_goal_tolerance");
    yaw_tolerance_param_ = nh.resolveName("yaw_goal_tolerance");
    double rate, settle, timeout, kp, kd;
    nh.param("start_heading_rate", rate, .45);
    nh.param("start_heading_tolerance", tolerance_, .12);
    nh.param("start_heading_settle", settle, .25);
    nh.param("start_heading_timeout", timeout, 16.);
    nh.param("start_heading_min_distance", min_distance_, .20);
    nh.param("start_heading_lookahead", lookahead_, 1.35);
    nh.param("start_heading_kp", kp, 1.6);
    nh.param("start_heading_kd", kd, .25);
    for (double value : {rate, tolerance_, settle, timeout, min_distance_, lookahead_, kp, kd})
      if (!std::isfinite(value) || value <= 0.)
        throw std::invalid_argument("start heading parameters must be positive and finite");
    if (lookahead_ < 1.2 || lookahead_ > 1.5 || tolerance_ >= 10.*kHeadingPi/180.)
      throw std::invalid_argument("start heading expects 1.2–1.5 m lookahead and tolerance below 10 degrees");
    double angular_limit;
    nh.param("max_vel_theta", angular_limit, rate);
    nh.param("trans_stopped_vel", trans_stopped_vel_, .025);
    nh.param("theta_stopped_vel", theta_stopped_vel_, .06);
    heading_.reset(new StartHeading(std::min(rate, angular_limit), tolerance_, settle, timeout, kp, kd));
    nh.param("goal_approach_decel", approach_decel_, .60);
    nh.param("goal_approach_response", approach_response_, .25);
    if (!std::isfinite(approach_decel_) || approach_decel_ <= 0. ||
        !std::isfinite(approach_response_) || approach_response_ < 0.)
      throw std::invalid_argument("invalid goal approach deceleration or response time");
    nh.param("min_obstacle_dist", min_obstacle_dist_, 0.);
    nh.param("sim_time", clearance_horizon_, 1.7);
    nh.param("trace_zero_transitions", trace_zero_transitions_, false);
    if (!std::isfinite(min_obstacle_dist_) || min_obstacle_dist_ < 0. ||
        !std::isfinite(clearance_horizon_) || clearance_horizon_ <= 0.)
      throw std::invalid_argument("invalid DWA clearance or simulation time");
    std::string odom_topic;
    nh.param<std::string>("odom_topic", odom_topic, "odom");
    ros::NodeHandle node;
    odometry_ = node.subscribe(odom_topic, 1, &HeadingDWAPlanner::onOdom, this);
    delegate_.initialize(name, tf, costmap);
    command_pub_ = nh.advertise<PlannerVelocity>("command", 1);
    local_plan_preview_ = nh.advertise<nav_msgs::Path>("local_plan", 1);
    ros::NodeHandle move_base("~");
    goals_ = move_base.subscribe("current_goal", 5, &HeadingDWAPlanner::onGoal, this);
  }

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    if (plan.empty()) return false;
    const auto& target = plan.back();
    if (!has_goal_ || target.header.stamp != goal_.header.stamp || differentGoalPosition(target)) {
      goal_ = target;
      has_goal_ = true;
      clearAlignment();
      readPositionOnlyTolerance();
      task_axis_.reset(point(plan.front()), point(target));
    }
    if (aligned_) return delegate_.setPlan(plan);
    std::vector<Point2> route;
    route.reserve(plan.size());
    for (const auto& pose : plan) route.push_back(point(pose));
    pending_side_ = task_axis_.classify(route);
    pending_plan_ = plan;
    return true;
  }

  bool computeVelocityCommands(geometry_msgs::Twist& command) override {
    PlannerVelocity stamped;
    // Queued output carries its original control time and the exact target of
    // the plan, even if move_base delivers a stale buffered route.
    stamped.header.stamp = ros::Time::now();
    stamped.header.frame_id = "base_link";
    stamped.target_stamp = goal_.header.stamp;
    ControlTrace trace;
    ControlTrace* diagnostic = trace_zero_transitions_ ? &trace : nullptr;
    bool valid = computeCommand(command, diagnostic);
    if (diagnostic) {
      trace.candidate_v = command.linear.x;
      trace.candidate_w = command.angular.z;
    }
    if (valid && !clearanceSatisfied(command, diagnostic)) {
      command = geometry_msgs::Twist();
      last_drive_ = command;
      last_forward_output_ = 0.;
      valid = false;
    }
    if (valid) stamped.twist = command;
    command_pub_.publish(stamped);
    if (diagnostic) reportTrace(trace, stamped, valid);
    return valid;
  }

 private:
  struct ControlTrace {
    const char* reason = "delegate_command";
    ros::Time current_goal_stamp;
    double candidate_v = 0., candidate_w = 0.;
    double obstacle_x = std::numeric_limits<double>::quiet_NaN();
    double obstacle_y = std::numeric_limits<double>::quiet_NaN();
    double sweep_time = std::numeric_limits<double>::quiet_NaN();
    bool braking = false;
  };

  static bool note(ControlTrace* trace, const char* reason, bool result) {
    if (trace) trace->reason = reason;
    return result;
  }

  void reportTrace(const ControlTrace& trace, const PlannerVelocity& command, bool valid) {
    const bool moving = command.twist.linear.x != 0. || command.twist.angular.z != 0.;
    const std::string event = moving && !trace.braking ? "" : trace.reason;
    const auto goal = trace.current_goal_stamp.isZero() ? command.target_stamp : trace.current_goal_stamp;
    if (last_trace_goal_ != goal) {
      last_trace_goal_ = goal;
      last_trace_event_.clear();
      reported_trace_events_.clear();
    }
    if (event == last_trace_event_) return;
    const auto previous = last_trace_event_;
    last_trace_event_ = event;
    const auto key = (aligned_ ? "cruise:" : "heading:") + (event.empty() ? "resumed_after_" + previous : event);
    if (!reported_trace_events_.insert(key).second) return;
    ROS_INFO_STREAM_NAMED("heading_dwa_trace",
        "HeadingDWA " << (event.empty() ? "resumed" : trace.reason)
        << " previous=" << (previous.empty() ? "none" : previous)
        << " command_stamp=" << command.header.stamp << " plan_goal_stamp=" << command.target_stamp
        << " current_goal_stamp=" << trace.current_goal_stamp << " aligned=" << aligned_
        << " valid=" << valid << " candidate=(" << trace.candidate_v << ',' << trace.candidate_w
        << ") output=(" << command.twist.linear.x << ',' << command.twist.angular.z
        << ") lethal_cell_center=(" << trace.obstacle_x << ',' << trace.obstacle_y
        << ") sweep_seconds=" << trace.sweep_time);
  }

  static bool clearanceBlocked(ControlTrace* trace, double x, double y, double t) {
    if (trace) {
      trace->obstacle_x = x;
      trace->obstacle_y = y;
      trace->sweep_time = t;
    }
    return note(trace, "clearance_lethal", false);
  }

  bool clearanceSatisfied(const geometry_msgs::Twist& command, ControlTrace* trace) const {
    const double v = command.linear.x, w = command.angular.z;
    if (min_obstacle_dist_ == 0. || (v == 0. && w == 0.)) return true;

    geometry_msgs::PoseStamped robot;
    if (!costmap_->getRobotPose(robot)) return note(trace, "clearance_robot_pose_missing", false);
    const auto& footprint = costmap_->getUnpaddedRobotFootprint();
    double inscribed, radius;
    costmap_2d::calculateMinAndMaxDistances(footprint, inscribed, radius);
    auto* grid = costmap_->getCostmap();
    std::lock_guard<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const double resolution = grid->getResolution();
    // Treat each occupied cell as its enclosing disk, using the physical
    // footprint so the local costmap padding is never counted a second time.
    const double clearance = min_obstacle_dist_ + resolution * std::sqrt(.5);
    const double reach = radius + clearance;
    const int steps = std::max(1, static_cast<int>(
        std::ceil(2. * clearance_horizon_ * (std::abs(v) + std::abs(w) * radius) / resolution)));
    const double yaw = tf2::getYaw(robot.pose.orientation);
    for (int step = 0; step <= steps; ++step) {
      const double t = clearance_horizon_ * step / steps;
      const double angle = w * t, heading = yaw + angle;
      const double half_angle = angle * .5;
      const double distance = v * t * (std::abs(half_angle) < 1e-9 ? 1. : std::sin(half_angle) / half_angle);
      const double x = robot.pose.position.x + distance * std::cos(yaw + half_angle);
      const double y = robot.pose.position.y + distance * std::sin(yaw + half_angle);
      const double c = std::cos(heading), s = std::sin(heading);
      int left, bottom, right, top;
      grid->worldToMapEnforceBounds(x - reach, y - reach, left, bottom);
      grid->worldToMapEnforceBounds(x + reach, y + reach, right, top);
      for (int row = bottom; row <= top; ++row) {
        for (int col = left; col <= right; ++col) {
          if (grid->getCost(col, row) != costmap_2d::LETHAL_OBSTACLE) continue;
          double cell_x, cell_y;
          grid->mapToWorld(col, row, cell_x, cell_y);
          const double dx = cell_x - x, dy = cell_y - y;
          const Point2 obstacle(c * dx + s * dy, -s * dx + c * dy);
          bool positive = false, negative = false;
          for (std::size_t i = 0; i < footprint.size(); ++i) {
            const Point2 a(footprint[i].x, footprint[i].y);
            const auto& next = footprint[(i + 1) % footprint.size()];
            const Point2 b(next.x, next.y);
            if (segmentDistance(obstacle, a, b) <= clearance)
              return clearanceBlocked(trace, cell_x, cell_y, t);
            const double cross = (b.x - a.x) * (obstacle.y - a.y) - (b.y - a.y) * (obstacle.x - a.x);
            positive |= cross > 0.;
            negative |= cross < 0.;
          }
          if (!(positive && negative)) return clearanceBlocked(trace, cell_x, cell_y, t);
        }
      }
    }
    return true;
  }

  bool computeCommand(geometry_msgs::Twist& command, ControlTrace* trace) {
    command = geometry_msgs::Twist();
    if (!currentGoalMatchesPlan(trace)) return true;
    if (aligned_) return cruise(command, trace);
    if (pending_plan_.empty()) return note(trace, "upstream_pending_plan_empty", false);
    geometry_msgs::PoseStamped robot;
    if (!costmap_->getRobotPose(robot)) return note(trace, "upstream_robot_pose_missing", false);
    const double distance = distanceToGoal(robot);
    if (!std::isfinite(distance)) return note(trace, "upstream_goal_transform_failed", false);
    if (distance <= min_distance_) {
      if (!usePendingPlan()) return note(trace, "delegate_plan_rejected", false);
      aligned_ = true;
      return cruise(command, trace);
    }

    const auto now = ros::WallTime::now().toSec();
    if (!std::isfinite(bearing_)) {
      HeadingReference reference;
      if (!readHeadingReference(robot, reference, trace)) return false;
      acquireHeading(std::move(reference), now);
    } else {
      const bool changed_side = sideChanged();
      if (changed_side || prefixBlocked(heading_prefix_)) {
        // Zero before turning toward a new side or a replacement path.
        bearing_ = std::numeric_limits<double>::quiet_NaN();
        heading_prefix_.clear();
        return note(trace, changed_side ? "heading_realign_side" : "heading_realign_blocked_prefix", true);
      }
    }

    const auto odom = freshOdometry();
    if (!odom) {
      ROS_WARN_THROTTLE(2., "RTK start heading needs fresh odometry");
      return note(trace, "upstream_heading_odometry_missing", false);
    }
    const auto& twist = odom->twist.twist;
    const bool stopped = std::hypot(twist.linear.x, twist.linear.y) <= trans_stopped_vel_ &&
                         std::abs(twist.angular.z) <= theta_stopped_vel_;
    const double robot_yaw = tf2::getYaw(robot.pose.orientation);
    const double error = angles::shortest_angular_distance(robot_yaw, bearing_);
    if (!std::isfinite(error) || !std::isfinite(twist.angular.z))
      return note(trace, "upstream_heading_odometry_invalid", false);
    const auto step = heading_->update(error, twist.angular.z, stopped, now);
    if (step.failed) {
      ROS_WARN_THROTTLE(2., "RTK initial turn did not settle within its time limit");
      return note(trace, "heading_timeout", false);
    }
    command.angular.z = step.angular;
    if (step.ready) {
      HeadingReference latest;
      if (!readHeadingReference(robot, latest, trace)) {
        bearing_ = std::numeric_limits<double>::quiet_NaN();
        heading_prefix_.clear();
        return false;
      }
      // The buffered same-side path may have moved while the vehicle turned.
      // Complete the alignment against that path before sending it to DWA.
      if (std::abs(angles::shortest_angular_distance(robot_yaw, latest.yaw)) > tolerance_) {
        acquireHeading(std::move(latest), now);
        return note(trace, "heading_realign_new_bearing", true);
      }
      if (!usePendingPlan()) return note(trace, "delegate_plan_rejected", false);
      heading_prefix_.clear();
      ROS_INFO("RTK start heading settled; handed the latest path to DWA");
      aligned_ = true;
      return note(trace, "heading_handoff", true);
    }
    return note(trace, step.angular == 0. ? "heading_wait" : "heading_turn", true);
  }

 public:
  bool isGoalReached() override {
    if (!currentGoalMatchesPlan()) return false;
    geometry_msgs::PoseStamped robot;
    const bool position_reached = position_only_tolerance_ > 0. &&
        costmap_->getRobotPose(robot) && distanceToGoal(robot) <= position_only_tolerance_;
    if (!position_reached && (!aligned_ || !delegate_.isGoalReached())) return false;
    has_goal_ = false;
    clearAlignment();
    return true;
  }

 private:
  void readPositionOnlyTolerance() {
    // Goal submission follows dynamic reconfigure. Read the committed values
    // once per stamped goal so a replacement cannot inherit an old tolerance.
    position_only_tolerance_ = 0.;
    double yaw, xy;
    if (ros::param::get(yaw_tolerance_param_, yaw) && std::isfinite(yaw) && yaw > kHeadingPi &&
        ros::param::get(xy_tolerance_param_, xy) && std::isfinite(xy) && xy > 0.) {
      position_only_tolerance_ = xy;
    }
  }

  bool usePendingPlan() {
    if (pending_plan_.empty()) return true;
    if (!delegate_.setPlan(pending_plan_)) return false;
    pending_plan_.clear();
    return true;
  }

  void clearAlignment() {
    bearing_ = std::numeric_limits<double>::quiet_NaN();
    heading_prefix_.clear();
    pending_side_ = heading_side_ = 0;
    aligned_ = false;
    pending_plan_.clear();
    last_drive_ = geometry_msgs::Twist();
    last_forward_output_ = 0.;
  }

  struct HeadingReference {
    double yaw = std::numeric_limits<double>::quiet_NaN();
    std::vector<HeadingPoint> prefix;
    std::vector<geometry_msgs::PoseStamped> local_path;
  };

  static Point2 point(const geometry_msgs::PoseStamped& pose) {
    return {pose.pose.position.x, pose.pose.position.y};
  }

  bool sideChanged() const {
    return heading_side_ && pending_side_ == -heading_side_;
  }

  bool readHeadingReference(const geometry_msgs::PoseStamped& robot, HeadingReference& reference,
                            ControlTrace* trace) {
    if (!base_local_planner::transformGlobalPlan(*tf_, pending_plan_, robot, *costmap_->getCostmap(),
            costmap_->getGlobalFrameID(), reference.local_path))
      return note(trace, "upstream_heading_transform_failed", false);
    const auto& position = robot.pose.position;
    reference.yaw = pathLookaheadChord(reference.local_path.begin(), reference.local_path.end(),
        [](const auto& pose) { return HeadingPoint{pose.pose.position.x, pose.pose.position.y}; },
        {position.x, position.y}, lookahead_, [&](HeadingPoint sample) {
          reference.prefix.emplace_back(position.x + sample.first, position.y + sample.second);
        });
    if (!std::isfinite(reference.yaw)) {
      ROS_WARN_THROTTLE(2., "RTK start heading needs a local lookahead chord");
      return note(trace, "heading_chord_missing", false);
    }
    if (prefixBlocked(reference.prefix)) {
      ROS_WARN_THROTTLE(2., "RTK start heading path prefix intersects a hard obstacle");
      return note(trace, "heading_reference_blocked", false);
    }
    return true;
  }

  void acquireHeading(HeadingReference reference, double now) {
    bearing_ = reference.yaw;
    heading_side_ = pending_side_;
    heading_prefix_ = std::move(reference.prefix);
    heading_->start(now);
    nav_msgs::Path preview;
    preview.header = reference.local_path.front().header;
    preview.header.stamp = ros::Time::now();
    preview.poses = std::move(reference.local_path);
    local_plan_preview_.publish(preview);
    ROS_INFO("RTK start heading selected from %.2f m of path: %.3f rad", lookahead_, bearing_);
  }

  bool prefixBlocked(const std::vector<HeadingPoint>& prefix) const {
    auto* grid = costmap_->getCostmap();
    std::lock_guard<costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const double step = grid->getResolution() * .5;
    for (size_t i = 1; i < prefix.size(); ++i) {
      const auto& from = prefix[i-1];
      const double dx = prefix[i].first - from.first;
      const double dy = prefix[i].second - from.second;
      const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / step)));
      for (int n = 1; n <= steps; ++n) {
        const double fraction = static_cast<double>(n) / steps;
        unsigned x, y;
        if (!grid->worldToMap(from.first + fraction*dx, from.second + fraction*dy, x, y)) continue;
        const auto cost = grid->getCost(x, y);
        if (cost == costmap_2d::LETHAL_OBSTACLE || cost == costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
          return true;
      }
    }
    return false;
  }

  nav_msgs::Odometry::ConstPtr freshOdometry() {
    std::lock_guard<std::mutex> lock(odom_lock_);
    if (!last_odom_ || last_odom_->header.stamp.isZero()) return {};
    const double age = (ros::Time::now() - last_odom_->header.stamp).toSec();
    return age >= 0. && age <= .5 ? last_odom_ : nav_msgs::Odometry::ConstPtr{};
  }

  double distanceToGoal(const geometry_msgs::PoseStamped& robot) const {
    auto target = goal_;
    if (target.header.frame_id != robot.header.frame_id) {
      target.header.stamp = ros::Time(0);
      try {
        target = tf_->transform(target, robot.header.frame_id, ros::Duration(.02));
      } catch (const tf2::TransformException& error) {
        ROS_WARN_THROTTLE(2., "RTK navigation needs goal TF: %s", error.what());
        return std::numeric_limits<double>::quiet_NaN();
      }
    }
    return std::hypot(target.pose.position.x - robot.pose.position.x,
                      target.pose.position.y - robot.pose.position.y);
  }

  bool cruise(geometry_msgs::Twist& command, ControlTrace* trace) {
    const bool planned = delegate_.computeVelocityCommands(command);
    const auto now = ros::WallTime::now();
    if (!planned) {
      // Brake on the last arc through a local planning miss. Each command
      // still goes through the Guard, and the bridge expires at zero speed.
      if (last_drive_.linear.x <= 0.) return note(trace, "delegate_no_command", false);
      constexpr double braking_rate = 1.0;
      constexpr double maximum_duration = .8;
      const double elapsed = (now - last_drive_at_).toSec();
      const double initial_speed = std::min(last_drive_.linear.x, braking_rate * maximum_duration);
      const double braking_speed = initial_speed - braking_rate * elapsed;
      if (elapsed <= 0. || braking_speed <= 0.) return note(trace, "delegate_brake_expired", false);
      const auto odom = freshOdometry();
      if (!odom) return note(trace, "upstream_brake_odometry_missing", false);
      const double measured = odom->twist.twist.linear.x;
      if (!std::isfinite(measured)) return note(trace, "upstream_brake_odometry_invalid", false);
      const double speed = std::min({braking_speed, measured, last_forward_output_});
      if (speed <= 0.) return note(trace, "delegate_brake_no_forward_speed", false);
      command = geometry_msgs::Twist();
      command.linear.x = speed;
      command.angular.z = last_drive_.angular.z * speed / last_drive_.linear.x;
      if (trace) trace->braking = true;
    }
    if (command.linear.x <= 0.) {
      last_drive_ = command;
      last_forward_output_ = 0.;
      return note(trace, command.angular.z == 0. ? "delegate_zero" : "delegate_rotate", true);
    }
    geometry_msgs::PoseStamped robot;
    if (!costmap_->getRobotPose(robot)) return note(trace, "upstream_robot_pose_missing", false);
    const double distance = distanceToGoal(robot);
    if (!std::isfinite(distance)) return note(trace, "upstream_goal_transform_failed", false);

    // Solve distance = speed * response + speed² / (2 * deceleration).
    // Reduce both components to keep the collision-checked arc's curvature.
    const double margin = approach_decel_ * approach_response_;
    const double cap = std::sqrt(margin * margin + 2. * approach_decel_ * distance) - margin;
    if (command.linear.x > cap) {
      command.angular.z *= cap / command.linear.x;
      command.linear.x = cap;
    }
    last_forward_output_ = command.linear.x;
    if (planned) {
      last_drive_ = command;
      last_drive_at_ = now;
    } else {
      ROS_INFO_THROTTLE(1., "RTK DWA planning gap: braking on the last arc");
    }
    return note(trace, planned ? (cap == 0. ? "approach_cap_zero" : "delegate_command")
                               : "delegate_braking_bridge", true);
  }

  bool differentGoalPosition(const geometry_msgs::PoseStamped& target) const {
    return target.header.frame_id != goal_.header.frame_id ||
        std::hypot(target.pose.position.x - goal_.pose.position.x,
                   target.pose.position.y - goal_.pose.position.y) > 1e-6;
  }

  bool currentGoalMatchesPlan(ControlTrace* trace = nullptr) {
    std::lock_guard<std::mutex> lock(goal_lock_);
    if (trace && current_goal_) trace->current_goal_stamp = current_goal_->header.stamp;
    if (!has_goal_) return note(trace, "upstream_no_plan", false);
    if (!current_goal_) return note(trace, "upstream_no_current_goal", false);
    if (current_goal_->header.stamp != goal_.header.stamp) return note(trace, "goal_stamp_mismatch", false);
    if (differentGoalPosition(*current_goal_)) return note(trace, "goal_pose_mismatch", false);
    return true;
  }

  void onGoal(const geometry_msgs::PoseStamped::ConstPtr& goal) {
    std::lock_guard<std::mutex> lock(goal_lock_);
    current_goal_ = goal;
  }

  void onOdom(const nav_msgs::Odometry::ConstPtr& sample) {
    std::lock_guard<std::mutex> lock(odom_lock_);
    last_odom_ = sample;
  }

  dwa_local_planner::DWAPlannerROS delegate_;
  std::mutex odom_lock_;
  nav_msgs::Odometry::ConstPtr last_odom_;
  std::unique_ptr<StartHeading> heading_;
  ros::Subscriber goals_, odometry_;
  ros::Publisher local_plan_preview_;
  tf2_ros::Buffer* tf_ = nullptr;
  costmap_2d::Costmap2DROS* costmap_ = nullptr;
  geometry_msgs::PoseStamped goal_;
  geometry_msgs::Twist last_drive_;
  ros::WallTime last_drive_at_;
  double last_forward_output_ = 0.;

  SideHysteresis task_axis_;
  std::vector<HeadingPoint> heading_prefix_;
  std::vector<geometry_msgs::PoseStamped> pending_plan_;
  double bearing_ = std::numeric_limits<double>::quiet_NaN();
  int pending_side_ = 0, heading_side_ = 0;
  ros::Publisher command_pub_;
  double trans_stopped_vel_ = .025, theta_stopped_vel_ = .06;
  std::mutex goal_lock_;
  geometry_msgs::PoseStamped::ConstPtr current_goal_;
  std::string xy_tolerance_param_, yaw_tolerance_param_;
  double position_only_tolerance_ = 0.;
  double min_distance_ = .2, lookahead_ = 1.35, tolerance_ = .12;
  double approach_decel_ = .60, approach_response_ = .25;
  double min_obstacle_dist_ = 0., clearance_horizon_ = 1.7;
  bool has_goal_ = false, aligned_ = false;
  bool trace_zero_transitions_ = false;
  std::string last_trace_event_;
  std::set<std::string> reported_trace_events_;
  ros::Time last_trace_goal_;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::HeadingDWAPlanner, nav_core::BaseLocalPlanner)
