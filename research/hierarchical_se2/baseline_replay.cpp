#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <costmap_2d/costmap_2d_ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_core/base_global_planner.h>
#include <nav_core/base_local_planner.h>
#include <nav_msgs/Odometry.h>
#include <pluginlib/class_loader.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace {

struct Pose {
  double x, y, yaw;
};

struct Grid {
  unsigned width, height;
  double resolution, origin_x, origin_y;
  Pose scene_from_grid;
  std::vector<unsigned char> cells;
};

struct Tracking {
  std::string status = "not_run";
  double seconds = 0.;
  double distance = 0.;
  double initial_v = 0.;
  double initial_w = 0.;
  double final_error = 0.;
  double max_compute_ms = 0.;
  unsigned steps = 0;
};

Pose readPose(std::istream& input) {
  Pose pose;
  if (!(input >> pose.x >> pose.y >> pose.yaw)) throw std::runtime_error("invalid pose");
  return pose;
}

Grid readGrid(std::istream& input, const std::string& path) {
  Grid grid;
  if (!(input >> grid.width >> grid.height >> grid.resolution >> grid.origin_x >> grid.origin_y) ||
      grid.width < 3 || grid.height < 3 || grid.resolution <= 0.) {
    throw std::runtime_error("invalid costmap geometry");
  }
  grid.scene_from_grid = readPose(input);
  grid.cells.resize(static_cast<std::size_t>(grid.width) * grid.height);
  std::ifstream bytes(path, std::ios::binary);
  if (!bytes.read(reinterpret_cast<char*>(grid.cells.data()), grid.cells.size()) ||
      bytes.peek() != std::char_traits<char>::eof()) {
    throw std::runtime_error("costmap byte count differs from geometry");
  }
  return grid;
}

geometry_msgs::PoseStamped stamped(const Pose& pose, const std::string& frame, ros::Time stamp) {
  geometry_msgs::PoseStamped result;
  result.header.frame_id = frame;
  result.header.stamp = stamp;
  result.pose.position.x = pose.x;
  result.pose.position.y = pose.y;
  tf2::Quaternion rotation;
  rotation.setRPY(0., 0., pose.yaw);
  result.pose.orientation = tf2::toMsg(rotation);
  return result;
}

void inject(tf2_ros::Buffer& tf, const std::string& parent, const std::string& child, const Pose& pose) {
  geometry_msgs::TransformStamped transform;
  const auto reference = stamped(pose, parent, ros::Time::now());
  transform.header = reference.header;
  transform.child_frame_id = child;
  transform.transform.translation.x = pose.x;
  transform.transform.translation.y = pose.y;
  transform.transform.rotation = reference.pose.orientation;
  if (!tf.setTransform(transform, "frozen-baseline", true)) throw std::runtime_error("TF injection failed");
}

Pose relocate(const Pose& pose, const Pose& to_from) {
  const double c = std::cos(to_from.yaw), s = std::sin(to_from.yaw);
  return {to_from.x + c * pose.x - s * pose.y, to_from.y + s * pose.x + c * pose.y,
          std::remainder(pose.yaw + to_from.yaw, 2. * M_PI)};
}

Pose inverse(const Pose& transform) {
  const double c = std::cos(transform.yaw), s = std::sin(transform.yaw);
  return {-c * transform.x - s * transform.y, s * transform.x - c * transform.y, -transform.yaw};
}

void restore(costmap_2d::Costmap2DROS& costmap, const Grid& frozen) {
  std::copy(frozen.cells.begin(), frozen.cells.end(), costmap.getCostmap()->getCharMap());
}

void loadGrid(costmap_2d::Costmap2DROS& costmap, const Grid& frozen) {
  costmap.getCostmap()->resizeMap(frozen.width, frozen.height, frozen.resolution,
                                 frozen.origin_x, frozen.origin_y);
  restore(costmap, frozen);
}

using Plan = std::vector<geometry_msgs::PoseStamped>;

class Replay {
 public:
  explicit Replay(const std::string& output)
      : output_(output), global_plugins_("nav_core", "nav_core::BaseGlobalPlanner"),
        local_plugins_("nav_core", "nav_core::BaseLocalPlanner") {
    tf_.setUsingDedicatedThread(true);
  }

  void run(const Grid& global, const Grid* local, const Pose& start, const Pose& goal) {
    ros::NodeHandle node("~");
    std::string global_plugin, local_plugin;
    node.param<std::string>("base_global_planner", global_plugin, "slicer_navigation/GlobalPlanner");
    node.param<std::string>("base_local_planner", local_plugin, "slicer_navigation/DWAPlannerROS");
    inject(tf_, "scene", "frozen_global", global.scene_from_grid);
    if (local) inject(tf_, "scene", "frozen_local", local->scene_from_grid);
    inject(tf_, "scene", "base_link", start);
    costmap_2d::Costmap2DROS global_costmap("global_grid", tf_);
    loadGrid(global_costmap, global);
    auto planner = global_plugins_.createInstance(global_plugin);
    planner->initialize("GlobalPlanner", &global_costmap);
    const auto goal_local = stamped(relocate(goal, inverse(global.scene_from_grid)), "frozen_global",
                                    ros::Time::now());
    auto planFrom = [&](const Pose& robot, Plan& path) {
      restore(global_costmap, global);
      path.clear();
      const auto from = stamped(relocate(robot, inverse(global.scene_from_grid)), "frozen_global",
                                ros::Time::now());
      return planner->makePlan(from, goal_local, path) && !path.empty();
    };
    Plan plan;
    auto before = ros::WallTime::now();
    bool planned = planFrom(start, plan);
    double elapsed_ms = (ros::WallTime::now() - before).toSec() * 1000.;
    double length = 0.;
    double first_heading = 0.;
    bool heading_found = false;
    auto previous = start;
    std::ofstream guide(output_ + "/A.csv");
    guide << std::setprecision(12) << "x,y,yaw\n";
    if (planned) {
      for (const auto& waypoint : plan) {
        const auto& p = waypoint.pose.position;
        const auto sample = relocate({p.x, p.y, tf2::getYaw(waypoint.pose.orientation)}, global.scene_from_grid);
        guide << sample.x << ',' << sample.y << ',' << sample.yaw << '\n';
        length += std::hypot(sample.x - previous.x, sample.y - previous.y);
        if (!heading_found && std::hypot(sample.x - start.x, sample.y - start.y) >= .15) {
          heading_found = true;
          first_heading = std::remainder(std::atan2(sample.y - start.y, sample.x - start.x) - start.yaw, 2. * M_PI);
        }
        previous = sample;
      }
    }
    Tracking tracking;
    if (local && planned) {
      costmap_2d::Costmap2DROS local_costmap("local_grid", tf_);
      loadGrid(local_costmap, *local);
      auto controller = local_plugins_.createInstance(local_plugin);
      controller->initialize("DWAPlannerROS", &tf_, &local_costmap);
      tracking = track(*controller, planFrom, plan, goal_local, start, goal, length);
    }
    std::ofstream report(output_ + "/baseline_native.json");
    report << std::setprecision(12) << "{\n"
           << "\"status\":\"" << (planned ? "planned" : "no_global_plan") << "\",\n"
           << "\"elapsed_ms\":" << elapsed_ms << ",\n"
           << "\"points\":" << plan.size() << ",\n"
           << "\"path_length_m\":" << length << ",\n"
           << "\"first_heading_error_deg\":" << first_heading * 180. / M_PI << ",\n"
           << "\"goal_gap_m\":" << std::hypot(goal.x - previous.x, goal.y - previous.y) << ",\n"
           << "\"dwa\":{\"status\":\"" << tracking.status << "\",\"steps\":" << tracking.steps
           << ",\"sim_seconds\":" << tracking.seconds << ",\"distance_m\":" << tracking.distance
           << ",\"first_v_mps\":" << tracking.initial_v << ",\"first_w_radps\":" << tracking.initial_w
           << ",\"goal_gap_m\":" << tracking.final_error << ",\"max_compute_ms\":" << tracking.max_compute_ms
           << "}\n}\n";
  }

 private:
  template <class Replan>
  Tracking track(nav_core::BaseLocalPlanner& controller, const Replan& replan, const Plan& plan,
                 const geometry_msgs::PoseStamped& stamped_goal, const Pose& start, const Pose& goal,
                 double plan_length) {
    ros::NodeHandle node("~");
    auto goal_pub = node.advertise<geometry_msgs::PoseStamped>("current_goal", 1, true);
    auto odometry = node.advertise<nav_msgs::Odometry>("/baseline_odometry", 1, true);
    const auto connection_deadline = ros::WallTime::now() + ros::WallDuration(2.);
    while ((!goal_pub.getNumSubscribers() || !odometry.getNumSubscribers()) &&
           ros::WallTime::now() < connection_deadline) {
      ros::spinOnce();
      ros::WallDuration(.005).sleep();
    }
    if (!goal_pub.getNumSubscribers() || !odometry.getNumSubscribers()) {
      throw std::runtime_error("DWA did not subscribe to the isolated goal and odometry");
    }
    goal_pub.publish(stamped_goal);
    ros::spinOnce();

    double acceleration, deceleration, angular_acceleration, hz, patience, planner_hz;
    node.param("plant/linear_acceleration", acceleration, .45);
    node.param("plant/linear_deceleration", deceleration, .70);
    node.param("plant/angular_acceleration", angular_acceleration, 1.);
    node.param("controller_frequency", hz, 10.);
    node.param("controller_patience", patience, 15.);
    node.param("planner_frequency", planner_hz, 1.);
    const double dt = 1. / hz;
    const double max_time = std::min(180., 35. + 9. * plan_length);
    double v = 0., w = 0., last_valid = 0., progress_time = 0., last_plan = 0.;
    Pose robot = start, progress_pose = start;
    Tracking result;
    result.status = "simulation_timeout";
    controller.setPlan(plan);
    std::ofstream track(output_ + "/A_dwa.csv");
    track << std::setprecision(12) << "x,y,yaw,t,v,w,cmd_v,cmd_w,valid\n";
    for (double t = 0.; t <= max_time; t += dt) {
      inject(tf_, "scene", "base_link", robot);
      nav_msgs::Odometry sample;
      sample.header.stamp = ros::Time::now();
      sample.header.frame_id = "scene";
      sample.child_frame_id = "base_link";
      sample.pose.pose = stamped(robot, "scene", sample.header.stamp).pose;
      sample.twist.twist.linear.x = v;
      sample.twist.twist.angular.z = w;
      odometry.publish(sample);
      // Drain same-process odometry callbacks before the plugin reads feedback.
      ros::spinOnce();
      if (planner_hz > 0. && t - last_plan >= 1. / planner_hz) {
        Plan replacement;
        if (replan(robot, replacement)) controller.setPlan(replacement);
        last_plan = t;
      }
      if (controller.isGoalReached()) {
        result.status = "reached_in_ideal_plant";
        track << robot.x << ',' << robot.y << ',' << robot.yaw << ',' << t << ','
              << v << ',' << w << ",0,0,1\n";
        break;
      }
      geometry_msgs::Twist command;
      const auto before = ros::WallTime::now();
      const bool valid = controller.computeVelocityCommands(command);
      result.max_compute_ms = std::max(result.max_compute_ms, (ros::WallTime::now() - before).toSec() * 1000.);
      if (valid) last_valid = t;
      else command = geometry_msgs::Twist();
      if (result.steps == 0) {
        result.initial_v = command.linear.x;
        result.initial_w = command.angular.z;
      }
      track << robot.x << ',' << robot.y << ',' << robot.yaw << ',' << t << ','
            << v << ',' << w << ',' << command.linear.x << ',' << command.angular.z << ',' << valid << '\n';
      if (!valid && t - last_valid >= patience) {
        result.status = "local_planner_patience_exceeded";
        break;
      }
      if (std::hypot(robot.x - progress_pose.x, robot.y - progress_pose.y) > .05) {
        progress_pose = robot;
        progress_time = t;
      }
      if (t - progress_time >= 20.) {
        result.status = "no_translation_progress";
        break;
      }
      const double next_v = v + std::clamp(command.linear.x - v, -deceleration * dt, acceleration * dt);
      const double next_w = w + std::clamp(command.angular.z - w, -angular_acceleration * dt,
                                            angular_acceleration * dt);
      const double travel = (v + next_v) * dt / 2.;
      const double angle = (w + next_w) * dt / 2.;
      const double chord = std::abs(angle) < 1.e-9 ? travel : travel * 2. * std::sin(angle / 2.) / angle;
      robot.x += chord * std::cos(robot.yaw + angle / 2.);
      robot.y += chord * std::sin(robot.yaw + angle / 2.);
      robot.yaw = std::remainder(robot.yaw + angle, 2. * M_PI);
      v = next_v;
      w = next_w;
      result.distance += std::abs(travel);
      result.seconds = t + dt;
      ++result.steps;
    }
    if (result.status == "simulation_timeout") {
      track << robot.x << ',' << robot.y << ',' << robot.yaw << ',' << result.seconds << ','
            << v << ',' << w << ",0,0,0\n";
    }
    result.final_error = std::hypot(robot.x - goal.x, robot.y - goal.y);
    return result;
  }

  std::string output_;
  tf2_ros::Buffer tf_;
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> global_plugins_;
  pluginlib::ClassLoader<nav_core::BaseLocalPlanner> local_plugins_;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc != 5) {
    std::cerr << "usage: baseline_replay MANIFEST GLOBAL_BYTES LOCAL_BYTES_OR_DASH OUTPUT\n";
    return 2;
  }
  try {
    std::ifstream config(argv[1]);
    const auto start = readPose(config);
    const auto goal = readPose(config);
    const auto global = readGrid(config, argv[2]);
    const bool has_local = std::string(argv[3]) != "-";
    std::unique_ptr<Grid> local;
    if (has_local) local = std::make_unique<Grid>(readGrid(config, argv[3]));
    ros::init(argc, argv, "slicer_hierarchical_baseline");
    Replay replay(argv[4]);
    replay.run(global, local.get(), start, goal);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
