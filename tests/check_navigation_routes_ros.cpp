// Run on a dedicated loopback ROS master, with the workspace overlay sourced.
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/cost_values.h>
#include <nav_core/base_global_planner.h>
#include <nav_core/base_local_planner.h>
#include <pluginlib/class_loader.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

using Plan = std::vector<geometry_msgs::PoseStamped>;

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

geometry_msgs::PoseStamped pose(double x, double y, ros::Time stamp = {}) {
  geometry_msgs::PoseStamped value;
  value.header.frame_id = "map";
  value.header.stamp = stamp;
  value.pose.position.x = x;
  value.pose.position.y = y;
  value.pose.orientation.w = 1.;
  return value;
}

void fill(costmap_2d::Costmap2D& grid, double x0, double x1, double y0, double y1,
          unsigned char cost) {
  for (unsigned y = 0; y < grid.getSizeInCellsY(); ++y) {
    for (unsigned x = 0; x < grid.getSizeInCellsX(); ++x) {
      double wx, wy;
      grid.mapToWorld(x, y, wx, wy);
      if (wx >= x0 && wx <= x1 && wy >= y0 && wy <= y1) grid.setCost(x, y, cost);
    }
  }
}

void checkRollingExit(costmap_2d::Costmap2DROS& map) {
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> plugins("nav_core", "nav_core::BaseGlobalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/GlobalPlanner");
  planner->initialize("GlobalPlanner", &map);
  auto& grid = *map.getCostmap();
  fill(grid, -20., 20., -20., 20., 0);
  // The closest exit to the true target is across an unbroken wall.
  fill(grid, 2., 2.2, -5., 5., 254);
  const auto start = pose(-.5, 0.);
  const auto goal = pose(14., 1., ros::Time::now());
  Plan plan;
  require(planner->makePlan(start, goal, plan), "Outside goal should plan to a reachable edge");
  const auto& edge = plan.back();
  require(edge.header.stamp == goal.header.stamp, "Window-edge route lost the private goal timestamp");
  require(edge.pose.position.x < 2. && std::abs(edge.pose.position.y) > 4.0,
          "Window-edge search targeted the unreachable side of a solid wall");
  // All reachable exits are now behind the start: the east wall and
  // two horizontal walls leave only a passage through the west edge.
  fill(grid, -20., 2.2, 3., 3.2, 254);
  fill(grid, -20., 2.2, -3.2, -3., 254);
  require(planner->makePlan(start, goal, plan), "A route may first have to move away from its goal");
  require(plan.back().pose.position.x < -2.5, "Exit behind the start was not selected");
  fill(grid, -1., 0., -.5, .5, 254);
  require(!planner->makePlan(start, goal, plan), "Occupied start must still be rejected");
  std::cout << "Global route: searched the reachable window edge behind a wall\n";
}


void checkCorridor(costmap_2d::Costmap2DROS& map, ros::NodeHandle& nh) {
  nh.setParam("CorridorPlanner/neutral_cost", 50);
  nh.setParam("CorridorPlanner/cost_factor", 1.0);
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> plugins("nav_core", "nav_core::BaseGlobalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/GlobalPlanner");
  planner->initialize("CorridorPlanner", &map);
  auto& grid = *map.getCostmap();
  for (double width : {.8, .4}) {
    // Two long walls and their configured 0.32 m inflation; the outside
    // route is open but longer than the 0.80 m center passage.
    for (unsigned y = 0; y < grid.getSizeInCellsY(); ++y) {
      for (unsigned x = 0; x < grid.getSizeInCellsX(); ++x) {
        double wx, wy;
        grid.mapToWorld(x, y, wx, wy);
        const double dx = std::max(0., std::max(-wx, wx - 6.));
        const double dy = std::min(std::abs(wy - width / 2.), std::abs(wy + width / 2.));
        const double distance = std::hypot(dx, dy);
        unsigned char cost = 0;
        if (distance <= .051) cost = 254;
        else if (distance <= .20) cost = 253;
        else if (distance <= .32) cost = static_cast<unsigned char>(
            252. * std::exp(-8. * (distance - .20)));
        grid.setCost(x, y, cost);
      }
    }
    Plan plan;
    require(planner->makePlan(pose(-.5, 0.), pose(7., 0.), plan), "Corridor or outside route missing");
    bool through = false;
    for (const auto& point : plan) {
      if (point.pose.position.x > 2.5 && point.pose.position.x < 3.5 &&
          std::abs(point.pose.position.y) < width / 2.) through = true;
    }
    require(through == (width == .8),
            "Planner failed to use the 0.80 m passage or entered the 0.40 m gap");
  }
  std::cout << "Global route: 0.80 m passage selected; 0.40 m gap rejected\n";
}


void checkShortLocalPrefix(costmap_2d::Costmap2DROS& map, tf2_ros::Buffer& tf, ros::NodeHandle& nh) {
  pluginlib::ClassLoader<nav_core::BaseLocalPlanner> plugins("nav_core", "nav_core::BaseLocalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/TebLocalPlannerROS");
  nh.setParam("TebLocalPlannerROS/xy_goal_tolerance", .20);
  planner->initialize("TebLocalPlannerROS", &tf, &map);
  auto& grid = *map.getCostmap();
  fill(grid, -20., 20., -20., 20., 0);
  fill(grid, -.35, 20., -20., 20., costmap_2d::NO_INFORMATION);
  const auto goal = pose(1., 0., ros::Time::now());
  require(planner->setPlan({pose(-.5, 0.), pose(-.40, 0.), goal}), "Provisional plan was rejected at setPlan");
  auto topic = nh.advertise<geometry_msgs::PoseStamped>("current_goal", 1, true);
  topic.publish(goal);
  geometry_msgs::Twist command;
  const auto deadline = ros::WallTime::now() + ros::WallDuration(2.);
  bool failed = false;
  while (ros::WallTime::now() < deadline) {
    if (!planner->computeVelocityCommands(command)) {
      failed = true;
      break;
    }
    ros::WallDuration(.02).sleep();
  }
  require(failed, "A provisional endpoint within XY tolerance must ask move_base to replan");
  require(command.linear.x == 0. && command.angular.z == 0., "Blocked provisional endpoint emitted motion");
  require(!planner->isGoalReached(), "Provisional endpoint was reported as the real goal");
  std::cout << "Local route: rejected XY latch at a short provisional prefix\n";
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "slicer_route_regression");
  try {
    ros::NodeHandle nh("~");
    nh.setParam("grid/global_frame", "map");
    nh.setParam("grid/robot_base_frame", "base_link");
    nh.setParam("grid/update_frequency", 0.);
    nh.setParam("grid/rolling_window", true);
    nh.setParam("grid/footprint", "[[-0.145,-0.12],[0.20,-0.12],[0.20,0.12],[-0.145,0.12]]");
    XmlRpc::XmlRpcValue no_layers;
    no_layers.setSize(0);
    nh.setParam("grid/plugins", no_layers);
    ros::AsyncSpinner spinner(2);
    spinner.start();
    tf2_ros::Buffer tf;
    tf.setUsingDedicatedThread(true);
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "base_link";
    transform.transform.translation.x = -.5;
    transform.transform.rotation.w = 1.;
    require(tf.setTransform(transform, "route-test", true), "initial TF rejected");
    costmap_2d::Costmap2DROS costmap("grid", tf);
    costmap.getCostmap()->resizeMap(120, 100, .10, -3., -5.);
    checkRollingExit(costmap);
    checkCorridor(costmap, nh);
    checkShortLocalPrefix(costmap, tf, nh);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
