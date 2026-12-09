// Run on a dedicated loopback ROS master, with the workspace overlay sourced.
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/cost_values.h>
#include <nav_core/base_global_planner.h>
#include <nav_core/base_local_planner.h>
#include <nav_msgs/GetPlan.h>
#include <pluginlib/class_loader.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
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

void checkGlobalSearchCosts(costmap_2d::Costmap2DROS& map) {
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> plugins("nav_core", "nav_core::BaseGlobalPlanner");
  ros::NodeHandle planner_nh("~/GlobalSearchCosts");
  planner_nh.setParam("use_grid_path", true);
  planner_nh.setParam("old_navfn_behavior", true);
  auto planner = plugins.createInstance("slicer_navigation/GlobalPlanner");
  planner->initialize("GlobalSearchCosts", &map);
  auto& grid = *map.getCostmap();
  const auto start = pose(-.5, .05);
  const auto goal = pose(5., .05, ros::Time::now());
  const auto setCosts = [&grid](unsigned char strip_cost) {
    fill(grid, -20., 20., -20., 20., costmap_2d::FREE_SPACE);
    fill(grid, 1., 3.5, -.65, .65, strip_cost);
  };
  const auto max_offset = [&start](const Plan& plan) {
    double offset = 0.;
    for (const auto& point : plan) {
      offset = std::max(offset, std::abs(point.pose.position.y - start.pose.position.y));
    }
    return offset;
  };
  Plan plan;
  setCosts(costmap_2d::FREE_SPACE);
  require(planner->makePlan(start, goal, plan), "Free reference route failed");
  const double free_offset = max_offset(plan);
  setCosts(costmap_2d::NO_INFORMATION);
  unsigned int sx, sy;
  require(grid.worldToMap(start.pose.position.x, start.pose.position.y, sx, sy), "Start cell missing");
  grid.setCost(sx, sy, 20);
  const auto* cells = grid.getCharMap();
  const std::vector<unsigned char> before(cells, cells + grid.getSizeInCellsX() * grid.getSizeInCellsY());
  require(planner->makePlan(start, goal, plan), "Allowed unknown route failed");
  require(max_offset(plan) <= free_offset + .10, "Unknown strip should route like the free reference");
  require(std::equal(before.begin(), before.end(), cells), "Global planning changed the live costmap");

  setCosts(100);
  require(planner->makePlan(start, goal, plan), "Route around soft inflation failed");
  require(max_offset(plan) > .55, "Planner discarded real soft inflation costs");
  setCosts(costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  require(planner->makePlan(start, goal, plan), "Route around hard inflation failed");
  require(max_offset(plan) > .55, "Planner crossed a hard inflation strip");
  setCosts(costmap_2d::FREE_SPACE);
  fill(grid, 2., 2.2, -20., 20., costmap_2d::LETHAL_OBSTACLE);
  const std::vector<unsigned char> with_wall(cells, cells + before.size());
  require(!planner->makePlan(start, goal, plan), "Planner crossed a sealed lethal wall");
  require(std::equal(with_wall.begin(), with_wall.end(), cells), "Failed search changed the live costmap");

  setCosts(costmap_2d::NO_INFORMATION);
  const std::vector<unsigned char> service_before(cells, cells + before.size());
  nav_msgs::GetPlan service;
  service.request.start = start;
  service.request.goal = goal;
  auto client = planner_nh.serviceClient<nav_msgs::GetPlan>("make_plan");
  require(client.call(service) && !service.response.plan.poses.empty(), "make_plan service used a stale grid");
  require(max_offset(service.response.plan.poses) <= free_offset + .10, "make_plan service used stale costs");
  require(std::equal(service_before.begin(), service_before.end(), cells), "make_plan changed the live costmap");

  ros::NodeHandle("~/GlobalKnownOnly").setParam("allow_unknown", false);
  auto known_only = plugins.createInstance("slicer_navigation/GlobalPlanner");
  known_only->initialize("GlobalKnownOnly", &map);
  fill(grid, 2., 2.2, -20., 20., costmap_2d::NO_INFORMATION);
  require(!known_only->makePlan(start, goal, plan), "allow_unknown=false should reject an unknown wall");
  std::cout << "Global costs: free and unknown routes agree, live grid and obstacle costs are preserved\n";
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


void checkShortLocalPrefix(costmap_2d::Costmap2DROS& map, tf2_ros::Buffer& tf, ros::NodeHandle& nh) {
  pluginlib::ClassLoader<nav_core::BaseLocalPlanner> plugins("nav_core", "nav_core::BaseLocalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/DWAPlannerROS");
  nh.setParam("DWAPlannerROS/xy_goal_tolerance", .20);
  planner->initialize("DWAPlannerROS", &tf, &map);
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
    XmlRpc::XmlRpcValue footprint;
    footprint.setSize(4);
    const double x[] = {-.175, .105, .105, -.175};
    const double y[] = {-.180, -.180, .180, .180};
    for (int i = 0; i < 4; ++i) {
      footprint[i].setSize(2);
      footprint[i][0] = x[i];
      footprint[i][1] = y[i];
    }
    nh.setParam("/ugv/motion/footprint", footprint);
    nh.setParam("GlobalKnownOnly/old_navfn_behavior", true);
    nh.setParam("GlobalPlanner/old_navfn_behavior", true);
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
    checkGlobalSearchCosts(costmap);
    checkRollingExit(costmap);
    checkShortLocalPrefix(costmap, tf, nh);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
