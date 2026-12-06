// Run on a dedicated loopback ROS master, with the workspace overlay sourced.
#include <costmap_2d/cost_values.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/Path.h>
#include <pluginlib/class_loader.hpp>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <iostream>
#include <mutex>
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
  fill(grid, -1., 0., -.5, .5, 254);
  require(!planner->makePlan(start, goal, plan), "Occupied start must still be rejected");
  std::cout << "Global route: searched the reachable window edge behind a wall\n";
}

void checkOpenCorridor(costmap_2d::Costmap2DROS& map) {
  ros::NodeHandle nh("~");
  nh.setParam("CompetitionGlobalPlanner/use_grid_path", true);
  nh.setParam("CompetitionGlobalPlanner/old_navfn_behavior", true);
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> plugins("nav_core", "nav_core::BaseGlobalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/GlobalPlanner");
  planner->initialize("CompetitionGlobalPlanner", &map);

  std::mutex mutex;
  std::condition_variable plan_received;
  nav_msgs::Path::ConstPtr published_plan;
  auto subscription = nh.subscribe<nav_msgs::Path>("CompetitionGlobalPlanner/plan", 1,
      [&](const nav_msgs::Path::ConstPtr& message) {
        std::lock_guard<std::mutex> lock(mutex);
        published_plan = message;
        plan_received.notify_one();
      });
  const auto deadline = ros::WallTime::now() + ros::WallDuration(3.);
  while (subscription.getNumPublishers() == 0 && ros::WallTime::now() < deadline) {
    ros::WallDuration(.02).sleep();
  }
  require(subscription.getNumPublishers() == 1, "Global plan topic did not connect");

  auto& grid = *map.getCostmap();
  const auto start = pose(-.53, .027);
  auto goal = pose(6.07, .17, ros::Time::now());
  goal.pose.orientation.z = std::sin(.30);
  goal.pose.orientation.w = std::cos(.30);
  const double slope = (goal.pose.position.y - start.pose.position.y) /
      (goal.pose.position.x - start.pose.position.x);
  const auto lateral_offset = [&](const geometry_msgs::Point& point) {
    return point.y - start.pose.position.y - slope * (point.x - start.pose.position.x);
  };

  fill(grid, -20., 20., -20., 20., costmap_2d::NO_INFORMATION);
  // A known side route parallels a direct connection with an observed prefix.
  fill(grid, -.9, 6.4, .8, 1.2, costmap_2d::FREE_SPACE);
  fill(grid, -.9, 1.7, -.5, .9, costmap_2d::FREE_SPACE);
  fill(grid, 5.6, 6.4, -.5, .9, costmap_2d::FREE_SPACE);
  Plan plan;
  require(planner->makePlan(start, goal, plan) && plan.size() > 2,
          "An observed prefix should permit a direct route into unknown space");
  require(plan.front().pose.position.x == start.pose.position.x &&
              plan.front().pose.position.y == start.pose.position.y,
          "Direct plan must begin at the exact requested start");
  require(plan.back().pose.position.x == goal.pose.position.x &&
              plan.back().pose.position.y == goal.pose.position.y &&
              plan.back().pose.orientation == goal.pose.orientation &&
              plan.back().header.stamp == goal.header.stamp,
          "Direct plan must retain the exact goal position, orientation and stamp");
  for (const auto& point : plan) {
    require(std::abs(lateral_offset(point.pose.position)) < 1e-8,
            "Known detour still dominates an open corridor");
  }
  {
    std::unique_lock<std::mutex> lock(mutex);
    require(plan_received.wait_for(lock, std::chrono::seconds(3), [&] { return !!published_plan; }),
            "Direct global plan was not published");
    require(published_plan->header.frame_id == "map" && published_plan->poses == plan,
            "Published direct global plan differs from the returned route");
  }
  unsigned int mx, my;
  require(grid.worldToMap(3., .10, mx, my) && grid.getCost(mx, my) == costmap_2d::NO_INFORMATION,
          "Planning changed the live unknown region");

  // A soft inflated cell within one grid cell of the centerline blocks the shortcut.
  fill(grid, 2., 2.3, .14, .16, 150);
  require(planner->makePlan(start, goal, plan) && plan.size() > 2,
          "The regular planner should find a route near inflated space");
  require(std::abs(lateral_offset(plan.front().pose.position)) > 1e-8,
          "Direct route ignored soft inflation next to the centerline");

  fill(grid, 2., 2.3, -.6, .6, costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  require(planner->makePlan(start, goal, plan), "Should detour around a known obstacle");
  bool detoured = false;
  for (const auto& point : plan) {
    if (point.pose.position.x < 2.05 || point.pose.position.x > 2.25) continue;
    require(std::abs(point.pose.position.y) > .55, "Plan crosses a known inscribed obstacle");
    detoured = true;
  }
  require(detoured, "Detour never reached the far side of the obstacle");
  require(plan.back().header.stamp == goal.header.stamp, "Detour lost the goal timestamp");

  fill(grid, -.95, 1.2, -.6, .6, costmap_2d::NO_INFORMATION);
  fill(grid, 2., 2.3, -.6, .6, costmap_2d::NO_INFORMATION);
  require(planner->makePlan(start, goal, plan) && plan.size() > 2,
          "The regular planner should still route from an unknown-only start");
  require(std::abs(lateral_offset(plan.front().pose.position)) > 1e-8,
          "An unknown-only start incorrectly enabled the direct route");
  subscription.shutdown();
  std::cout << "Global route: published a direct path with observed start and kept graph fallback\n";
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
    checkOpenCorridor(costmap);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
