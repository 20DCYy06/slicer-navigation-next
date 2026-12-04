// Run on a dedicated loopback ROS master, with the workspace overlay sourced.
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_global_planner.h>
#include <pluginlib/class_loader.hpp>
#include <slicer_navigation/field_commitment.h>
#include <std_msgs/UInt64.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <iostream>
#include <stdexcept>

using Plan = std::vector<geometry_msgs::PoseStamped>;
using slicer_navigation::Point2;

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

int side(const Plan& plan) {
  slicer_navigation::SideHysteresis axis;
  axis.reset({-.5, 0.}, {5.5, 0.});
  std::vector<Point2> points;
  for (const auto& p : plan) points.emplace_back(p.pose.position.x, p.pose.position.y);
  return axis.classify(points);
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

void checkGlobal(costmap_2d::Costmap2DROS& map) {
  ros::NodeHandle nh("~GlobalPlanner");
  nh.setParam("continuity_cost/enabled", true);
  nh.setParam("task_side_hysteresis", true);
  nh.setParam("smoothing/observed_prefix", true);
  nh.setParam("continuity_cost/tracking_reserve_m", .10);
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> plugins("nav_core", "nav_core::BaseGlobalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/BSplineGlobalPlanner");
  planner->initialize("GlobalPlanner", &map);
  auto& grid = *map.getCostmap();
  const auto start = pose(-.5, 0.);
  auto goal = pose(5.5, 0., ros::Time::now());
  Plan plan;
  for (int initial_side : {-1, 1}) {
    fill(grid, -20., 20., -20., 20., 0);
    fill(grid, 2., 3.3, -.6, .6, 254);
    if (initial_side > 0) fill(grid, 1.65, 3.7, -1.4, -.65, 70);
    else fill(grid, 1.65, 3.7, .65, 1.4, 70);
    goal.header.stamp = ros::Time::now();
    require(planner->makePlan(start, goal, plan) && side(plan) == initial_side,
            "Initial route selected the wrong side");
    // The unknown stripe cuts the reference before the split. A new point
    // blocks the old line itself while leaving room to replan on its side.
    const auto old_route_point = std::find_if(plan.begin(), plan.end(), [](const auto& waypoint) {
      return waypoint.pose.position.x >= 1.80;
    });
    require(old_route_point != plan.end(), "Old route lacks a point near the rectangle");
    unsigned blocked_x, blocked_y;
    require(grid.worldToMap(old_route_point->pose.position.x, old_route_point->pose.position.y,
                           blocked_x, blocked_y), "Old-route test point is off the map");
    for (int cycle = 0; cycle < 4; ++cycle) {
      fill(grid, 1.65, 3.7, .65, 1.4, cycle % 2 == 0 ? 55 : 0);
      fill(grid, 1.65, 3.7, -1.4, -.65, cycle % 2 == 0 ? 0 : 55);
      fill(grid, .05, .18, -1.0, 1.0, 255);
      grid.setCost(blocked_x, blocked_y, 254);
      require(planner->makePlan(start, goal, plan) && side(plan) == initial_side,
              "Cutting the old reference caused a side change");
    }
    // An obstacle from the rectangle to the observed grid boundary cuts off
    // the remembered corridor, while the opposite corridor stays accessible.
    if (initial_side > 0) fill(grid, 2.55, 2.85, 0., 5., 254);
    else fill(grid, 2.55, 2.85, -5., 0., 254);
    require(planner->makePlan(start, goal, plan) && side(plan) == -initial_side,
            "The planner did not leave the blocked side");
    require(planner->makePlan(start, goal, plan) && side(plan) == -initial_side,
            "The planner did not remember the replacement side");
  }
  std::cout << "Global route: symmetric rectangle retained LEFT/RIGHT, "
               "one-sided closure escaped to the opposite corridor\n";
}

double fixtureRouteCost(const costmap_2d::Costmap2D& grid, const Plan& plan) {
  std::vector<Point2> points;
  for (const auto& p : plan) points.emplace_back(p.pose.position.x, p.pose.position.y);
  const auto samples = slicer_navigation::routeSamples(
      points, grid.getResolution() * .5, slicer_navigation::routeLength(points));
  double total = 0.;
  for (size_t i = 1; i < samples.size(); ++i) {
    const auto middle = (samples[i-1] + samples[i]) * .5;
    unsigned x, y;
    require(grid.worldToMap(middle.x, middle.y, x, y) && grid.getCost(x, y) < 253,
            "Strict-side fixture route is outside the grid or occupied");
    // The fixture enables only normalized obstacle cost (weight 1.0).
    const auto byte = std::round((50. / .8) * grid.getCost(x, y) / 252.);
    total += slicer_navigation::norm(samples[i] - samples[i-1]) * (50. + .8 * byte);
  }
  return total;
}

void checkStrictSide(costmap_2d::Costmap2DROS& map) {
  ros::NodeHandle nh("~GlobalPlanner");
  nh.setParam("continuity_cost/enabled", true);
  nh.setParam("task_side_hysteresis", true);
  nh.setParam("continuity_cost/weight", 0.);
  nh.setParam("continuity_cost/obstacle_weight", 1.);
  nh.setParam("continuity_cost/obstacle_soft_radius_m", 0.);
  nh.setParam("continuity_cost/tracking_reserve_m", .10);
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> plugins("nav_core", "nav_core::BaseGlobalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/BSplineGlobalPlanner");
  planner->initialize("GlobalPlanner", &map);
  ros::NodeHandle node("~");
  const auto cache_refresh = node.advertise<std_msgs::UInt64>("map_cache_epoch", 1);
  auto& grid = *map.getCostmap();
  const auto start = pose(-.5, 0.);
  auto goal = pose(5.5, 0., ros::Time::now());

  fill(grid, -20., 20., -20., 20., 0);
  fill(grid, -20., 20., -20., -.15, 252);
  fill(grid, .65, 4.35, -.6, .6, 254);
  Plan initial;
  require(planner->makePlan(start, goal, initial) && side(initial) == 1,
          "Strict-side fixture did not initially lock left");

  // Reverse the cost preference using traversable costs on both sides.
  fill(grid, -20., 20., -20., 20., 0);
  fill(grid, -20., 20., .15, 20., 140);
  fill(grid, .65, 4.35, -.6, .6, 254);
  Plan before_refresh;
  require(planner->makePlan(start, goal, before_refresh) && side(before_refresh) == 1,
          "A higher cost alone switched away from the feasible locked side");

  for (int attempt = 0; cache_refresh.getNumSubscribers() == 0 && attempt < 100; ++attempt)
    ros::WallDuration(.01).sleep();
  require(cache_refresh.getNumSubscribers() > 0, "Planner cache-refresh subscriber did not connect");
  std_msgs::UInt64 version;
  version.data = 1;
  cache_refresh.publish(version);
  ros::WallDuration(.2).sleep();
  Plan after_refresh;
  require(planner->makePlan(start, goal, after_refresh) && side(after_refresh) == 1,
          "Map cache refresh switched away from the feasible locked side");

  goal.header.stamp = ros::Time::now();
  Plan fresh;
  require(planner->makePlan(start, goal, fresh) && side(fresh) == -1,
          "A new goal did not reset the remembered side");
  const double ratio = fixtureRouteCost(grid, after_refresh) / fixtureRouteCost(grid, fresh);
  require(ratio >= 1.50 && ratio <= 1.55, "Strict-side fixture cost ratio must be close to 1.50x");
  std::cout << "Global route: kept the feasible locked side at " << ratio
            << "x cost across a map cache refresh; a new goal chose the cheaper side\n";
}

void checkGlobalBodyClearance(costmap_2d::Costmap2DROS& map) {
  ros::NodeHandle nh("~GlobalPlanner");
  nh.setParam("continuity_cost/min_body_clearance_m", .30);
  pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> plugins("nav_core", "nav_core::BaseGlobalPlanner");
  auto planner = plugins.createInstance("slicer_navigation/BSplineGlobalPlanner");
  planner->initialize("GlobalPlanner", &map);
  auto& grid = *map.getCostmap();
  fill(grid, -20., 20., -20., 20., 0);
  fill(grid, -.51, -.39, .41, .49, 254);
  Plan plan;
  require(!planner->makePlan(pose(-.5, 0.), pose(5.5, 0., ros::Time::now()), plan),
          "Global search admitted a start inside the body-edge clearance");
  fill(grid, -20., 20., -20., 20., 0);
  fill(grid, -.51, -.39, .71, .79, 254);
  require(planner->makePlan(pose(-.5, 0.), pose(5.5, 0., ros::Time::now()), plan),
          "Global search rejected a start with clear space beyond the body margin");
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
    checkGlobal(costmap);
    checkStrictSide(costmap);
    checkGlobalBodyClearance(costmap);
    checkRollingExit(costmap);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
