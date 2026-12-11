// In-process Nav2 lifecycle plugin bench. Only simulated state enters via stdin.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
#include <sys/resource.h>
#include <unistd.h>
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/goal_checker.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using Costmap = nav2_costmap_2d::Costmap2DROS;
using Pose = geometry_msgs::msg::PoseStamped;
using Clock = std::chrono::steady_clock;

struct Request {
  int width, height, changed, replan;
  double resolution, x0, y0, x, y, yaw, v, w, gx, gy, gyaw;
};

Pose makePose(rclcpp::Time stamp, double x, double y, double angle) {
  Pose p;
  p.header.stamp = stamp;
  p.header.frame_id = "world";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(angle / 2);
  p.pose.orientation.w = std::cos(angle / 2);
  return p;
}

auto makeMap(const std::string & name) {
  auto m = std::make_shared<Costmap>(name);
  m->set_parameters({
    rclcpp::Parameter("global_frame", "world"), rclcpp::Parameter("footprint_padding", 0.0),
    rclcpp::Parameter("footprint", "[[-0.175,-0.18],[0.105,-0.18],[0.105,0.18],[-0.175,0.18]]"),
    rclcpp::Parameter("plugins", std::vector<std::string>{}), rclcpp::Parameter("track_unknown_space", true)});
  if (m->on_configure(rclcpp_lifecycle::State()) != nav2_util::CallbackReturn::SUCCESS)
    throw std::runtime_error("cannot configure costmap");
  return m;
}

void copyMap(Costmap & map, const std::vector<unsigned char> & cells,
             const Request & r, int x, int y, int w, int h) {
  auto m = map.getCostmap();
  const double x0 = r.x0 + x * r.resolution, y0 = r.y0 + y * r.resolution;
  if (static_cast<int>(m->getSizeInCellsX()) != w || static_cast<int>(m->getSizeInCellsY()) != h ||
      m->getResolution() != r.resolution || m->getOriginX() != x0 || m->getOriginY() != y0)
    map.getLayeredCostmap()->resizeMap(w, h, r.resolution, x0, y0);
  for (int row = 0; row < h; ++row)
    std::copy_n(cells.data() + (row+y)*r.width+x, w, m->getCharMap()+row*w);
}

int main(int argc, char** argv) {
  if (argc != 5) return 2;
  FILE * reply = fdopen(dup(STDOUT_FILENO), "w");
  dup2(STDERR_FILENO, STDOUT_FILENO);
  try {
    const std::string file = argv[1], kind = argv[2];
    const bool lattice = kind.find("lattice") != std::string::npos;
    const bool mppi = kind.find("mppi") != std::string::npos;
    const double xy = std::stod(argv[3]), yaw = std::stod(argv[4]);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("slicer_nav2_bench");
    auto global = makeMap("global_grid"), local = makeMap("local_grid");
    auto tf = local->getTfBuffer();
    auto param = [&](const auto & key, const auto & val) { node->declare_parameter(key, val); };
    param("Grid.allow_unknown", false);
    param("Grid.tolerance", xy);
    param("Grid.max_planning_time", 2.0);
    param("Grid.use_final_approach_orientation", yaw < 0);
    if (lattice) {
      param("Grid.lattice_filepath", ament_index_cpp::get_package_share_directory("nav2_smac_planner") +
            "/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json");
      param("Grid.allow_reverse_expansion", true);
    }
    param("Goal.xy_goal_tolerance", xy);
    param("Goal.yaw_goal_tolerance", yaw < 0 ? M_PI+.01 : yaw);
    param("Follow.desired_linear_vel", .5);
    param("Follow.rotate_to_heading_angular_vel", .8);
    param("Follow.max_angular_accel", 1.0);
    param("Follow.batch_size", 400);
    param("Follow.time_steps", 32);
    param("Follow.model_dt", .1);
    param("Follow.vx_max", .5);
    param("Follow.vx_min", -.08);
    param("Follow.wz_max", .85);
    param("Follow.ax_max", .45);
    param("Follow.ax_min", -.70);
    param("Follow.az_max", 1.);
    param("Follow.critics", std::vector<std::string>{"ConstraintCritic", "CostCritic", "GoalCritic",
          "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic"});
    param("Follow.CostCritic.consider_footprint", true);
    param("controller_frequency", 10.0);
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> planners("nav2_core","nav2_core::GlobalPlanner");
    pluginlib::ClassLoader<nav2_core::Controller> controllers("nav2_core","nav2_core::Controller");
    pluginlib::ClassLoader<nav2_core::GoalChecker> goals("nav2_core","nav2_core::GoalChecker");
    auto planner = planners.createSharedInstance(lattice ? "nav2_smac_planner::SmacPlannerLattice" :
                                                  "nav2_smac_planner::SmacPlanner2D");
    auto controller = controllers.createSharedInstance(mppi ? "nav2_mppi_controller::MPPIController" :
                       "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController");
    auto goal = goals.createSharedInstance("nav2_controller::SimpleGoalChecker");
    std::vector<unsigned char> cells;
    bool initialized = false;
    nav_msgs::msg::Path path;
    fprintf(reply, "READY\n"); fflush(reply);
    Request r;
    while (std::cin >> r.width >> r.height >> r.resolution >> r.x0 >> r.y0 >> r.x >> r.y >> r.yaw
           >> r.v >> r.w >> r.gx >> r.gy >> r.gyaw >> r.changed >> r.replan) {
      if (r.width < 3 || r.height < 3 || r.resolution <= 0) throw std::runtime_error("invalid map");
      if (lattice && std::abs(r.resolution - .05) > 1e-6)
        throw std::runtime_error("stock differential primitives require 5 cm map");
      const auto robot = makePose(node->now(),r.x,r.y,r.yaw);
      const auto target = makePose(node->now(),r.gx,r.gy,r.gyaw);
      geometry_msgs::msg::TransformStamped t;
      t.header = robot.header; t.child_frame_id = "base_link";
      t.transform.translation.x = r.x; t.transform.translation.y = r.y;
      t.transform.rotation = robot.pose.orientation;
      tf->setTransform(t,"sim",true);
      if (r.changed) {
        cells.resize(static_cast<size_t>(r.width)*r.height);
        std::ifstream in(file,std::ios::binary);
        if (!in.read(reinterpret_cast<char*>(cells.data()), cells.size())) throw std::runtime_error("short grid");
      }
      if (cells.size()!=static_cast<size_t>(r.width)*r.height) throw std::runtime_error("geometry changed");
      if (r.replan || !initialized) copyMap(*global,cells,r,0,0,r.width,r.height);
      const int w = std::min(r.width, int(std::ceil(6/r.resolution)));
      const int h = std::min(r.height, int(std::ceil(6/r.resolution)));
      const int ix = std::clamp(int(std::floor((r.x-r.x0)/r.resolution))-w/2,0,r.width-w);
      const int iy = std::clamp(int(std::floor((r.y-r.y0)/r.resolution))-h/2,0,r.height-h);
      copyMap(*local,cells,r,ix,iy,w,h);
      if (!initialized) {
        planner->configure(node,"Grid",tf,global); planner->activate();
        controller->configure(node,"Follow",tf,local); controller->activate();
        goal->initialize(node,"Goal",local);
        initialized = true;
      }
      geometry_msgs::msg::Twist speed;
      speed.linear.x = r.v; speed.angular.z = r.w;
      double plan_ms = 0, control_ms = 0;
      if (r.replan) {
        path.poses.clear();
        auto before = Clock::now();
        try {
          path = planner->createPlan(robot,target,[]{return false;});
          if (!path.poses.empty()) controller->setPlan(path);
        } catch (const std::exception & e) { std::cerr << e.what() << '\n'; }
        goal->reset();
        plan_ms = std::chrono::duration<double,std::milli>(Clock::now()-before).count();
      }
      geometry_msgs::msg::Twist command;
      bool valid = false, reached = false;
      if (!path.poses.empty()) {
        auto before = Clock::now();
        reached = goal->isGoalReached(robot.pose,target.pose,speed);
        if (reached) valid = true;
        else try {
          command = controller->computeVelocityCommands(robot,speed,goal.get()).twist;
          valid = true;
        } catch (const std::exception & e) { std::cerr << e.what() << '\n'; }
        control_ms = std::chrono::duration<double,std::milli>(Clock::now()-before).count();
      }
      rusage u{}; getrusage(RUSAGE_SELF,&u);
      const double cpu = u.ru_utime.tv_sec+u.ru_stime.tv_sec+(u.ru_utime.tv_usec+u.ru_stime.tv_usec)*1.e-6;
      fprintf(reply,"{\"valid\":%d,\"global_valid\":%d,\"goal_reached\":%d,\"vx\":%.9g,\"wz\":%.9g,"
              "\"plan_ms\":%.8f,\"control_ms\":%.8f,\"cpu_s\":%.6f,\"rss_kib\":%ld,\"global_plan\":[",
              valid,!path.poses.empty(),reached,command.linear.x,command.angular.z,plan_ms,control_ms,cpu,u.ru_maxrss);
      if (r.replan) for (size_t i=0;i<path.poses.size();++i)
        fprintf(reply,"%s[%.7f,%.7f]",i?",":"",path.poses[i].pose.position.x,path.poses[i].pose.position.y);
      fprintf(reply,"]}\n"); fflush(reply);
    }
    if (initialized) {
      controller->deactivate(); controller->cleanup(); planner->deactivate(); planner->cleanup();
    }
    // Release node-owned callback handles while the plugin libraries are still mapped.
    goal.reset();
    controller.reset();
    planner.reset();
    tf.reset();
    local.reset();
    global.reset();
    node.reset();
    rclcpp::shutdown();
  } catch (const std::exception & e) { std::cerr << e.what() << '\n'; return 2; }
  return 0;
}
