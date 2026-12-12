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
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_regulated_pure_pursuit_controller/collision_checker.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using Costmap = nav2_costmap_2d::Costmap2DROS;
using Pose = geometry_msgs::msg::PoseStamped;
using Clock = std::chrono::steady_clock;
namespace rpp = nav2_regulated_pure_pursuit_controller;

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

auto makeMap(const std::string & name, bool inflate) {
  auto m = std::make_shared<Costmap>(name);
  std::vector<std::string> layers;
  if (inflate) {
    layers.emplace_back("inflation_layer");
    m->declare_parameter("inflation_layer.plugin", std::string("nav2_costmap_2d::InflationLayer"));
  }
  m->set_parameters({
    rclcpp::Parameter("global_frame", "world"), rclcpp::Parameter("footprint_padding", 0.0),
    rclcpp::Parameter("footprint", "[[-0.175,-0.18],[0.105,-0.18],[0.105,0.18],[-0.175,0.18]]"),
    rclcpp::Parameter("plugins", layers), rclcpp::Parameter("track_unknown_space", true)});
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
  for (auto & layer : *map.getLayeredCostmap()->getPlugins())
    layer->updateCosts(*m, 0, 0, w, h);
}

// Offline analogue of the pinned planner_server/IsPathValid polygon branch.
// This is a replan hint only. A non-lethal sample does not certify the sweep.
bool stillValid(Costmap & map, const nav_msgs::msg::Path & path, const Pose & robot) {
  if (path.poses.empty()) return false;
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(map.getCostmap());
  const auto footprint = map.getRobotFootprint();
  const auto & r = robot.pose.position;
  auto distance = [&](const Pose & p) {
    return std::hypot(p.pose.position.x - r.x, p.pose.position.y - r.y);
  };
  auto first = std::min_element(path.poses.begin(), path.poses.end(),
    [&](const Pose & a, const Pose & b) { return distance(a) < distance(b); });
  for (auto it = first; it != path.poses.end(); ++it) {
    const auto & p = it->pose;
    if (checker.footprintCostAtPose(p.position.x, p.position.y, tf2::getYaw(p.orientation), footprint)
        == nav2_costmap_2d::LETHAL_OBSTACLE) return false;
  }
  return true;
}

int main(int argc, char** argv) {
  if (argc < 5) return 2;
  FILE * reply = fdopen(dup(STDOUT_FILENO), "w");
  dup2(STDERR_FILENO, STDOUT_FILENO);
  try {
    const std::string file = argv[1], kind = argv[2];
    const bool indoor = kind == "indoor-lattice";
    const bool lattice = kind.find("lattice") != std::string::npos;
    const bool mppi = kind.find("mppi") != std::string::npos;
    const double xy = std::stod(argv[3]), yaw = std::stod(argv[4]);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("slicer_nav2_bench");
    auto global = makeMap("global_grid",indoor), local = makeMap("local_grid",indoor);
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
    const bool restore_yaw = indoor && yaw >= 0.0 &&
      node->declare_parameter<bool>("bench_restore_goal_heading", false);
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> planners("nav2_core","nav2_core::GlobalPlanner");
    pluginlib::ClassLoader<nav2_core::Controller> controllers("nav2_core","nav2_core::Controller");
    pluginlib::ClassLoader<nav2_core::GoalChecker> goals("nav2_core","nav2_core::GoalChecker");
    auto planner = planners.createSharedInstance(lattice ? "nav2_smac_planner::SmacPlannerLattice" :
                                                  "nav2_smac_planner::SmacPlanner2D");
    auto controller = controllers.createSharedInstance(mppi ? "nav2_mppi_controller::MPPIController" :
                       "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController");
    auto goal = goals.createSharedInstance("nav2_controller::SimpleGoalChecker");
    const bool compare = indoor && node->declare_parameter("bench_alternatives", false);
    rpp::Parameters params{};
    std::unique_ptr<rpp::CollisionChecker> checker;
    std::vector<unsigned char> cells, observed;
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
        observed.clear();
        if (indoor && r.changed==2) {
          observed.resize(cells.size());
          if (!in.read(reinterpret_cast<char*>(observed.data()), observed.size()))
            throw std::runtime_error("short observation");
        }
      }
      if (cells.size()!=static_cast<size_t>(r.width)*r.height) throw std::runtime_error("geometry changed");
      if (r.replan || !initialized) copyMap(*global,cells,r,0,0,r.width,r.height);
      const int w = std::min(r.width, int(std::ceil((indoor ? 4 : 6)/r.resolution)));
      const int h = std::min(r.height, int(std::ceil((indoor ? 4 : 6)/r.resolution)));
      const int ix = std::clamp(int(std::floor((r.x-r.x0)/r.resolution))-w/2,0,r.width-w);
      const int iy = std::clamp(int(std::floor((r.y-r.y0)/r.resolution))-h/2,0,r.height-h);
      copyMap(*local,observed.empty() ? cells : observed,r,ix,iy,w,h);
      if (!initialized) {
        planner->configure(node,"Grid",tf,global); planner->activate();
        controller->configure(node,"Follow",tf,local); controller->activate();
        if (compare) {
          params.max_allowed_time_to_collision_up_to_carrot =
            node->get_parameter("Follow.max_allowed_time_to_collision_up_to_carrot").as_double();
          checker = std::make_unique<rpp::CollisionChecker>(node,local,&params);
        }
        goal->initialize(node,"Goal",local);
        initialized = true;
      }
      geometry_msgs::msg::Twist speed;
      speed.linear.x = r.v; speed.angular.z = r.w;
      double plan_ms = 0, control_ms = 0;
      const bool refresh = r.replan && !(indoor && r.replan == 3 && stillValid(*global,path,robot));
      if (refresh) {
        path.poses.clear();
        auto before = Clock::now();
        try {
          if (indoor && r.replan==2) {
            // Recorded global path, expressed in the same frame as the replayed local map.
            path.header=robot.header;
            size_t count;
            std::cin >> count;
            double x,y,a;
            for (size_t i=0;i<count;++i) {
              if (!(std::cin >> x >> y >> a)) throw std::runtime_error("short replay path");
              path.poses.push_back(makePose(robot.header.stamp,x,y,a));
            }
          } else {
            path = planner->createPlan(robot,target,[]{return false;});
            // Offline equivalent of RestoreGoalHeading. Leave explicitly replayed paths intact.
            if (restore_yaw && !path.poses.empty()) {
              path.poses.back().pose.orientation = target.pose.orientation;
            }
          }
          if (!path.poses.empty()) controller->setPlan(path);
        } catch (const std::exception & e) { std::cerr << e.what() << '\n'; }
        goal->reset();
        plan_ms = std::chrono::duration<double,std::milli>(Clock::now()-before).count();
      }
      geometry_msgs::msg::Twist command;
      bool valid = false, reached = false;
      if (!path.poses.empty()) {
        auto before = Clock::now();
        // The field controller server checks the plan endpoint. The business goal
        // must be checked separately when scoring the experiment.
        reached = goal->isGoalReached(robot.pose,indoor ? path.poses.back().pose : target.pose,speed);
        if (reached) valid = true;
        else try {
          command = controller->computeVelocityCommands(robot,speed,goal.get()).twist;
          valid = true;
        } catch (const std::exception & e) { std::cerr << e.what() << '\n'; }
        control_ms = std::chrono::duration<double,std::milli>(Clock::now()-before).count();
      }
      rusage u{}; getrusage(RUSAGE_SELF,&u);
      // Optional bench query, never a new command. Use the full native time horizon
      // without cutting off at a different curve's lookahead point.
      if (checker) {
        double v = command.linear.x, w = command.angular.z;
        const auto feasible = [&](double turn) {
          return valid && !reached && v > 0.0 && w != 0.0 &&
            !checker->isCollisionImminent(robot,v,turn,INFINITY);
        };
        fprintf(reply,"{\"straight_ok\":%d,\"half_ok\":%d,",feasible(0.),feasible(.5*w));
      } else fputc('{',reply);
      const double cpu = u.ru_utime.tv_sec+u.ru_stime.tv_sec+(u.ru_utime.tv_usec+u.ru_stime.tv_usec)*1.e-6;
      fprintf(reply,"\"refreshed\":%d,\"path_valid\":%d,",refresh,
              indoor && r.replan==2 ? int(stillValid(*global,path,robot)) : -1);
      fprintf(reply,"\"valid\":%d,\"global_valid\":%d,\"goal_reached\":%d,\"vx\":%.9g,\"wz\":%.9g,"
              "\"plan_ms\":%.8f,\"control_ms\":%.8f,\"cpu_s\":%.6f,\"rss_kib\":%ld,\"global_plan\":[",
              valid,!path.poses.empty(),reached,command.linear.x,command.angular.z,plan_ms,control_ms,cpu,u.ru_maxrss);
      if (refresh) for (size_t i=0;i<path.poses.size();++i) {
        const auto & p=path.poses[i].pose;
        fprintf(reply,"%s[%.9f,%.9f",i?",":"",p.position.x,p.position.y);
        if (indoor) fprintf(reply,",%.9f",tf2::getYaw(p.orientation));
        fputc(']',reply);
      }
      fprintf(reply,"]}\n"); fflush(reply);
    }
    if (initialized) {
      controller->deactivate(); controller->cleanup(); planner->deactivate(); planner->cleanup();
    }
    // Release node-owned callback handles while the plugin libraries are still mapped.
    checker.reset();
    goal.reset();
    controller.reset();
    planner.reset();
    tf.reset();
    if (indoor) {
      local->on_cleanup(rclcpp_lifecycle::State());
      global->on_cleanup(rclcpp_lifecycle::State());
    }
    local.reset();
    global.reset();
    node.reset();
    rclcpp::shutdown();
  } catch (const std::exception & e) { std::cerr << e.what() << '\n'; return 2; }
  return 0;
}
