// Persistent test adapter for unmodified nav_core plugins. The private process
// only consumes simulated state and maps, and returns commands over its pipe.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <stdexcept>
#include <sys/resource.h>
#include <unistd.h>
#include <vector>
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_global_planner.h>
#include <nav_core/base_local_planner.h>
#include <nav_msgs/Odometry.h>
#include <pluginlib/class_loader.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

using Clock = std::chrono::steady_clock;
struct Request {
  int width, height, updated, replan;
  double res, x0, y0, x, y, yaw, v, w, gx, gy, gyaw;
};
bool readRequest(Request& r) {
  return bool(std::cin >> r.width >> r.height >> r.res >> r.x0 >> r.y0
              >> r.x >> r.y >> r.yaw >> r.v >> r.w >> r.gx >> r.gy >> r.gyaw >> r.updated >> r.replan);
}
geometry_msgs::PoseStamped pose(double x, double y, double yaw) {
  geometry_msgs::PoseStamped p;
  p.header.frame_id = "world";
  p.header.stamp = ros::Time::now();
  p.pose.position.x = x;
  p.pose.position.y = y;
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  p.pose.orientation = tf2::toMsg(q);
  return p;
}
void setPose(tf2_ros::Buffer& tf, const geometry_msgs::PoseStamped& p) {
  geometry_msgs::TransformStamped t;
  t.header = p.header;
  t.child_frame_id = "base_link";
  t.transform.translation.x = p.pose.position.x;
  t.transform.translation.y = p.pose.position.y;
  t.transform.rotation = p.pose.orientation;
  if (!tf.setTransform(t, "synthetic feedback", true)) throw std::runtime_error("invalid test transform");
}
double elapsedMs(Clock::time_point start) {
  return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}
void geometry(costmap_2d::Costmap2D* m, int w, int h, double res, double x, double y) {
  if (int(m->getSizeInCellsX()) != w || int(m->getSizeInCellsY()) != h ||
      m->getResolution() != res || m->getOriginX() != x || m->getOriginY() != y) {
    m->resizeMap(w, h, res, x, y);
  }
}
int main(int argc, char** argv) {
  if (argc != 3) return 2;
  FILE* reply = fdopen(dup(STDOUT_FILENO), "w");
  dup2(STDERR_FILENO, STDOUT_FILENO);  // ROS console output goes to the run log.
  try {
    const std::string grid_path(argv[1]), kind(argv[2]);
    ros::init(argc, argv, "mature_runner", ros::init_options::NoSigintHandler);
    ros::NodeHandle nh;
    tf2_ros::Buffer tf;
    tf.setUsingDedicatedThread(true);
    setPose(tf, pose(0, 0, 0));
    costmap_2d::Costmap2DROS global_map("global_grid", tf), local_map("local_grid", tf);
    pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> globals("nav_core", "nav_core::BaseGlobalPlanner");
    pluginlib::ClassLoader<nav_core::BaseLocalPlanner> locals("nav_core", "nav_core::BaseLocalPlanner");
    auto global = globals.createInstance("global_planner/GlobalPlanner");
    auto local = locals.createInstance(kind == "teb" ? "teb_local_planner/TebLocalPlannerROS" :
                                                       "dwa_local_planner/DWAPlannerROS");
    auto odom = nh.advertise<nav_msgs::Odometry>("/sim/odom", 1, true);
    std::vector<unsigned char> observation;
    std::vector<geometry_msgs::PoseStamped> path;
    bool initialized = false, has_plan = false;
    fprintf(reply, "READY\n"); fflush(reply);
    Request r;
    while (readRequest(r)) {
      const auto robot = pose(r.x, r.y, r.yaw);
      setPose(tf, robot);
      const std::size_t size = std::size_t(r.width) * r.height;
      if (r.width < 3 || r.height < 3 || r.res <= 0) throw std::runtime_error("invalid map");
      if (r.updated) {
        observation.resize(size);
        std::ifstream in(grid_path, std::ios::binary);
        if (!in.read(reinterpret_cast<char*>(observation.data()), size)) throw std::runtime_error("short map");
      }
      if (observation.size() != size) throw std::runtime_error("map geometry changed without update");
      auto gm = global_map.getCostmap();
      geometry(gm, r.width, r.height, r.res, r.x0, r.y0);
      const int nx = std::min(r.width, int(std::ceil(6.0/r.res)));
      const int ny = std::min(r.height, int(std::ceil(6.0/r.res)));
      const int ix = std::clamp(int(std::floor((r.x-r.x0)/r.res))-nx/2, 0, r.width-nx);
      const int iy = std::clamp(int(std::floor((r.y-r.y0)/r.res))-ny/2, 0, r.height-ny);
      auto lm = local_map.getCostmap();
      geometry(lm, nx, ny, r.res, r.x0+ix*r.res, r.y0+iy*r.res);
      for (int j=0;j<ny;++j)
        std::copy_n(&observation[(iy+j)*r.width+ix], nx, lm->getCharMap()+j*nx);
      if (!initialized) {
        global->initialize("GlobalPlanner", &global_map);
        local->initialize(kind=="teb" ? "TebLocalPlannerROS" : "DWAPlannerROS", &tf, &local_map);
        const auto deadline=Clock::now()+std::chrono::seconds(2);
        while (!odom.getNumSubscribers() && Clock::now()<deadline) {
          ros::spinOnce(); ros::WallDuration(.005).sleep();
        }
        if (!odom.getNumSubscribers()) throw std::runtime_error("no simulated odometry subscriber");
        initialized = true;
      }
      nav_msgs::Odometry fb;
      fb.header = robot.header;
      fb.child_frame_id = "base_link";
      fb.pose.pose = robot.pose;
      fb.twist.twist.linear.x = r.v;
      fb.twist.twist.angular.z = r.w;
      odom.publish(fb);
      ros::spinOnce();
      double plan_ms=0, control_ms=0;
      if (r.replan) {
        std::copy(observation.begin(), observation.end(), gm->getCharMap());
        path.clear();
        auto start = Clock::now();
        has_plan = global->makePlan(robot, pose(r.gx,r.gy,r.gyaw), path) && !path.empty() &&
                   local->setPlan(path);
        plan_ms = elapsedMs(start);
      }
      geometry_msgs::Twist command;
      bool valid=false, reached=false;
      if (has_plan) {
        auto start = Clock::now();
        valid = local->computeVelocityCommands(command);
        reached = valid && local->isGoalReached();
        control_ms = elapsedMs(start);
      }
      rusage usage{};
      getrusage(RUSAGE_SELF, &usage);
      const double cpu=usage.ru_utime.tv_sec+usage.ru_stime.tv_sec+
          (usage.ru_utime.tv_usec+usage.ru_stime.tv_usec)*1e-6;
      fprintf(reply, "{\"vx\":%.12g,\"wz\":%.12g,\"valid\":%d,\"global_valid\":%d,\"goal_reached\":%d,"
              "\"plan_ms\":%.8f,\"control_ms\":%.8f,\"cpu_s\":%.6f,\"rss_kib\":%ld,\"global_plan\":[",
              valid?command.linear.x:0, valid?command.angular.z:0, valid, has_plan, reached,
              plan_ms, control_ms, cpu, usage.ru_maxrss);
      if (r.replan)
        for (std::size_t i=0;i<path.size();++i)
          fprintf(reply, "%s[%.7f,%.7f]", i?",":"", path[i].pose.position.x, path[i].pose.position.y);
      fprintf(reply, "]}\n"); fflush(reply);
    }
    return 0;
  } catch (const std::exception& ex) {
    std::cerr << ex.what() << std::endl;
    return 2;
  }
}
