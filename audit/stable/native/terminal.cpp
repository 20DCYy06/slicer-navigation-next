// Isolate the final orientation in the installed Noetic TEB optimizer.
// Each row is a fresh solve. No obstacle or warm start is inferred from a bag.
#include <teb_local_planner/optimal_planner.h>
#include <global_planner/orientation_filter.h>
#include <ros/ros.h>
#include <cmath>
#include <fstream>
#include <iomanip>

namespace teb = teb_local_planner;
using Pose = geometry_msgs::PoseStamped;
void turn(Pose& p,double yaw) {
  p.pose.orientation.z=std::sin(.5*yaw);
  p.pose.orientation.w=std::cos(.5*yaw);
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"isolated_terminal");
  ros::NodeHandle nh("/TebLocalPlannerROS");
  teb::TebConfig cfg;
  cfg.loadRosParamFromNodeHandle(nh);
  if (std::abs(cfg.robot.max_vel_x-.45)>.001 || cfg.hcp.enable_homotopy_class_planning ||
      cfg.trajectory.global_plan_viapoint_sep<=0.)
    return 2;
  global_planner::OrientationFilter orientations;
  orientations.setMode(1);
  orientations.setWindowSize(2);  // Same as the field GlobalPlanner.
  teb::ObstContainer obstacles;
  teb::ViaPointContainer via;
  teb::TebOptimalPlanner planner(cfg,&obstacles);
  planner.setViaPoints(&via);
  std::ifstream src("terminal.in");
  std::ofstream out("terminal.csv.part");
  out<<"case,t,method,dist,error_deg,via,ok,vx,w,samples,length,turn,time\n"<<std::setprecision(10);
  std::string id;
  double t,x,y,psi;
  geometry_msgs::Twist twist;
  int n;
  while(src>>id>>t>>x>>y>>psi>>twist.linear.x>>twist.angular.z>>n) {
    if(n<2||n>500)return 4;
    std::vector<Pose> plan(n);
    for(auto& p:plan) {
      if(!(src>>p.pose.position.x>>p.pose.position.y)) return 5;
      turn(p,0.);
    }
    // Regenerate map orientations which were not in the coordinate logs.
    // When overwriting is enabled, TEB replaces these during initialization.
    orientations.processPath(plan.front(),plan);
    const auto& end=plan.back().pose.position;
    const double distance=std::hypot(end.x-x,end.y-y);
    const double bearing=std::atan2(end.y-y,end.x-x);
    double yaw=0.;
    via.clear();
    int prev=0;
    for (int i=1;i<n;++i) {
      const auto& q=plan[i].pose.position;
      const auto& p=plan[prev].pose.position;
      if(std::hypot(p.x-q.x,p.y-q.y)<cfg.trajectory.global_plan_viapoint_sep) continue;
      via.emplace_back(q.x,q.y);
      prev=i;
    }
    for(int i=n-2;i>=0;--i) {
      const auto& p=plan[i].pose.position;
      if(std::hypot(end.x-p.x,end.y-p.y)<.10)continue;
      yaw=std::atan2(end.y-p.y,end.x-p.x);
      break;
    }
    auto& start=plan.front();
    const double chord=std::atan2(end.y-start.pose.position.y,end.x-start.pose.position.x);
    start.pose.position.x=x; start.pose.position.y=y; turn(start,psi);
    for(const std::string method: {"last","prefix","robot"}) {
      const double final_yaw=method=="last"?yaw:(method=="prefix"?chord:bearing);
      turn(plan.back(),final_yaw);
      planner.clearPlanner();
      double vx=NAN,vy=NAN,w=NAN,length=0.,rotation=0.;
      const bool ok=planner.plan(plan,&twist,false) &&
        planner.getVelocityCommand(vx,vy,w,cfg.trajectory.control_look_ahead_poses);
      auto& band=planner.teb();
      for(int i=1;i<band.sizePoses();i++) {
        length+=(band.Pose(i).position()-band.Pose(i-1).position()).norm();
        rotation+=std::abs(std::remainder(band.Pose(i).theta()-band.Pose(i-1).theta(),2.*M_PI));
      }
      out<<id<<','<<t<<','<<method<<','<<distance<<','
         <<std::remainder(final_yaw-bearing,2.*M_PI)*180./M_PI<<','<<via.size()<<','<<ok
         <<','<<vx<<','<<w<<','<<band.sizePoses()<<','<<length<<','<<rotation<<','<<band.getSumOfAllTimeDiffs()<<'\n';
    }
  }
  return src.eof() && out.good() ? 0 : 6;
}
