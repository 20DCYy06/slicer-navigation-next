// Same installed ROS 1 global_planner on known, empty space. Vary the grid phase, not the route.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <ros/ros.h>
#include <global_planner/planner_core.h>

using Pose = geometry_msgs::PoseStamped;
int main(int argc, char** argv) {
  ros::init(argc, argv, "grid_phase");
  ros::NodeHandle priv("~");
  std::ofstream dest("phase.csv.part");
  dest << "grid,old,sx,sy,angle,len,points,start,start40,last10,last40,max_offset,length\n" << std::setprecision(11);
  costmap_2d::Costmap2D map(200, 200, .10, -10., -10., costmap_2d::FREE_SPACE);
  for (int grid : {1,0}) for (int old : {1,0}) {
    const std::string id = "p"+std::to_string(grid)+std::to_string(old);
    ros::NodeHandle ns(priv,id);
    ns.setParam("old_navfn_behavior",bool(old));
    ns.setParam("use_grid_path",bool(grid));
    ns.setParam("orientation_mode",1);
    ns.setParam("orientation_window_size",2);
    ns.setParam("neutral_cost",50);
    ns.setParam("cost_factor",1.);
    ns.setParam("publish_potential",false);
    global_planner::GlobalPlanner planner(id,&map,"map");
    const double phase[] = {-.0001,.0001,.025,.05,.075};
    for (double sx : phase) for (double sy : phase)
      for(double degrees : {0.,15.,30.,45.,-90.}) for (double len : {5.,1.2,.62,.32}) {
        if (!ros::ok() || std::ifstream("../../STOP").good()) return 9;
        const double angle=degrees*M_PI/180., c=std::cos(angle), s=std::sin(angle);
        Pose start, goal;
        start.header.frame_id="map"; start.pose.position.x=sx; start.pose.position.y=sy;
        start.pose.orientation.w=1.;
        goal=start; goal.pose.position.x+=len*c;goal.pose.position.y+=len*s;
        std::vector<Pose> path;
        const bool ok=planner.makePlan(start,goal,path);
        dest << grid << ',' << old << ',' << sx << ',' << sy << ',' << degrees << ',' << len << ',' << path.size();
        if(!ok || path.empty()) {dest << ",nan,nan,nan,nan,nan,nan\n"; continue;}
        auto err=[&](int dir,double span) {
          const auto& from=(dir>0?path.front():path.back()).pose.position;
          double yaw=NAN;
          for(int offset=1;offset<int(path.size());++offset) {
            const auto& p=path[dir>0?offset:int(path.size())-1-offset].pose.position;
            const double x=dir*(p.x-from.x), y=dir*(p.y-from.y), d=std::hypot(x,y);
            if(d>=.02)yaw=std::remainder(std::atan2(y,x)-angle,2*M_PI)*180./M_PI;
            if(d>=span)return yaw;
          }
          return (dir>0 || span>.10)?yaw:NAN;
        };
        double lateral=0,dist=0;
        auto prev=start.pose.position;
        for(const auto& entry:path) {
          const auto& p=entry.pose.position;
          lateral=std::max(lateral,std::abs((p.y-sy)*c-(p.x-sx)*s));
          dist+=std::hypot(p.x-prev.x,p.y-prev.y);prev=p;
        }
        dest << ',' << err(1,.15) << ',' << err(1,.40) << ',' << err(-1,.10) << ',' << err(-1,.40)
             << ',' << lateral << ',' << dist << '\n';
      }
  }
}
