// A plan is not a driven trajectory. Check the guide near hard cells and short requests.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <ros/ros.h>
#include <global_planner/planner_core.h>
#include <costmap_2d/inflation_layer.h>

namespace cm=costmap_2d;
using Pose=geometry_msgs::PoseStamped;
constexpr int n=100;
struct Costs: cm::InflationLayer {
  Costs() {resolution_=.1; inscribed_radius_=.155; weight_=8.;}
};
int main(int argc, char** argv) {
  ros::init(argc,argv,"near_probe");
  ros::NodeHandle priv("~");
  Costs inflation;
  std::ofstream out("proximity.csv.part");
  out<<"grid,old,trial,sx,sy,gx,gy,angle,length,cost_at_goal,points,peak,first_x,first_y,err15,err40,extra_m\n"<<std::setprecision(10);
  cm::Costmap2D map(n,n,.1,-5.,-5.,cm::FREE_SPACE);
  for(int combo: {3,0}) {
    int grid=combo>>1, old=combo&1;
    auto name="p"+std::to_string(combo);
    ros::NodeHandle ns(priv,name);
    ns.setParam("old_navfn_behavior",bool(old));
    ns.setParam("use_grid_path",bool(grid));
    ns.setParam("orientation_mode",1);
    ns.setParam("orientation_window_size",2);
    ns.setParam("neutral_cost",50);
    ns.setParam("cost_factor",1.);
    ns.setParam("publish_potential",false);
    global_planner::GlobalPlanner planner(name,&map,"map");
    std::vector<unsigned char> grid_data(n*n,cm::FREE_SPACE);
    auto trial=[&](const std::string& id,double sx,double sy,double gx,double gy) {
      std::copy(grid_data.begin(),grid_data.end(),map.getCharMap());
      const double angle=std::atan2(gy-sy,gx-sx),length=std::hypot(gx-sx,gy-sy);
      auto cost=[&](double x,double y) {
        unsigned mx,my;
        return map.worldToMap(x,y,mx,my)?int(map.getCost(mx,my)):255;
      };
      if(cost(sx,sy)>=253) return;
      Pose start,goal;
      start.header.frame_id="map";start.pose.orientation.w=1.;
      start.pose.position.x=sx;start.pose.position.y=sy;
      goal=start;goal.pose.position.x=gx;goal.pose.position.y=gy;
      out<<grid<<','<<old<<','<<id<<','<<sx<<','<<sy<<','<<gx<<','<<gy<<','<<angle*180/M_PI<<','<<length<<','<<cost(gx,gy);
      std::vector<Pose> path;
      bool ok=planner.makePlan(start,goal,path);
      if(!ok || path.empty()) {out<<",0,nan,nan,nan,nan,nan,nan\n";return;}
      const auto& p=path.front().pose.position;
      double dist=0.,a15=NAN,a40=NAN;
      int peak=0;
      auto prev=start.pose.position;
      for(auto& q:path) {
        const auto& v=q.pose.position;
        auto off=std::hypot(v.x-p.x,v.y-p.y);
        if(off>=.02) a40=std::remainder(std::atan2(v.y-p.y,v.x-p.x)-angle,2*M_PI)*180/M_PI;
        if(off>=.15 && !std::isfinite(a15))a15=a40;
        if(off>=.40)break;
      }
      for(auto& q:path) {
        const auto& v=q.pose.position;
        double d=std::hypot(v.x-prev.x,v.y-prev.y);
        dist+=d;
        // Probe the guide's centerline at 2 mm, including the true start and exact goal.
        int steps=std::max(1,int(std::ceil(d/.002)));
        for(int j=1;j<=steps;j++) {
          const double t=double(j)/steps;
          peak=std::max(peak,cost(prev.x+t*(v.x-prev.x),prev.y+t*(v.y-prev.y)));
        }
        prev=v;
      }
      out<<','<<path.size()<<','<<peak<<','<<p.x<<','<<p.y<<','<<(std::isfinite(a15)?a15:a40)<<','<<a40<<','<<dist-length<<'\n';
    };
    const double phase[]={-.0001,.0001,.025,.05,.075};
    for(auto sx:phase)for(auto sy:phase) {
      if(!ros::ok()||std::ifstream("../../STOP").good())return 9;
      for(double length:{.21,.26,.32,.40,.50,.75,1.25})
        for(int a=0;a<360;a+=15) {
          double r=a*M_PI/180.;
          trial("short",sx,sy,sx+length*std::cos(r),sy+length*std::sin(r));
        }
    }
    // A one-cell-wide wall at x in [1,1.1), with a reachable end, then a full barrier.
    for(int last:{54,99}) {
      for(int i=0;i<n;i++)for(int j=0;j<n;j++) {
        double d=std::hypot(i-60,std::max(0,j-last));
        grid_data[j*n+i]=d<=4?inflation.computeCost(d):cm::FREE_SPACE;
      }
      for(auto px:phase)for(auto py:phase) {
        if(!ros::ok()||std::ifstream("../../STOP").good())return 9;
        for(double rel:{-.5,-.3,-.2,-.1,.0,.1,.2,.3,.4,1.,2.})for(double y:{-.2,.3,.5,.6,.7,1.})
          trial(last==54?"tip":"wall",px,py,1.+rel+px,y+py);
      }
    }
  }
}
