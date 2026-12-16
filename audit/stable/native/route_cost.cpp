// Native Noetic inflation and Dijkstra on a frozen master costmap.
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <ros/ros.h>
#include <global_planner/planner_core.h>
#include <costmap_2d/inflation_layer.h>

namespace cm=costmap_2d;
using Pose=geometry_msgs::PoseStamped;
int main(int argc,char** argv) {
  ros::init(argc,argv,"frozen_route");
  tf2_ros::Buffer tf;
  ros::NodeHandle ns("~/gradient");
  ns.setParam("use_dijkstra",true);
  ns.setParam("use_grid_path",false);
  ns.setParam("old_navfn_behavior",true);
  ns.setParam("allow_unknown",true);
  ns.setParam("orientation_mode",1);
  ns.setParam("orientation_window_size",2);
  ns.setParam("neutral_cost",50);
  ns.setParam("cost_factor",1.);
  ns.setParam("publish_potential",false);
  cm::LayeredCostmap layers("map",false,true);
  layers.resizeMap(1400,1400,.1,-70.,-70.);
  auto* map=layers.getCostmap();
  auto inflation=boost::make_shared<cm::InflationLayer>();
  layers.addPlugin(inflation);
  inflation->initialize(&layers,"costs",&tf);
  std::vector<geometry_msgs::Point> footprint;
  for (const auto x:{-.205,.155}) {
    geometry_msgs::Point p;
    p.x=x;p.y=x<0?-.22:.22;footprint.push_back(p);
    p.y=-p.y;footprint.push_back(p);
  }
  layers.setFootprint(footprint);
  global_planner::GlobalPlanner planner("gradient",map,"map");
  std::ofstream log("route_cost.csv.part");
  log<<"source,time,sx,sy,gx,gy,key,radius,delta,hard_changes,n,length,maxcost,unknown,points\n";
  log<<std::setprecision(16);
  for(int a=1;a<argc;++a) {
    if(!ros::ok() || std::ifstream(std::string(std::getenv("A"))+"/STOP")) return 9;
    std::ifstream f(argv[a],std::ios::binary);
    Pose s,g;
    s.header.frame_id=g.header.frame_id="map";
    s.pose.orientation.w=g.pose.orientation.w=1.;
    auto& p=s.pose.position;
    auto& q=g.pose.position;
    double t,r,ox,oy;
    unsigned w,h;
    if(!(f>>t>>w>>h>>r>>ox>>oy>>p.x>>p.y>>q.x>>q.y)||f.get()!='\n'||w!=1400||h!=1400||r!=.1)return 2;
    std::vector<unsigned char> raw(w*h);
    if (!f.read(reinterpret_cast<char*>(raw.data()),w*h))return 3;
    map->resizeMap(w,h,r,ox,oy);
    auto data=map->getCharMap();
    for(const std::string key:{"frozen","rebuild","ring","decay"}) {
      const double radius=key=="ring"?.30:.32;
      const double rate=key=="decay"?16.:8.;
      // A master also has planner outline and rolling-history cells. Do
      // not re-inflate those, or let any edge turn unknown into inscribed.
      std::array<int,256> lookup;
      lookup.fill(-1);
      for(int value:{0,253,254,255})lookup[value]=value;
      const int cells=map->cellDistance(.32);
      for(int dx=0;dx<=cells;dx++) for(int dy=0;dy<=cells;dy++) {
        const double dist=std::hypot(dx,dy);
        if(dist>cells)continue;
        inflation->setInflationParameters(.32,8.);
        const int old=inflation->computeCost(dist);
        inflation->setInflationParameters(radius,rate);
        const int projected=dist>map->cellDistance(radius)?0:inflation->computeCost(dist);
        if(lookup[old]!=-1 && lookup[old]!=projected)return 6;
        lookup[old]=projected;
      }
      for(unsigned i=0;i<w*h;i++){
        const int mapped=lookup[raw[i]];
        if(mapped<0)return 7;
        data[i]=key=="frozen"?raw[i]:mapped;
      }
      int delta=0,hard=0;
      for(unsigned i=0;i<w*h;i++)if(data[i]!=raw[i]){
        ++delta;
        hard+=(data[i]>=253||raw[i]>=253);
      }
      if(hard||(key=="rebuild" && delta))return 8;
      std::vector<Pose> plan;
      bool ok=planner.makePlan(s,g,plan);
      double length=0.;
      int peak=0,unknown=0;
      for(size_t i=1;i<plan.size();i++){
        const auto& u=plan[i-1].pose.position;
        const auto& v=plan[i].pose.position;
        length+=std::hypot(v.x-u.x,v.y-u.y);
        unsigned x,y;
        if(!map->worldToMap(v.x,v.y,x,y))return 5;
        int cost=map->getCost(x,y);
        if(cost==255)++unknown;else peak=std::max(peak,cost);
      }
      log<<argv[a]<<','<<t<<','<<p.x<<','<<p.y<<','<<q.x<<','<<q.y<<','<<key<<','
         <<map->cellDistance(radius)<<','<<delta<<','<<hard<<','<<(ok?plan.size():0)<<','
         <<length<<','<<peak<<','<<unknown<<',';
      for(auto& z:plan)log<<z.pose.position.x<<' '<<z.pose.position.y<<' ';
      log<<'\n';
    }
  }
  return log.good()?0:4;
}
