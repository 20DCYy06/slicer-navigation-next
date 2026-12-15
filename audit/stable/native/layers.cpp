// Read captured scans in order. Stock ROS1 obstacle updates, no robot, TF listener or planner.
#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/obstacle_layer.h>
#include <laser_geometry/laser_geometry.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <boost/make_shared.hpp>
#include <fstream>
#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace cm = costmap_2d;
using Layer = boost::shared_ptr<cm::ObstacleLayer>;
constexpr int W = 900, C = 32;
const double resolution=[] {
  std::ifstream r("cell_size_m");
  double val=.05;
  if(r.good() && (!(r>>val) || val<.02 || val>.05)) throw std::invalid_argument("cell size");
  return val;
}();
struct Replay {
  cm::LayeredCostmap map{"odom",true,true};
  Layer visible, stock, finite;
  Replay(tf2_ros::Buffer& tf, const std::string& label, bool split, bool no_inf, bool clear_pad=true) {
    map.resizeMap(W,W,resolution,-W*resolution/2.,-W*resolution/2.);
    auto layer = [&](const std::string& name,bool clear) {
      const auto key=label+"/"+name;
      ros::NodeHandle nh("~/"+key);
      nh.setParam("enabled",true);
      nh.setParam("track_unknown_space",true);
      nh.setParam("combination_method",1);
      nh.setParam("footprint_clearing_enabled",clear);
      nh.setParam("observation_sources",std::string());
      auto obs=boost::make_shared<cm::ObstacleLayer>();
      map.addPlugin(obs);
      obs->initialize(&map,key,&tf);
      return obs;
    };
    if (split) visible=layer("visibility",true);
    if (split || no_inf) finite=layer("finite",!split);
    else stock=layer("stock",clear_pad);
    std::vector<geometry_msgs::Point> fp;
    for (auto x : {-.195,.145}) {
      geometry_msgs::Point p;
      p.x=x;p.y=x<0?-.21:.21;
      fp.push_back(p);p.y=-p.y;fp.push_back(p);
    }
    map.setFootprint(fp);
  }
  void update(cm::Observation& inf,cm::Observation& hits,const double* s,std::ostream& out) {
    auto feed=[](Layer& layer,cm::Observation& obs,bool mark) {
      if(!layer)return;
      layer->clearStaticObservations(true,true);
      layer->addStaticObservation(obs,mark,true);
    };
    feed(visible,inf,false);feed(finite,hits,true);feed(stock,inf,true);
    map.updateMap(s[1],s[2],s[3]);
    auto m=map.getCostmap();
    unsigned int i,j;
    if(!m->worldToMap(s[1],s[2],i,j) || i<C || j<C || i+C>W || j+C>W)
      throw std::runtime_error("pose not centered");
    double x,y;
    m->mapToWorld(i-C,j-C,x,y);
    out.write(reinterpret_cast<const char*>(&x),sizeof(x));
    out.write(reinterpret_cast<const char*>(&y),sizeof(y));
    for(int r=-C;r<C;++r)
      out.write(reinterpret_cast<const char*>(m->getCharMap()+m->getIndex(i-C,j+r)),2*C);
  }
};

static cm::Observation project(sensor_msgs::LaserScan msg, const double* s, bool inf) {
  if(inf)for(auto& r:msg.ranges)if(std::isinf(r)&&r>0)r=msg.range_max-.0001;
  sensor_msgs::PointCloud2 pts;
  static laser_geometry::LaserProjection projection;
  projection.projectLaser(msg,pts);
  const double c=std::cos(s[3]),sn=std::sin(s[3]);
  if(!pts.data.empty()) {
    sensor_msgs::PointCloud2Iterator<float> p(pts,"x");
    for(;p!=p.end();++p) {
      const double x=p[0],y=p[1];
      p[0]=c*x-sn*y+s[1];p[1]=sn*x+c*y+s[2];
    }
  }
  pts.header.frame_id="odom";
  geometry_msgs::Point origin;
  origin.x=s[1];origin.y=s[2];
  return cm::Observation(origin,pts,18.,22.);
}
int main(int argc,char** argv) {
  const auto uri=std::getenv("ROS_MASTER_URI");
  if(!uri || std::string(uri)!="http://127.0.0.1:12130" || argc<2)return 2;
  ros::init(argc,argv,"native_layer_comparison");
  ros::NodeHandle n;
  tf2_ros::Buffer tf;
  for(int i=1;i<argc;++i) {
    const std::string path=argv[i];
    if (std::ifstream(path+".dat").good()) continue;
    std::ifstream in(path+".in",std::ios::binary);
    if(!in) return 3;
    std::ofstream out(path+".tmp",std::ios::binary);
    Replay base(tf,"base",false,false), finite(tf,"finite",false,true), dual(tf,"dual",true,false), nofoot(tf,"nofoot",false,false,false);
    double s[8];int count=0;
    sensor_msgs::LaserScan scan;
    scan.ranges.resize(720);
    scan.header.frame_id="base_link";
    while(in.read(reinterpret_cast<char*>(s),sizeof(s))) {
      if(!in.read(reinterpret_cast<char*>(scan.ranges.data()),720*sizeof(float)))return 4;
      if((count++%32)==0 && std::ifstream(std::string(std::getenv("A"))+"/STOP").good())return 9;
      scan.header.stamp.fromSec(s[0]+100.);
      scan.angle_min=s[4];scan.angle_increment=s[5];scan.angle_max=s[4]+720*s[5];
      scan.range_min=s[6];scan.range_max=s[7];
      auto inf=project(scan,s,true), hits=project(scan,s,false);
      for(auto* x:{&base,&finite,&dual,&nofoot})x->update(inf,hits,s,out);
    }
    out.close();
    // Reject interrupted records.
    if(!in.eof() || in.gcount()!=0 || !out || !count ||
       std::rename((path+".tmp").c_str(),(path+".dat").c_str())!=0)return 5;
    std::cout<<path<<" "<<count<<std::endl;
  }
}
