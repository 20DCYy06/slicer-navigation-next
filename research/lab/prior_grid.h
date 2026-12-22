// Offline paired observations only. Read the stream from prior_grid.py.
// Reconstruct the native collision checker, including unknown, cell order and padding.
#pragma once
#include <teb_local_planner/optimal_planner.h>
#include <costmap_2d/footprint.h>
#include <costmap_2d/cost_values.h>
#include <base_local_planner/costmap_model.h>
#include <stdexcept>
#include <zlib.h>

struct PriorGrid {
  gzFile input;
  costmap_2d::Costmap2D map;
  base_local_planner::CostmapModel model{map};
  std::vector<geometry_msgs::Point> body,padded;
  double inner=0,outer=0,age=0,source_age=0;

  PriorGrid(const std::string& path,const teb_local_planner::Point2dContainer& polygon)
    :input(gzopen(path.c_str(),"rb")) {
    if (!input) throw std::runtime_error("missing grid stream");
    for (const auto& p:polygon){
      geometry_msgs::Point v;
      v.x=p.x();v.y=p.y();
      body.push_back(v);
    }
  }
  ~PriorGrid(){ gzclose(input); }
  void readBytes(void* data, int n) {
    if(gzread(input,data,n)!=n) throw std::runtime_error("incomplete grid");
  }
  void read(double t) {
    double h[7];
    uint32_t n[2];
    readBytes(h,sizeof(h));readBytes(n,sizeof(n));
    if (std::abs(h[0]-t)>6e-6 || h[1]<0 || h[1]>400. || n[0]!=640 || n[1]!=640 || h[5]!=.025)
      throw std::runtime_error("wrong local grid or time");
    age=h[1];source_age=h[2];
    map.resizeMap(n[0],n[1],h[5],h[3],h[4]);
    readBytes(map.getCharMap(),n[0]*n[1]);
    padded=body;
    costmap_2d::padFootprint(padded,h[6]);
    costmap_2d::calculateMinAndMaxDistances(padded,inner,outer);
  }
  template<class Points>
  void nativeObstacles(Points& v) {
    const auto count=v.size();
    v.clear();
    for(unsigned int x=0;x+1<map.getSizeInCellsX();++x)
      for(unsigned int y=0;y+1<map.getSizeInCellsY();++y){
        if(map.getCost(x,y)!=costmap_2d::LETHAL_OBSTACLE) continue;
        double u,w;
        map.mapToWorld(x,y,u,w);
        v.push_back({u,w});
      }
    if(v.size()!=count) throw std::runtime_error("obstacle count mismatch");
  }
  // Earliest failing prefix, including interpolation to the indexed pose.
  // -1 means no rejection by TEB. Unknown (-2) is distinct from lethal (-1).
  int firstRejection(teb_local_planner::TebOptimalPlanner& p) {
    auto permits=[&](int last){return p.isTrajectoryFeasible(&model,padded,inner,outer,last);};
    int left=0,right=p.teb().sizePoses()-1;
    if(right<0 || permits(right)) return -1;
    while(left<right){
      int mid=(left+right)/2;
      if(permits(mid)) left=mid+1;
      else right=mid;
    }
    return right;
  }
};
