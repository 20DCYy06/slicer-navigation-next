// Offline experiment. No NodeHandle, devices, or ROS publishers. Little endian.
#include <teb_local_planner/optimal_planner.h>
#include <boost/property_tree/json_parser.hpp>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "prior_grid.h"

namespace tp = teb_local_planner;
using Clock = std::chrono::steady_clock;
using Plan = std::vector<geometry_msgs::PoseStamped>;

struct Pt { double x,y,yaw; };
struct XY { double x,y; };
struct Frame {
  double t,age,v,w,cmd,rot;
  std::vector<Pt> global,local;
  std::vector<XY> obs;
  bool read(std::istream& input) {
    double fields[6];
    uint32_t n[3];
    if (!input.read(reinterpret_cast<char*>(fields),sizeof(fields))){
      if (!input.gcount() && input.eof()) return false;
      throw std::runtime_error("partial frame");
    }
    t=fields[0];age=fields[1];v=fields[2];w=fields[3];cmd=fields[4];rot=fields[5];
    input.read(reinterpret_cast<char*>(n),sizeof(n));
    if (!input || !n[0] || n[1]<2 || n[0]>10000 || n[1]>10000 || n[2]>1000000)
      throw std::runtime_error("invalid input");
    global.resize(n[0]);local.resize(n[1]);obs.resize(n[2]);
    input.read(reinterpret_cast<char*>(global.data()),n[0]*sizeof(Pt));
    input.read(reinterpret_cast<char*>(local.data()),n[1]*sizeof(Pt));
    input.read(reinterpret_cast<char*>(obs.data()),n[2]*sizeof(XY));
    if (!input) throw std::runtime_error("partial data");
    return true;
  }
};

geometry_msgs::PoseStamped pose(const Pt& p) {
  geometry_msgs::PoseStamped v;
  v.pose.position.x=p.x; v.pose.position.y=p.y;
  v.pose.orientation.z=sin(p.yaw*.5); v.pose.orientation.w=cos(p.yaw*.5);
  return v;
}

// Only the preceding *published* band is known. Its optimized time intervals
// were not recorded. Compare dt_ref with the native initialization estimate.
void seedBand(tp::TimedElasticBand& band, const tp::TebConfig& cfg,
              const std::string& file, bool geometric) {
  std::ifstream in(file);
  Pt a,b;
  auto read=[&](Pt& p) {
    if (!(in >> p.x >> p.y >> p.yaw) ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw))
      throw std::invalid_argument("bad history pose");
  };
  read(a);
  band.addPose(a.x,a.y,a.yaw,true);
  while (!(in>>std::ws).eof()) {
    read(b);
    double dt=cfg.trajectory.dt_ref;
    if (geometric) {
      const double estimate=std::max(std::hypot(a.x-b.x,a.y-b.y)/cfg.robot.max_vel_x,
        std::abs(g2o::normalize_theta(a.yaw-b.yaw))/cfg.robot.max_vel_theta);
      if (estimate>0.) dt=estimate;
    }
    band.addPoseAndTimeDiff(b.x,b.y,b.yaw,dt);
    a=b;
  }
  if (band.sizePoses()<2) throw std::invalid_argument("history needs two poses");
  band.setPoseVertexFixed(band.sizePoses()-1,true);
}

int main(int argc,char** argv) try {
  if (argc<3) {
    std::cerr<<"replay TASK.json TASK.bin [--cold] [--empty] [--start S] [--end S] [--repeat N] "
               "[--grids TASK.grids.gz [--recorded | --check POSE_INDEX]] "
               "[--history PREV.band [--geometric-dt]] [--expire-ms MS]\n";
    return 2;
  }
  ros::Time::init();
  std::ifstream input(argv[2],std::ios::binary);
  if (!input) throw std::runtime_error("input not found");
  boost::property_tree::ptree params;
  boost::property_tree::read_json(argv[1],params);
  tp::TebConfig cfg;
#define PARAM(group, name) cfg.group.name = params.get<decltype(cfg.group.name)>(#name)
  cfg.trajectory.teb_autosize=params.get<bool>("teb_autosize"); PARAM(trajectory,dt_ref); PARAM(trajectory,dt_hysteresis);
  PARAM(trajectory,min_samples); PARAM(trajectory,max_samples); PARAM(trajectory,global_plan_overwrite_orientation);
  PARAM(trajectory,allow_init_with_backwards_motion); PARAM(trajectory,global_plan_viapoint_sep);
  PARAM(trajectory,via_points_ordered); PARAM(trajectory,exact_arc_length);
  PARAM(trajectory,force_reinit_new_goal_dist); PARAM(trajectory,force_reinit_new_goal_angular);
  PARAM(robot,max_vel_x); PARAM(robot,max_vel_y); PARAM(robot,max_vel_theta); PARAM(robot,max_vel_x_backwards);
  PARAM(robot,acc_lim_x); PARAM(robot,acc_lim_y); PARAM(robot,acc_lim_theta); PARAM(robot,min_turning_radius);
  PARAM(goal_tolerance,free_goal_vel);
  PARAM(obstacles,min_obstacle_dist); PARAM(obstacles,inflation_dist); PARAM(obstacles,include_dynamic_obstacles);
  PARAM(obstacles,legacy_obstacle_association); PARAM(obstacles,obstacle_poses_affected);
  PARAM(obstacles,obstacle_association_force_inclusion_factor); PARAM(obstacles,obstacle_association_cutoff_factor);
  PARAM(obstacles,costmap_obstacles_behind_robot_dist);
  PARAM(optim,no_inner_iterations); PARAM(optim,no_outer_iterations); PARAM(optim,penalty_epsilon);
  PARAM(optim,weight_max_vel_x); PARAM(optim,weight_max_vel_theta); PARAM(optim,weight_acc_lim_x);
  PARAM(optim,weight_acc_lim_theta); PARAM(optim,weight_kinematics_nh); PARAM(optim,weight_kinematics_forward_drive);
  PARAM(optim,weight_optimaltime); PARAM(optim,weight_shortest_path); PARAM(optim,weight_obstacle);
  PARAM(optim,weight_inflation); PARAM(optim,weight_viapoint); PARAM(optim,weight_adapt_factor);
  PARAM(optim,obstacle_cost_exponent);
#undef PARAM
  if (params.get<bool>("enable_homotopy_class_planning") || cfg.robot.max_vel_y!=0 ||
      params.get<std::string>("footprint_model.type")!="polygon") throw std::runtime_error("unexpected config");
  tp::Point2dContainer polygon;
  for (auto &pt:params.get_child("footprint_model.vertices")){
    if(pt.second.size()!=2) throw std::runtime_error("bad vertices");
    polygon.emplace_back(pt.second.front().second.get_value<double>(),pt.second.back().second.get_value<double>());
  }
  bool empty=false,recorded=false,geometric=false;
#ifdef TEB_6550639
  bool reject_divergent=false;
  int chi_limit=10;
#endif
  std::string history;
  double expiry=0.;
  int check=-1;
  std::unique_ptr<PriorGrid> grid;
  double start=0,end=1e6;
  int repeat=1;
  for(int i=3;i<argc;++i) {
    std::string key=argv[i];
    auto number=[&](){if(++i>=argc) throw std::runtime_error("missing value");return std::stod(argv[i]);};
    if(key=="--cold") cfg.trajectory.force_reinit_new_goal_dist=0;
    else if(key=="--empty") empty=true;
    else if(key=="--grids" && i+1<argc) grid.reset(new PriorGrid(argv[++i],polygon));
    else if(key=="--recorded") recorded=true;
    else if(key=="--history" && i+1<argc) history=argv[++i];
    else if(key=="--geometric-dt") geometric=true;
#ifdef TEB_6550639
    else if(key=="--reject-divergent") reject_divergent=true;
    else if(key=="--max-chi") {
      double chi=number();
      if (!(chi>=0. && chi<=100. && chi==std::floor(chi)))
        throw std::invalid_argument("expected integer in upstream dynamic range");
      chi_limit=static_cast<int>(chi);
    }
#endif
    else if(key=="--expire-ms") {
      expiry=number();
      if (!std::isfinite(expiry) || !(expiry>0.)) throw std::invalid_argument("invalid timing limit");
    }
    else if(key=="--check") check=static_cast<int>(number());
    else if(key=="--start") start=number();
    else if(key=="--end") end=number();
    else if(key=="--repeat") repeat=static_cast<int>(number());
    else if(key=="--max-samples") cfg.trajectory.max_samples=static_cast<int>(number());
    else if(key=="--length-weight") cfg.optim.weight_shortest_path=number();
    else if(key=="--reinit") cfg.trajectory.force_reinit_new_goal_dist=number();
    else throw std::runtime_error("unknown argument "+key);
  }
  if((!grid && (recorded || check>=0)) || (recorded && (empty || check>=0 ||
       repeat!=1 || !history.empty() || expiry)) || (grid && empty) ||
       (geometric && history.empty()) || repeat<1)
    throw std::invalid_argument("invalid grid replay mode");
  tp::ObstContainer obstacles;
  tp::ViaPointContainer vias;
  auto footprint=boost::make_shared<tp::PolygonRobotFootprint>(polygon);
#ifdef TEB_6550639
  cfg.robot_model=footprint;
  // Same batch statistics in both arms. Default from dynamic reconfigure.
  cfg.recovery.divergence_detection_enable=true;
  cfg.recovery.divergence_detection_max_chi_squared=chi_limit;
  tp::TebOptimalPlanner planner(cfg,&obstacles,tp::TebVisualizationPtr(),&vias);
#else
  tp::TebOptimalPlanner planner(cfg,&obstacles,footprint,tp::TebVisualizationPtr(),&vias);
#endif
  if (!history.empty()) seedBand(planner.teb(),cfg,history,geometric);
  Frame f;
  std::cout<<std::fixed<<std::setprecision(6)
           <<"t,rep,field_n,field_age_ms,field_v,field_w,obs,via,ok,n,length,dt_sum,min_dt,max_dt,turn,v,w,solver_ms"
           <<(grid?",map_ms,source_ms,reject_i,reject_m,reset":"")
#ifdef TEB_6550639
           <<",chi2,divergent"
#endif
           <<'\n';
  while(f.read(input)){
    if(f.t>end) break;
    if(grid) grid->read(f.t);
    if(f.t<start) continue;
    if(grid && !recorded) grid->nativeObstacles(f.obs);
    const Pt& a=f.local.front(); // fixed by upstream at robot pose
    Plan plan;
    for(const auto& p:f.global) plan.push_back(pose(p));
    if(plan.size()==1) plan.insert(plan.begin(),pose(a));
    vias.clear();
    Pt last=f.global.front();
    for(const auto& p:f.global){
      if(std::hypot(last.x-p.x,last.y-p.y)<cfg.trajectory.global_plan_viapoint_sep) continue;
      vias.emplace_back(p.x,p.y);
      last=p;
    }
    plan.front()=pose(a);
    geometry_msgs::Twist vel;
    vel.linear.x=f.v;vel.angular.z=f.w;
    obstacles.clear();
    if(!empty && !recorded) for(const auto& pt:f.obs) {
      const double x=pt.x-a.x,y=pt.y-a.y;
      if(x*cos(a.yaw)+y*sin(a.yaw)<0 && std::hypot(x,y)>cfg.obstacles.costmap_obstacles_behind_robot_dist) continue;
      obstacles.emplace_back(new tp::PointObstacle(pt.x,pt.y));
    }
    for(int it=0;it<repeat;++it){
      const auto begin=Clock::now();
      bool ok=true;
      if(recorded) {
        // No optimization. Dummy dt is ignored by the native geometric check.
        auto& raw=planner.teb();
        raw.clearTimedElasticBand();
        raw.addPose(a.x,a.y,a.yaw);
        for(size_t i=1;i<f.local.size();++i){
          const auto& b=f.local[i];
          raw.addPoseAndTimeDiff(b.x,b.y,b.yaw,cfg.trajectory.dt_ref);
        }
      } else ok=planner.plan(plan,&vel,cfg.goal_tolerance.free_goal_vel);
      const double ms=recorded?0:std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
      const auto& band=planner.teb();
      double vx=0,vy=0,omega=0;
#ifdef TEB_6550639
      const auto& stats=planner.optimizer()->batchStatistics();
      const double chi=(!recorded && ok && !stats.empty())?stats.back().chi2:NAN;
      const bool divergent=!recorded && ok && planner.hasDiverged();
      if (reject_divergent && divergent) ok=false;
#endif
      if(!recorded) ok=ok && planner.getVelocityCommand(vx,vy,omega,cfg.trajectory.control_look_ahead_poses);
      double lo=1e8,hi=-1e8,turn=0;
      for(int i=0;i<band.sizeTimeDiffs();++i) {
        lo=std::min(lo,band.TimeDiff(i));hi=std::max(hi,band.TimeDiff(i));
        turn+=std::abs(g2o::normalize_theta(band.Pose(i+1).theta()-band.Pose(i).theta()));
      }
      std::cout<<f.t<<','<<it<<','<<f.local.size()<<','<<f.age<<','<<f.cmd<<','<<f.rot<<','
               <<(recorded?f.obs.size():obstacles.size())<<','<<vias.size()<<','<<ok<<','<<band.sizePoses()<<','
               <<band.getAccumulatedDistance()<<',';
      if(recorded) std::cout<<"nan,nan,nan,"<<turn<<",nan,nan,nan";
      else std::cout<<band.getSumOfAllTimeDiffs()<<','<<lo<<','<<hi<<','
                    <<turn<<','<<vx<<','<<omega<<','<<ms;
      bool reset=!ok || (expiry>0. && ms>expiry);
      if(grid){
        const int hit=grid->firstRejection(planner);
        double distance=hit<0?-1:0;
        for(int i=1;i<=hit;++i) distance+=(band.Pose(i).position()-band.Pose(i-1).position()).norm();
        reset=reset || (hit>=0 && hit<=check);
        std::cout<<','<<grid->age<<','<<grid->source_age<<','<<hit<<','<<distance<<','<<reset;
      }
#ifdef TEB_6550639
      std::cout<<','<<chi<<','<<divergent;
#endif
      std::cout<<'\n';
      if (reset) planner.clearPlanner();
    }
  }
  return 0;
} catch(const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
