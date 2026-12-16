// Noetic 2.7.7 native EKF. No ROS transport or hardware. Synthetic mechanisms only.
#include <robot_localization/ekf.h>
#include <cmath>
#include <iomanip>
#include <iostream>

using namespace RobotLocalization;
namespace {
constexpr double rad = 3.141592653589793 / 180., xy_var = .06*.06;
struct Observation : Measurement {
  explicit Observation(double t) {
    time_ = 2.+t;
    measurement_ = Eigen::VectorXd::Zero(15);
    covariance_ = Eigen::MatrixXd::Zero(15,15);
    updateVector_.assign(15,0);
    for (int i : {2,3,4,8,9,10,14}) put(i,0.,1e-6); // two_d_mode
  }
  void put(int index, double z, double variance) {
    measurement_[index]=z;
    updateVector_[index]=1;
    covariance_(index,index)=variance;
  }
};
bool fix(Ekf& f, double t, double x, double y) {
  Observation m(t);
  m.mahalanobisThresh_=5.;
  m.put(0,x,xy_var);
  m.put(1,y,xy_var);
  const auto trace=[&] {return f.getEstimateErrorCovariance().topLeftCorner<2,2>().trace();};
  // A same-time LIO/initial update always precedes this call, hence no prediction here.
  if (std::abs(m.time_-f.getLastMeasurementTime())>1.e-8) std::abort();
  double before=trace();
  f.processMeasurement(m);
  return trace()<before;
}
void proxy() {
  // Hold the observed marginal medians of P+R fixed. No observed cross-terms
  // to yaw or velocity are available. Later residuals here are counterfactual.
  const double xx=131.63256, xy=245.31317, yy=604.90926;
  const double a=.5*std::atan2(2*xy,xx-yy);
  std::cout<<"case,dx,dy,distance,D,accepted,post_distance\n";
  auto report=[&](const char* name, double x,double y) {
    Ekf f;
    Observation m(0.);
    m.put(0,x,xx-xy_var);
    m.put(1,y,yy-xy_var);
    m.covariance_(0,1)=m.covariance_(1,0)=xy;
    f.processMeasurement(m);
    double d=std::sqrt((yy*x*x-2*xy*x*y+xx*y*y)/(xx*yy-xy*xy));
    bool accepted=fix(f,0.,0.,0.);
    std::cout<<name<<','<<x<<','<<y<<','<<std::hypot(x,y)<<','<<d<<','<<accepted<<','
             <<f.getState().head<2>().norm()<<'\n';
  };
  report("early_proxy",62.29+3.46,-10.08-8.56);
  report("later_vector",46.21-12.33,-5.83-4.21);
  report("max_D_at_19.531",-19.531*std::sin(a),19.531*std::cos(a));
  report("min_D_at_68.34",68.34*std::cos(a),68.34*std::sin(a));
}
struct Trial {const char* name; int xy_gap,wrong_end,good_from;};
void run(const Trial& s, bool candidate) {
  Ekf f;
  auto q=f.getProcessNoiseCovariance();
  q(11,11)=.2;
  f.setProcessNoiseCovariance(q);
  f.setSensorTimeout(.25);
  int rejected=0, last=0, longest=0;
  double x=0.,peak=0.,peak_yaw=0.,wrong=179.*rad;
  // A 34 m straight trajectory, 2 s ramps, 3 s rest before and after.
  // Tick 0 marks the synthetic absolute yaw disturbance. Perfect body velocities.
  for(int i=-60;i<=1460;++i) {
    const double t=(i+60)*.05;
    const double v=std::clamp(std::min(i,1400-i)*.0125,0.,.5);
    Observation wheel(t);
    wheel.put(6,v,.1);
    f.processMeasurement(wheel);
    if(candidate) {
      Observation body(t);
      body.put(7,0.,.1);
      body.put(11,0.,.1);
      f.processMeasurement(body);
    }
    if(i%2==0) {
      Observation lio(t);
      lio.put(6,v,.02*.02);
      lio.put(7,0.,.02*.02);
      lio.put(11,0.,.007*.007);
      f.processMeasurement(lio);
      if(i<0 || i>=s.xy_gap*20) {
        if(!fix(f,t,x,0.)) {
          ++rejected;
          longest=std::max(longest,++last);
        } else last=0;
      }
      if(i<0 || i<s.wrong_end || i>=s.good_from) {
        Observation yaw(t);
        yaw.put(5,i>=0 && i<s.wrong_end ? wrong : 0.,std::pow(4*rad,2));
        f.processMeasurement(yaw);
      }
    }
    const auto& z=f.getState();
    peak=std::max(peak,std::hypot(z[0]-x,z[1]));
    peak_yaw=std::max(peak_yaw,std::abs(z[5])/rad);
    x+=v*.05;
  }
  const auto& z=f.getState();
  std::cout<<s.name<<','<<candidate<<','<<s.xy_gap<<','<<rejected<<','<<longest<<','
           <<peak<<','<<std::hypot(z[0]-x,z[1])<<','<<peak_yaw<<','<<std::abs(z[5])/rad<<'\n';
}
}
int main() {
  std::cout<<std::fixed<<std::setprecision(4);
  proxy();
  std::cout<<"scenario,extra_body,xy_gap_s,rejected,max_run,max_error,end_error,max_yaw_deg,end_yaw_deg\n";
  for(Trial t: {Trial{"clean",0,0,0}, {"gap_only",5,0,0}, {"one",0,1,2},
                {"one_then_silent",0,1,2000},{"sustained",0,2000,2000},
                {"sustained_gap1",1,2000,2000},{"sustained_gap5",5,2000,2000},
                {"gap5_yaw_recovers",5,100,100}, {"gap5_no_yaw",5,0,2000}})
    for(bool candidate:{false,true}) run(t,candidate);
}
