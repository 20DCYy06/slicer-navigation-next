// Compare recorded input streams with a synthetic fault on the same motion.
// This is not closed loop. Output pose is compared against the recorded global filter.
#include "geo_measurement.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>

namespace {
constexpr double rad=3.141592653589793/180.;
struct Event {double t; char kind; double x,y,a,xx,yy,aa,xy;};
struct Filter : RobotLocalization::Ekf {
  int reject_pos=0,reject_heading=0;
  void correct(const RobotLocalization::Measurement& m) override {
    const auto& p=getEstimateErrorCovariance();
    double xx=p(0,0), aa=p(5,5);
    Ekf::correct(m);
    if(m.updateVector_[0] && getEstimateErrorCovariance()(0,0)==xx) ++reject_pos;
    if(m.updateVector_[5] && getEstimateErrorCovariance()(5,5)==aa) ++reject_heading;
  }
};
struct Trial {const char *name; int wrong_s, gap_s; bool bad_seed=false;};
double pct(std::vector<double> v, double q) {
  std::sort(v.begin(),v.end());
  return v.at(size_t((v.size()-1)*q));
}
void replay(const std::vector<Event>& input, const Trial& tr, double start, bool body, bool limit, double qyaw=-1.) {
  Filter f;
  configure(f);
  if(qyaw>=0.) {
    auto q=f.getProcessNoiseCovariance();
    q(5,5)=qyaw;
    f.setProcessNoiseCovariance(q);
  }
  bool initialized=false;
  int wrong=0,missing=0;
  double first_admitted=-1.,first_good=-1.;
  std::vector<double> dist,angle;
  for (const auto& e:input) {
    // Use the first available recorded posterior only as the initial pose.
    if (!initialized && e.kind!='G') continue;
    double t=e.t-start;
    if (e.kind=='G' && initialized) {
      if (t < 0) continue;
      // Read the predicted value at its own observation stamp, leaving f untouched.
      double dt=e.t+2.-f.getLastMeasurementTime();
      if(dt < -1e-8) std::abort();
      auto snapshot=f;
      if(dt>0.) snapshot.predict(e.t+2.,dt);
      const auto& z=snapshot.getState();
      dist.push_back(std::hypot(z[0]-e.x,z[1]-e.y));
      angle.push_back(std::abs(std::remainder(z[5]-e.a,360.*rad))/rad);
      continue;
    }
    bool inject=false;
    Observation m(e.t);
    switch(e.kind) {
      case 'G':
        m.put(0,e.x,e.xx); m.put(1,e.y,e.yy); m.put(5,tr.bad_seed ? std::remainder(e.a+179.*rad,360.*rad) : e.a,e.aa);
        m.covariance_(0,1)=m.covariance_(1,0)=e.xy;
        initialized=true;
        break;
      case 'P':
        if(t>=0. && t<tr.gap_s) {++missing;continue;}
        m.put(0,e.x,e.xx); m.put(1,e.y,e.yy);
        m.covariance_(0,1)=m.covariance_(1,0)=e.xy;
        m.mahalanobisThresh_=5.;
        break;
      case 'Y':
        inject=t>=0. && (tr.wrong_s<0 ? wrong==0 : t<tr.wrong_s);
        if(inject) ++wrong;
        m.put(5,inject ? std::remainder(e.a+179.*rad,360.*rad) : e.a,e.aa);
        if(limit) m.mahalanobisThresh_=5.;
        break;
      case 'W': m.put(6,e.x,e.xx); break;
      case 'L': m.put(6,e.x,e.xx); m.put(7,e.y,e.yy); m.put(11,e.a,e.aa); break;
      case 'B': if(!body) continue;
                m.put(7,e.y,e.yy); m.put(11,e.a,e.aa); break;
      default: std::abort();
    }
    int before=f.reject_heading;
    f.processMeasurement(m);
    if(inject && before==f.reject_heading && first_admitted<0.) first_admitted=t;
    if(e.kind=='Y' && t>=tr.wrong_s && !inject && before==f.reject_heading && first_good<0.) first_good=t;
  }
  if(qyaw>=0.) std::cout<<std::setprecision(8)<<qyaw<<','<<std::setprecision(4)<<first_good<<',';
  std::cout<<tr.name<<','<<body<<','<<limit<<','<<wrong<<','<<missing<<','<<first_admitted
           <<','<<f.reject_heading<<','<<f.reject_pos<<','<<pct(dist,.95)<<','<<pct(dist,1.)
           <<','<<dist.back()<<','<<pct(angle,.95)<<','<<pct(angle,1.)<<','<<angle.back()<<'\n';
}
}
int main(int argc,char** argv) {
  if(argc!=2 && argc!=3)return 2;
  std::vector<Event> inputs;
  Event e{};
  double age;
  while(std::cin>>e.t>>e.kind>>e.x>>e.y>>e.a>>e.xx>>e.yy>>e.aa>>e.xy>>age) {
    if(!inputs.empty() && e.t<inputs.back().t) return 3;
    inputs.push_back(e);
  }
  if(!std::cin.eof()||inputs.empty()) return 4;
  if(argc==3) std::cout<<"Qyaw,first_correct_input_admitted_s,";
  std::cout<<std::fixed<<std::setprecision(4)
           <<"trial,body,yaw_gate,flipped,removed,first_admitted_s,yaw_rejected,xy_rejected,"
             "xy_p95_m,xy_max_m,xy_end_m,yaw_p95_deg,yaw_max_deg,yaw_end_deg\n";
  if(argc==3) {
    const double q=std::stod(argv[2]);
    if(!std::isfinite(q)||q<=0.)return 5;
    for(Trial tr:{Trial{"recorded",0,0},{"long_pair",12,10},{"extended_pair",40,10},
                  {"bad_seed",0,0,true}}) {
      for(double yaw:{.06,q}) for(bool gate:{false,true})
        replay(inputs,tr,tr.bad_seed ? 0. : std::stod(argv[1]),true,gate,yaw);
    }
    return 0;
  }
  for(Trial tr: {Trial{"recorded",0,0},{"one",-1,0},{"wrong_only",12,0},
                 {"loss_only",0,10},{"short_pair",5,5},{"long_pair",12,10}}) {
    for(bool body:{false,true}) for(bool limit:{false,true})
      replay(inputs,tr,std::stod(argv[1]),body,limit);
  }
}
