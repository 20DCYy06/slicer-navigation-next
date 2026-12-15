// Use the installed Noetic filter. Inputs are sorted measurement times, no ROS node.
#include <robot_localization/ekf.h>
#include <iostream>
#include <iomanip>
#include <array>
#include <cmath>

using namespace RobotLocalization;
int main() {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  std::cout<<std::setprecision(12);
  // Global velocity fusion. No GNSS. Compare the same sequence in each column.
  std::array<Ekf,5> filters;
  for(auto& f:filters) {
    auto q=f.getProcessNoiseCovariance();
    q(11,11)=.2;
    f.setProcessNoiseCovariance(q);
    f.setSensorTimeout(.25);
  }
  double t,vx,vy,w,dt;
  char source;
  double last=-1e10;
  while(std::cin>>t>>source>>vx>>vy>>w>>dt) {
    if (!(t>=last))return 1;
    last=t;
    if(source=='W')std::cout<<t;
    for(size_t k=0;k<filters.size();++k) {
      Measurement m;
      m.time_=t+2.;
      m.measurement_=Eigen::VectorXd::Zero(15);
      m.covariance_=Eigen::MatrixXd::Zero(15,15);
      m.updateVector_.assign(15,0);
      auto add=[&](int j,double v,double variance) {
        m.updateVector_[j]=1;
        m.measurement_[j]=v;
        m.covariance_(j,j)=variance;
      };
      // The ROS wrapper applies these constraints when two_d_mode is true.
      for(int j:{2,3,4,8,9,10,14}) add(j,0.,1e-6);
      bool fuse=true;
      switch(source) {
        case 'L':
          add(6,vx,std::pow(.002/dt,2));
          add(7,vy,std::pow(.002/dt,2));
          add(11,w,std::pow(.0007/dt,2));
          break;
        case 'W':
          if(k!=4)add(6,vx,.1);
          else fuse=false;
          if(k==1){add(7,0.,.1);add(11,w,.1);}
          break;
        case 'B':
          if(k<2)fuse=false;
          else {
            if(k==4)add(6,vx,.1);
            if(k!=3)add(7,0.,.1);
            add(11,w,.1);
          }
          break;
        default:return 2;
      }
      if (fuse) filters[k].processMeasurement(m);
      if(source=='W') {
        const auto& state=filters[k].getState();
        for(int j:{0,1,5,6,7,11})std::cout<<' '<<state(j);
      }
    }
    if(source=='W')std::cout<<'\n';
  }
}
