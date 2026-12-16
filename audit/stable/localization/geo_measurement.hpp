#pragma once
#include <robot_localization/ekf.h>

struct Observation : RobotLocalization::Measurement {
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
inline void configure(RobotLocalization::Ekf& f) {
  auto q=f.getProcessNoiseCovariance();
  q(11,11)=.2;
  f.setProcessNoiseCovariance(q);
  f.setSensorTimeout(.25);
}
