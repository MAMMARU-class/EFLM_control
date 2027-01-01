#pragma once
#include <Eigen/Core>
using State = Eigen::Matrix<double, 9, 1>;
using Torque = Eigen::Vector4d;
struct Reference {
  Torque tau, q, v, foot, vel, acc, force;
  int next;
  double posture_weight = 0;
};
struct WarmStart {
  Eigen::Matrix<double, 8, 1> solution = Eigen::Matrix<double, 8, 1>::Zero();
  int active[4]{};
  int count = 0;
  int contacts = -1;
};
Torque qp(const State &, const State &, const bool *, const Reference &,
          WarmStart &, bool &);
