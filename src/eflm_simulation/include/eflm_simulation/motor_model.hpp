#pragma once
#include <vector>
struct MotorModel {
  std::vector<double> rpm, torque;
  double peak;
  void validate() const;
  double limit(double command, double velocity, double cap,
               bool speed_limit) const;
};
