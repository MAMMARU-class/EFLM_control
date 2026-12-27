#include "eflm_simulation/motor_model.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
void MotorModel::validate() const {
  if (rpm.size() < 2 || rpm.size() != torque.size() || rpm.front() != 0 ||
      torque.back() != 0 || !(peak > 0 && peak <= 9))
    throw std::invalid_argument("invalid motor curve");
  for (size_t i = 0; i < rpm.size(); ++i)
    if (!std::isfinite(rpm[i] + torque[i]) || torque[i] < 0 ||
        (i && (rpm[i] <= rpm[i - 1] || torque[i] > torque[i - 1])))
      throw std::invalid_argument("invalid motor point");
}
double MotorModel::limit(double command, double velocity, double cap,
                         bool speed_limit) const {
  cap = std::min(cap, peak);
  if (speed_limit && velocity * command > 0) {
    double speed = std::abs(velocity) * 30 / M_PI;
    if (speed >= rpm.back())
      return 0;
    auto i = std::upper_bound(rpm.begin(), rpm.end(), speed) - rpm.begin();
    double f = (speed - rpm[i - 1]) / (rpm[i] - rpm[i - 1]);
    cap = std::min(cap, torque[i - 1] + f * (torque[i] - torque[i - 1]));
  }
  return std::clamp(command, -cap, cap);
}
