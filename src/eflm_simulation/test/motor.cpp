#include "eflm_simulation/motor_model.hpp"
#include <cmath>
int main() {
  MotorModel m{{0, 159, 233, 285}, {9, 9, 3, 0}, 9};
  m.validate();
  for (int s : {-1, 1}) {
    auto drive = [&](double rpm) {
      return s * m.limit(12 * s, s * rpm * M_PI / 30, 9, true);
    };
    if (drive(0) != 9 || std::abs(drive(196) - 6) > 1e-9 || drive(300) != 0 ||
        drive(-300) != 9 || m.limit(s * 10, s * 100, 4, false) != s * 4)
      return 1;
  }
}
