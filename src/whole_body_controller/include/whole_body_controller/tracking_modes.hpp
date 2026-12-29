#pragma once
#include "whole_body_controller/control.hpp"
inline Torque position_pd(const Reference &r, const State &q, const State &v) {
  Torque tau = r.tau;
  for (int j = 0; j < 4; j++) {
    int k = 3 + j + j / 2;
    tau[j] += (j % 2 ? 12 : 15) * (r.q[j] - q[k]) +
              (j % 2 ? .45 : .55) * (r.v[j] - v[k]);
  }
  return tau;
}
