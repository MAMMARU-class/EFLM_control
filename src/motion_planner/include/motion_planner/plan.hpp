#pragma once
#include <Eigen/Dense>
#include <string>
#include <vector>
using V = Eigen::Vector2d;
using Angles = Eigen::Vector3d;
constexpr double robotMass =
    .524106 + 2 * (.367986 + .753942 + .129376 + .036148 + .065788 + .018211);
constexpr double dt = .002;
struct Leg {
  V tau, q, dq, foot, vel, acc, force;
  double ankle, ds;
  bool contact;
};
struct Sample {
  V com, v, body;
  Leg leg[2];
};
using Plan = std::vector<Sample>;
struct Reference {
  Plan start, steady;
  double stride;
  explicit Reference(std::string path);
  Sample at(int t) const;
  int transition(int t, int leg, bool contact) const;
};
struct Point {
  V p, v;
};
struct Robot {
  Point com, feet[2];
  Angles q[2];
  double ds[2];
};
Robot measure(const std::vector<double> &x);
struct Result {
  Plan rows;
  double residual = 0, us = 0;
};
Result optimize(Plan ref, int side, Robot state, int flight, V previous);
