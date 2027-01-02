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
  Eigen::Matrix<double, 5, 5> affine; // [q_h,q_k,ds,tau_h,tau_k] from [Y,F,1]
  V tau, q, dq, foot, vel, acc, force;
  double ankle, ds;
  bool contact;
};
struct Sample {
  V com, v, body, bodyVelocity;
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
#include <chrono>
using Clock = std::chrono::steady_clock;
inline double micros(Clock::time_point start) {
  return std::chrono::duration<double, std::micro>(Clock::now() - start)
      .count();
}
struct Settings {
  double angle = .35, force = 75, weight = 3e5;
  int iterations = 100;
  double vx = 40000, recovery = 40000;
  bool periodic = false;
  double wz = 3e5, fx = 1, fz = 1, ix = 100, vz = 20000, height = 2e6;
};
struct Result {
  Plan rows;
  std::string status = "invalid";
  double prediction = 0, build = 0, solve = 0, restore = 0, us = 0, eq = 0,
         violation = 0;
};
void prepare(Reference &);
Result optimize(Plan ref, int side, Robot state, int flight, Point touchdown,
                const Plan &previous, Settings settings);
V diagnostic(const Plan &, int, V);
