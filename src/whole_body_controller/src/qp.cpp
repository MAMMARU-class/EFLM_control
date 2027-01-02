#include "whole_body_controller/control.hpp"
#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <algorithm>
using namespace Eigen;
using J = Matrix<double, 2, 9>;
using V = Vector2d;
using Row = State::TransposeReturnType;
using Gradient = Matrix<double, 1, 9>;
struct Point {
  V p, bias;
  J jac;
};
// Clockwise rotations in the x-z plane. bias is Jdot*v.
V turn(V r) { return {r.y(), -r.x()}; }
Point link(Point a, double angle, Gradient g, const State &v, double x,
           double z = 0) {
  V r(x * cos(angle) + z * sin(angle), z * cos(angle) - x * sin(angle));
  double w = g.dot(v);
  return {a.p + r, a.bias - w * w * r, a.jac + turn(r) * g};
}
Torque qp(const State &q, const State &v, const bool *contact,
          const Reference &r, WarmStart &warm, bool &ok) {
  using Mass = Matrix<double, 9, 9>;
  Mass M = Mass::Zero();
  State h = State::Zero();
  auto body = [&](Point p, Gradient g, double mass, double inertia) {
    M.noalias() +=
        mass * p.jac.transpose() * p.jac + inertia * g.transpose() * g;
    h.noalias() += mass * p.jac.transpose() * (p.bias + V(0, 9.81));
  };
  Mass I = Mass::Identity();
  Point base{q.head<2>(), V::Zero(), I.topRows<2>()};
  Gradient pitch = I.row(2);
  Point hip = link(base, q[2], pitch, v, -.1145, .01255);
  hip.p += V(.1145, -.01255);
  body(link(hip, q[2], pitch, v, -.029111, .048024), pitch, .524106, .0019371);
  for (double sign : {-1., 1.})
    body(link(hip, q[2], pitch, v, sign * .000105, .000002), pitch, .367986,
         .00027863);
  Point foot[2];
  Matrix<double, 9, 8> B = Matrix<double, 9, 8>::Zero();
  for (int i = 0; i < 2; i++) {
    int k = 3 + 3 * i;
    Gradient a = pitch + I.row(k), b = a + I.row(k + 1), c = b + I.row(k + 2);
    double t = q[2] + q[k] + 2 * atan2(.5373, .843391),
           s = t + q[k + 1] + 2 * atan2(.573576, .819152),
           u = t + q[k + 1] + q[k + 2];
    Point knee = link(hip, t, a, v, .13), ankle = link(knee, s, b, v, .14);
    foot[i] = link(ankle, u, c, v, .08);
    body(link(hip, t, a, v, .024578, .003297), a, .753942, .00187);
    body(link(knee, s, b, v, .031476, .001273), b, .129376, .000284083);
    body(link(ankle, u, c, v, .024164, -.002675), c, .036148, .00004352);
    // Eliminate spring pivot and extension using the two attachment points.
    Point A = link(hip, t, a, v, .107), D = link(ankle, u, c, v, -.03);
    V delta = D.p - A.p;
    double length = delta.norm(), ds = length - (.137763 - .00276299);
    J diff = D.jac - A.jac;
    V n = delta / length;
    if (ds > 0)
      h.noalias() += diff.transpose() * n * (3.4 + 17430 * ds);
    Gradient g = turn(n).transpose() * diff / length;
    double theta = atan2(-n.y(), n.x());
    double alpha =
        (turn(n).dot(D.bias - A.bias) - 2 * g.dot(v) * n.dot(diff * v)) /
        length;
    auto rod = [&](Point origin, double x, double z, double mass,
                   double inertia) {
      Point p = link(origin, theta, g, v, x, z);
      p.bias += alpha * turn(p.p - origin.p);
      body(p, g, mass, inertia);
      h += g.transpose() * (inertia * alpha);
    };
    rod(A, .059368, -.001283, .065788, .00008269);
    rod(D, -.03722, 0, .018211, .00001485);
    M.diagonal().segment<2>(k).array() += .00002435 * 36;
    B.block<2, 2>(k, 2 * i).setIdentity();
    B.block<9, 2>(0, 4 + 2 * i) = foot[i].jac.transpose();
  }
  auto factor = M.ldlt();
  MatrixXd acc = factor.solve(B);
  State bias = factor.solve(-h);
  MatrixXd E = MatrixXd::Identity(8, 8), H = 1e-6 * E;
  VectorXd f = VectorXd::Zero(8);
  auto task = [&](MatrixXd A, VectorXd target, double weight) {
    H.noalias() += weight * A.transpose() * A;
    f.noalias() += weight * A.transpose() * target;
  };
  task(acc.row(2), VectorXd::Constant(1, -bias[2]), .2);
  // Stabilize the joint configuration during support and landing transitions.
  if (r.posture_weight > 0) {
    constexpr double kp = 6000;
    const double kd = 1.6 * std::sqrt(kp);
    for (int i = 0; i < 2; ++i) {
      const int k = 3 + 3 * i;
      V desired = kp * (r.q.segment<2>(2 * i) - q.segment<2>(k)) +
                  kd * (r.v.segment<2>(2 * i) - v.segment<2>(k));
      task(acc.middleRows(k, 2), desired - bias.segment<2>(k),
           r.posture_weight);
    }
  }
  MatrixXd C(16, 8);
  VectorXd d(16);
  int count = 0;
  for (int i = 0; i < 2; i++) {
    int k = 2 * i;
    auto F = E.middleRows(4 + k, 2);
    auto &p = foot[i];
    V drift = p.jac * bias + p.bias;
    if (contact[i]) {
      C.middleRows(count, 2) = p.jac * acc;
      d.segment<2>(count) = -drift;
      task(F, r.force.segment<2>(k), 1);
    } else {
      C.middleRows(count, 2) = F;
      d.segment<2>(count).setZero();
      p.p.x() -= q[0];
      p.jac(0, 0) -= 1.;
      drift = p.jac * bias + p.bias;
      V target = r.acc.segment<2>(k) + 900 * (r.foot.segment<2>(k) - p.p) +
                 50 * (r.vel.segment<2>(k) - p.jac * v);
      task(p.jac * acc, target - drift,
           r.next == i && !contact[1 - i] ? 1 : .04);
    }
    count += 2;
  }
  for (int j = 0; j < 4; j++) {
    double rpm = v[3 + j + j / 2] * 30 / M_PI;
    for (double sign : {1., -1.}) {
      C.row(count) = sign * E.row(j);
      d[count++] = std::clamp((285 - sign * rpm) * 9 / 130, 0., 9.);
    }
  }
  for (int i = 0; i < 2; i++)
    if (contact[i])
      for (double sign : {1., -1.}) {
        C.row(count) = sign * E.row(4 + 2 * i) - .4 * E.row(5 + 2 * i);
        d[count++] = 0;
      }
  // Active set: first four rows are permanent equalities.
  int ids[16] = {0, 1, 2, 3};
  int size = 4;
  ok = false;
  const int mask = int(contact[0]) + 2 * int(contact[1]);
  // Contact changes alter the meaning of the force constraints.
  for (int attempt = (warm.contacts == mask ? 0 : 1); attempt < 2; ++attempt) {
    const auto origin =
        (attempt == 0 ? warm.solution : decltype(warm.solution)::Zero()).eval();
    size = 4;
    if (attempt == 0)
      for (int j = 0; j < warm.count; ++j)
        ids[size++] = warm.active[j];
    // Solve for the correction to the last successful torque and force vector.
    const VectorXd gradient = f - H * origin;
    const VectorXd bounds = d.head(count) - C.topRows(count) * origin;
    for (int iter = 0; iter < 24; iter++) {
      MatrixXd K = MatrixXd::Zero(8 + size, 8 + size);
      K.topLeftCorner(8, 8) = H;
      VectorXd rhs(8 + size);
      rhs.head(8) = gradient;
      for (int j = 0; j < size; j++) {
        K.row(8 + j).head(8) = C.row(ids[j]);
        K.col(8 + j).head(8) = C.row(ids[j]).transpose();
        rhs[8 + j] = bounds[ids[j]];
      }
      VectorXd x = K.partialPivLu().solve(rhs);
      if (!x.allFinite() || (K * x - rhs).lpNorm<Infinity>() > 1e-5)
        break;
      Index index;
      if (size > 4 && x.tail(size - 4).minCoeff(&index) < -1e-7) {
        ids[index + 4] = ids[--size];
        continue;
      }
      VectorXd violation =
          C.middleRows(4, count - 4) * x.head(8) - bounds.segment(4, count - 4);
      if (violation.maxCoeff(&index) < 1e-7) {
        ok = true;
        warm.solution = origin + x.head(8);
        warm.contacts = mask;
        warm.count = size - 4;
        std::copy_n(ids + 4, warm.count, warm.active);
        return warm.solution.head<4>();
      }
      if (size == 8)
        break;
      ids[size++] = index + 4;
    }
  }
  warm.contacts = -1;
  Torque fallback = r.tau;
  for (int j = 0; j < 4; j++)
    fallback[j] = std::clamp(fallback[j], -d[5 + 2 * j], d[4 + 2 * j]);
  return fallback;
}
