#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>
using V = Eigen::Vector2d;
using J = Eigen::Matrix<double, 2, 3>;
using U = Eigen::Vector3d;
constexpr double dt = .002, g = 9.81,
                 m = .524106 + 2 * (.367986 + .753942 + .129376 + .036148 +
                                    .065788 + .018211);
inline V rot(double t, double x, double z = 0) {
  return {x * cos(t) + z * sin(t), z * cos(t) - x * sin(t)};
}
inline V turn(V a) { return {a.y(), -a.x()}; }
struct Point {
  V p, v;
  J j;
  U w;
  double rate;
};
struct Model {
  V com = V::Zero(), vel = V::Zero(), sensorV;
  Point foot[2];
  U momentum[2], spring[2], speed[2];
  double ds[2];
  std::vector<Point> links[2];
  static constexpr double masses[5] = {.753942, .129376, .036148, .065788,
                                       .018211};
  Model(std::vector<double> &x) {
    double p = x[3], w = x[16];
    V h = V(.1145, -.01255) + rot(p, -.1145, .01255),
      hv = w * turn(rot(p, -.1145, .01255));
    sensorV = hv + w * turn(rot(p, 0, .065695));
    auto add = [&](double mass, V r) {
      com += mass * (h + r) / m;
      vel += mass * (hv + w * turn(r)) / m;
    };
    add(.524106, rot(p, -.029111, .048024));
    add(.735972, rot(p, 0, .000002));
    for (int i = 0; i < 2; i++) {
      int k = 4 + 5 * i;
      U v = Eigen::Map<U>(&x[k + 13]);
      speed[i] = v;
      auto link = [&](const Point &a, double theta, U grad, double l,
                      double z = 0) -> Point {
        V r = rot(theta, l, z);
        double rate = w + grad.dot(v);
        return {a.p + r, a.v + rate * turn(r), a.j + turn(r) * grad.transpose(),
                grad, rate};
      };
      Point hip{h, hv, J::Zero(), U::Zero(), w};
      U a(1, 0, 0), b(1, 1, 0), c(1, 1, 1);
      double t = p + x[k] + 2 * atan2(.5373, .843391),
             s = t + x[k + 1] + 2 * atan2(.573576, .819152),
             u = t + x[k + 1] + x[k + 2];
      auto knee = link(hip, t, a, .13), ankle = link(knee, s, b, .14);
      foot[i] = link(ankle, u, c, .08);
      auto A = link(hip, t, a, .107), D = link(ankle, u, c, -.03);
      V delta = D.p - A.p, n = delta.normalized();
      J diff = D.j - A.j;
      spring[i] = diff.transpose() * n;
      U grad = diff.transpose() * turn(n) / delta.norm();
      double r = atan2(-n.y(), n.x());
      ds[i] = delta.norm() - .13500001;
      x[k + 3] = std::remainder(r - t - 2 * atan2(.592975, .805221), 2 * M_PI);
      x[k + 4] = delta.norm() - .137763;
      x[k + 16] = grad.dot(v) - v[0];
      x[k + 17] = spring[i].dot(v);
      links[i] = {
          link(hip, t, a, .024578, .003297), link(knee, s, b, .031476, .001273),
          link(ankle, u, c, .024164, -.002675),
          link(A, r, grad, .059368, -.001283), link(D, r, grad, -.03722)};
      constexpr double inertia[] = {.00187, .000284083, .00004352, .00008269,
                                    .00001485};
      momentum[i].setZero();
      for (int j = 0; j < 5; j++) {
        auto &l = links[i][j];
        com += masses[j] * l.p / m;
        vel += masses[j] * l.v / m;
        momentum[i] +=
            masses[j] * l.j.transpose() * l.v + inertia[j] * l.w * l.rate;
      }
    }
  }
  // Discrete momentum balance in translating base coordinates. Project out
  // the unknown axial spring reaction (including the travel stop).
  double force(const Model &old, int i, V specific, V tau) const {
    U r = (momentum[i] - old.momentum[i]) / dt + .03 * old.speed[i];
    r.head<2>() -= tau;
    for (int j = 0; j < 5; j++) {
      auto &a = old.links[i][j], &b = links[i][j];
      r += masses[j] *
           (a.j.transpose() * specific - (b.j - a.j).transpose() * b.v / dt);
      constexpr double inertia[] = {.00187, .000284083, .00004352, .00008269,
                                    .00001485};
      r -= inertia[j] * (b.w - a.w) * b.rate / dt;
    }
    U axis = old.spring[i].cross(old.foot[i].j.row(0).transpose());
    double d = axis.dot(old.foot[i].j.row(1).transpose());
    return std::clamp(axis.dot(r) * d / (d * d + 1e-10), -100., 500.);
  }
};
