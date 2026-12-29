#include "motion_planner/plan.hpp"
using namespace Eigen;
namespace {
constexpr double mass = robotMass;
V rot(double t, double x, double z = 0) {
  return {x * cos(t) + z * sin(t), z * cos(t) - x * sin(t)};
}
V turn(V p) { return {p.y(), -p.x()}; }
Point move(Point a, double t, double w, double x, double z = 0) {
  V d = rot(t, x, z);
  return {a.p + d, a.v + w * turn(d)};
}
const double hip0 = 2 * atan2(.5373, .843391),
             knee0 = 2 * atan2(.573576, .819152);
} // namespace
Robot measure(const std::vector<double> &x) {
  Robot r;
  Point hip = move({V(x[1] + .1145, x[2] - .01255), V(x[14], x[15])}, x[3],
                   x[16], -.1145, .01255);
  r.com = {V::Zero(), V::Zero()};
  auto add = [&](Point p, double m) {
    r.com.p += m * p.p / mass;
    r.com.v += m * p.v / mass;
  };
  add(move(hip, x[3], x[16], -.029111, .048024), .524106);
  add(move(hip, x[3], x[16], 0, .000002), 2 * .367986);
  for (int i = 0; i < 2; i++) {
    int j = 4 + 5 * i;
    r.q[i] = Map<const Angles>(&x[j]);
    r.ds[i] = x[j + 4] + .00276299;
    double a = x[3] + hip0 + x[j], b = a + knee0 + x[j + 1],
           c = b - knee0 + x[j + 2];
    double wa = x[16] + x[j + 13], wb = wa + x[j + 14], wc = wb + x[j + 15];
    Point knee = move(hip, a, wa, .13), ankle = move(knee, b, wb, .14);
    r.feet[i] = move(ankle, c, wc, .08);
    add(move(hip, a, wa, .024578, .003297), .753942);
    add(move(knee, b, wb, .031476, .001273), .129376);
    add(move(ankle, c, wc, .024164, -.002675), .036148);
    auto A = move(hip, a, wa, .107);
    double t = a + 2 * atan2(.592975, .805221) + x[j + 3], w = wa + x[j + 16];
    add(move(A, t, w, .059368, -.001283), .065788);
    auto lower = move(A, t, w, .137763 + x[j + 4] - .03722);
    lower.v += rot(t, x[j + 17]);
    add(lower, .018211);
  }
  return r;
}
namespace {
// Stage 1 polar closure. Inputs: hip-to-pad vector, GRF, absolute knee, spring
// travel.
using Input = Matrix<double, 6, 1>;
using Output = Matrix<double, 5, 1>;
Output geometry(Input x) {
  V y = x.head<2>(), g = -x.segment<2>(2);
  double k = x[4], s = x[5], ck = cos(k), sk = sin(k), S = .135 + s;
  double D = sqrt(.14 * .14 + .023 * .023 + 2 * .14 * .023 * ck),
         dk = -.14 * .023 * sk / D;
  double c = (.03 * .03 + D * D - S * S) / (.06 * D), root = sqrt(1 - c * c);
  double ankle = atan2(.023 * sk, .14 + .023 * ck) + acos(c);
  double ak = .023 * (.14 * ck + .023) / (D * D) -
              (1 - (.0009 - S * S) / (D * D)) * dk / (.06 * root);
  double as = S / (.03 * D * root);
  V toe = rot(0, .13) + rot(k, .14) + rot(k - ankle, .08);
  V pk = turn(rot(k, .14)) + (1 - ak) * turn(rot(k - ankle, .08)),
    ps = -as * turn(rot(k - ankle, .08));
  double radial = y.dot(g) / y.norm(), moment = turn(y).dot(g);
  V load = radial * toe.normalized() + moment * turn(toe) / toe.squaredNorm();
  return {toe.norm() - y.norm(), 3.4 + 17430 * s + load.dot(ps),
          atan2(-y.y(), y.x()) - atan2(-toe.y(), toe.x()) - hip0, moment,
          load.dot(pk)};
}
constexpr int controls = 8, nvar = 14;
using Basis = Matrix<double, 1, controls>;
Basis spline(double u) {
  Basis b = Basis::Zero();
  if (u >= 1) {
    b[7] = 1;
    return b;
  }
  auto knot = [](int i) { return std::clamp((i - 3) * .2, 0., 1.); };
  b[3 + int(u * 5)] = 1;
  for (int p = 1; p <= 3; p++)
    for (int i = 0; i < 8; i++) {
      double a = knot(i + p) - knot(i), d = knot(i + p + 1) - knot(i + 1);
      b[i] = (a ? b[i] * (u - knot(i)) / a : 0) +
             (d && i < 7 ? b[i + 1] * (knot(i + p + 1) - u) / d : 0);
    }
  return b;
}
// Last control fixed at zero. Integrate cubic basis by composite Simpson.
MatrixXd forceMap(double u) {
  MatrixXd B = MatrixXd::Zero(2, nvar);
  B.block(0, 0, 1, 7) = B.block(1, 7, 1, 7) = spline(u).head<7>();
  return B;
}
struct Problem {
  MatrixXd H = MatrixXd::Identity(nvar, nvar) * 1e-5;
  VectorXd f = VectorXd::Zero(nvar);
  std::vector<RowVectorXd> constraints;
  std::vector<double> lower, upper;
  void cost(MatrixXd A, VectorXd b, double w) {
    H.noalias() += w * A.transpose() * A;
    f.noalias() += w * A.transpose() * b;
  }
  void bound(RowVectorXd a, double lo, double hi) {
    double scale = std::max(1e-9, a.norm());
    constraints.push_back(a / scale);
    lower.push_back(lo / scale);
    upper.push_back(hi / scale);
  }
  VectorXd solve() {
    int n = lower.size();
    MatrixXd A(n, nvar);
    for (int i = 0; i < n; i++)
      A.row(i) = constraints[i];
    Map<VectorXd> l(lower.data(), n), u(upper.data(), n);
    VectorXd dual = VectorXd::Zero(n), z = A * H.ldlt().solve(f), x;
    constexpr double rho = .00005;
    auto factor = (H + rho * A.transpose() * A).ldlt();
    for (int j = 0; j < 180; j++) {
      x = factor.solve(f + rho * A.transpose() * (z - dual));
      VectorXd y = A * x;
      VectorXd old = z;
      z = (y + dual).cwiseMax(l).cwiseMin(u);
      dual += y - z;
      if ((y - z).lpNorm<Infinity>() < 1e-4 &&
          (z - old).lpNorm<Infinity>() < .002)
        break;
    }
    return x;
  }
};
struct Knot {
  Input x;
  MatrixXd D;
};
} // namespace
Result optimize(Plan ref, int side, Robot state, int flight, V previous) {
  int n = ref.size() - 1;
  Problem qp;
  MatrixXd eye = MatrixXd::Identity(nvar, nvar);
  for (int i = 0; i < 7; i++) {
    qp.bound(eye.row(i + 7), 0, 1e5);
    for (double sign : {-1., 1.})
      qp.bound(sign * eye.row(i) - .4 * eye.row(i + 7), -1e5, 0);
  }
  MatrixXd P = MatrixXd::Zero(2, nvar), W = P, F = forceMap(0);
  V p = state.com.p, v = state.com.v, gravity(0, -9.81);
  qp.cost(F, previous, .02);
  std::vector<Knot> knots;
  MatrixXd lastQ;
  V lastOffset;
  int last = 0;
  for (int i = 0; i <= n; i++) {
    if (i) {
      auto mid = forceMap((i - .5) / n), next = forceMap(double(i) / n);
      P += dt * W + dt * dt / (6 * mass) * (F + 2 * mid);
      W += dt / (6 * mass) * (F + 4 * mid + next);
      F = next;
      p += dt * v + .5 * dt * dt * gravity;
      v += dt * gravity;
    }
    auto &r = ref[i];
    auto &leg = r.leg[side];
    qp.cost(P, r.com - p, 10. / n);
    qp.cost(W, r.v - v, 1. / n);
    qp.cost(F, leg.force, .00006 / n);
    if (i == n) {
      double t = flight * dt;
      qp.cost(P, r.com - p, 100);
      qp.cost(W, r.v - v, 3);
      qp.cost(P + t * W, r.com - p + t * (r.v - v), 200);
    }
    V y = state.feet[side].p - r.body + r.com - p;
    Input x;
    x << leg.foot - r.body, leg.force, leg.q[1] + knee0, std::max(0., leg.ds);
    MatrixXd D = MatrixXd::Zero(6, nvar);
    D.topRows(2) = -P;
    D.middleRows(2, 2) = F;
    Matrix<double, 5, 6> J;
    for (int j = 0; j < 6; j++) {
      Input h = Input::Unit(j) * 1e-6;
      J.col(j) = (geometry(x + h) - geometry(x - h)) / 2e-6;
    }
    if (!J.allFinite())
      return {};
    Output o = geometry(x);
    Input delta = Input::Zero();
    delta.head<2>() = y - x.head<2>();
    delta.segment<2>(2) = -leg.force;
    // Schur elimination of local knee and spring increments.
    Matrix2d L = J.topRightCorner<2, 2>();
    if (std::abs(L.determinant()) < 1e-5)
      return {};
    D.bottomRows(2) = -L.inverse() * J.topLeftCorner<2, 4>() * D.topRows(4);
    delta.tail<2>() = -L.inverse() *
                      (o.head<2>() + J.topLeftCorner<2, 4>() * delta.head<4>());
    x += delta;
    knots.push_back({x, D});
    if (i != n && i != 0 && i * 15 / n == (i - 1) * 15 / n)
      continue;
    MatrixXd A = J * D;
    Output b = o + J * delta;
    MatrixXd Q(2, nvar);
    Q << A.row(2), D.row(4);
    V offset(b[2], x[4] - knee0);
    qp.bound(D.row(5), -.0002 - x[5], .012 - x[5]);
    if (!i) {
      qp.cost(Q, state.q[side].head<2>() - offset, 1);
      qp.cost(D.row(5), VectorXd::Constant(1, state.ds[side] - x[5]), 2000);
    }
    for (int j = 0; j < 2; j++) {
      qp.bound(Q.row(j),
               std::max(j ? -.942478 : -.959931, leg.q[j] - .35) - offset[j],
               std::min(j ? 1.29154 : .785398, leg.q[j] + .35) - offset[j]);
      qp.bound(F.row(j), leg.force[j] - 75, leg.force[j] + 75);
      qp.bound(A.row(3 + j), -9 - b[3 + j], 9 - b[3 + j]);
      if (i) {
        double h = (i - last) * dt;
        RowVectorXd speed = (Q.row(j) - lastQ.row(j)) / h;
        double w = (offset[j] - lastOffset[j]) / h;
        qp.bound(speed, -29.845 - w, 29.845 - w);
        double slope = 9. / 130 * 30 / M_PI;
        qp.bound(A.row(3 + j) + slope * speed,
                 -285 * 9. / 130 - b[3 + j] - slope * w,
                 285 * 9. / 130 - b[3 + j] - slope * w);
      }
    }
    last = i;
    lastQ = Q;
    lastOffset = offset;
  }
  VectorXd c = qp.solve();
  if (!c.allFinite())
    return {};
  for (int j = 0; j < 7; j++) {
    c[j + 7] = std::max(0., c[j + 7]);
    c[j] = std::clamp(c[j], -.4 * c[j + 7], .4 * c[j + 7]);
  }
  Result result;
  for (int i = 0; i <= n; i++) {
    Input x = knots[i].x + knots[i].D * c;
    x[5] = std::max(0., x[5]);
    // Correct the eliminated coordinates once before the nonlinear acceptance
    // check.
    Output o = geometry(x);
    Matrix2d jac;
    for (int j = 0; j < 2; j++) {
      Input step = Input::Unit(4 + j) * 1e-6;
      jac.col(j) = (geometry(x + step) - geometry(x - step)).head<2>() / 2e-6;
    }
    if (!jac.allFinite() || std::abs(jac.determinant()) < 1e-5)
      return {};
    x.tail<2>() -= jac.inverse() * o.head<2>();
    x[5] = std::max(0., x[5]);
    o = geometry(x);
    if (x[5] == 0 && o[1] > 0 && o[1] <= 3.4)
      o[1] = 0;
    if ((x.segment<2>(2) - ref[i].leg[side].force).cwiseAbs().maxCoeff() >
        75.01)
      return {};
    if (!o.allFinite() || std::abs(o[0]) > .003 || std::abs(o[1]) > 10 ||
        x[5] > .012)
      return {};
    result.residual = std::max(result.residual, std::abs(o[1]));
    Leg &l = ref[i].leg[side];
    if ((l.q - V(o[2], x[4] - knee0)).cwiseAbs().maxCoeff() > .35)
      return {};
    l.q = V(o[2], x[4] - knee0);
    l.force = x.segment<2>(2);
    l.tau = o.tail<2>();

    if (l.q.x() < -.959931 || l.q.x() > .785398 || l.q.y() < -.942478 ||
        l.q.y() > 1.29154)
      return {};
  }
  for (int i = 0; i < n; i++) {
    auto &l = ref[i].leg[side];
    l.dq = (ref[i + 1].leg[side].q - l.q) / dt;
    for (int j = 0; j < 2; j++) {
      double rpm = l.dq[j] * 30 / M_PI;
      if (std::abs(rpm) > 285 || std::abs(l.tau[j]) > 9 ||
          std::abs(l.tau[j] + rpm * 9 / 130) > 285 * 9. / 130)
        return {};
    }
  }
  ref.pop_back();
  result.rows = std::move(ref);
  return result;
}
