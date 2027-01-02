#include "motion_planner/plan.hpp"
#include <qpOASES.hpp>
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
// Last control fixed at zero.
MatrixXd forceMap(double u) {
  MatrixXd B = MatrixXd::Zero(2, nvar);
  B.block(0, 0, 1, 7) = B.block(1, 7, 1, 7) = spline(u).head<7>();
  return B;
}
using Map2 = Matrix<double, 2, 14>;
using Coeff = Matrix<double, 14, 1>;
struct BasisPoint {
  Map2 F, I, P;
};
struct Grid {
  std::vector<BasisPoint> points;
  MatrixXd fit;
};
std::vector<Grid> grids;
Grid buildGrid(int n) {
  Grid grid;
  MatrixXd samples(n + 1, 7);
  for (int i = 0; i <= n; i++) {
    double u = double(i) / n;
    BasisPoint b{forceMap(u), Map2::Zero(), Map2::Zero()};
    // Three-point Gauss integration on each knot span is exact through degree
    // five.
    for (int j = 0; j < 5 && .2 * j < u; j++) {
      double half = (std::min(u, .2 * (j + 1)) - .2 * j) / 2;
      for (int k = -1; k <= 1; k++) {
        double t = .2 * j + half * (1 + k * sqrt(.6));
        Map2 value = forceMap(t) * (half * (k ? 5. : 8.) / 9);
        b.I += value;
        b.P += (u - t) * value;
      }
    }
    samples.row(i) = b.F.row(0).head<7>();
    grid.points.push_back(b);
  }
  grid.fit = (samples.transpose() * samples + 1e-9 * MatrixXd::Identity(7, 7))
                 .ldlt()
                 .solve(samples.transpose());
  return grid;
}
void linearize(Sample &r, Leg &l) {
  Input x;
  x << l.foot - r.body, l.force, l.q[1] + knee0, std::max(0., l.ds);
  Output o = geometry(x);
  Matrix<double, 5, 6> J;
  for (int j = 0; j < 6; j++) {
    Input h = Input::Unit(j) * 1e-6;
    J.col(j) = (geometry(x + h) - geometry(x - h)) / 2e-6;
  }
  if (!l.contact || o[1] - 17430 * x[5] >= 0) {
    J.row(1) = Input::Unit(5).transpose();
    o[1] = x[5];
  }
  auto L = J.topRightCorner<2, 2>().fullPivLu();
  if (!J.allFinite() || !L.isInvertible())
    throw std::runtime_error("singular reference");
  Matrix<double, 6, 5> delta = Matrix<double, 6, 5>::Zero();
  delta.topLeftCorner<4, 4>().setIdentity();
  delta.topRightCorner<4, 1>() = -x.head<4>();
  delta.bottomRows(2) = -L.solve(J.topLeftCorner<2, 4>() * delta.topRows<4>());
  delta.bottomRightCorner<2, 1>() -= L.solve(o.head<2>());
  l.affine.row(0) = J.row(2) * delta;
  l.affine.middleRows(1, 2) = delta.bottomRows(2);
  l.affine.bottomRows(2) = J.bottomRows(2) * delta;
  l.affine.col(4) += Output(o[2], l.q[1], x[5], o[3], o[4]);
}
using Row = Matrix<double, 1, 14>;
struct Problem {
  Matrix<double, 14, 14> H = Matrix<double, 14, 14>::Identity() * 1e-10;
  Coeff g = Coeff::Zero();
  Matrix<double, Dynamic, 14, RowMajor> A;
  VectorXd lo, hi;
  int count = 0, eq = 0;
  explicit Problem(int n) : A(32 + 12 * n, 14), lo(A.rows()), hi(A.rows()) {}
  void scalarCost(const Row &a, double target, double weight) {
    H.noalias() += weight * a.transpose() * a;
    g.noalias() -= weight * target * a.transpose();
  }
  void cost(const Map2 &a, V b, double w) {
    H.noalias() += w * a.transpose() * a;
    g.noalias() -= w * a.transpose() * b;
  }
  void bound(Row a, double l, double u) {
    A.row(count) = a;
    lo[count] = l;
    hi[count++] = u;
  }
  void equal(Map2 a, V b) {
    for (int j = 0; j < 2; j++)
      bound(a.row(j), b[j], b[j]);
    eq = count;
  }
  bool solve(Coeff &x, Result &r, int iterations, bool warm) {
    using namespace qpOASES;
    auto begin = Clock::now();
    QProblem solver(14, count);
    // Reject impossible constant rows before factorisation.
    for (int i = 0; i < count; i++)
      if (lo[i] > hi[i] ||
          (A.row(i).squaredNorm() < 1e-24 && (lo[i] > 1e-9 || hi[i] < -1e-9))) {
        r.status = "infeasible_bounds";
        r.solve = micros(begin);
        return false;
      }
    Options opts;
    opts.setToDefault();
    opts.printLevel = PL_NONE;
    opts.enableEqualities = BT_TRUE;
    opts.enableRegularisation = BT_FALSE;
    solver.setOptions(opts);
    Constraints initial(count);
    initial.setupAllInactive();
    auto code =
        solver.init(H.data(), g.data(), A.data(), nullptr, nullptr, lo.data(),
                    hi.data(), iterations, nullptr, warm ? x.data() : nullptr,
                    nullptr, nullptr, &initial);
    r.solve = micros(begin);
    if (code != SUCCESSFUL_RETURN ||
        solver.getPrimalSolution(x.data()) != SUCCESSFUL_RETURN) {
      r.status = solver.isInfeasible() ? "infeasible"
                 : code == RET_MAX_NWSR_REACHED
                     ? "iterations"
                     : "solver_" + std::to_string(code);
      return false;
    }
    VectorXd y = A.topRows(count) * x;
    r.eq = eq ? (y.head(eq) - lo.head(eq)).lpNorm<Infinity>() : 0;
    r.violation =
        std::max({0., (y - hi.head(count)).tail(count - eq).maxCoeff(),
                  (lo.head(count) - y).tail(count - eq).maxCoeff()});
    if (!x.allFinite() || !y.allFinite() || r.eq > 1e-5 || r.violation > 1e-5) {
      r.status = "residual";
      return false;
    }
    return true;
  }
};
} // namespace
void prepare(Reference &r) {
  int longest = 0;
  for (auto plan : {&r.start, &r.steady}) {
    int run[2] = {};
    for (auto &s : *plan)
      for (int i = 0; i < 2; i++) {
        auto &l = s.leg[i];
        linearize(s, l);
        run[i] = l.contact ? run[i] + 1 : 0;
        longest = std::max(longest, run[i]);
      }
  }
  grids.resize(2 * longest + 1);
  for (int n = 4; n < int(grids.size()); n++)
    grids[n] = buildGrid(n);
}
Result optimize(Plan ref, int side, Robot state, int flight, Point touchdown,
                const Plan &previous, Settings settings) {
  auto begin = Clock::now();
  Result result;
  int n = int(ref.size()) - 1;
  if (n < 4 || n >= int(grids.size()))
    return result;
  const Grid &grid = grids[n];
  double T = n * dt;
  Problem qp(n + 1);
  const auto &last = grid.points.back();
  if (settings.periodic) {
    double ix = 0;
    for (int k = 0; k < n; k++)
      ix += .5 * dt *
            (ref[k].leg[side].force.x() + ref[k + 1].leg[side].force.x());
    const double air = flight * dt, duration = T + air;
    // Integral of (duration-t) Fz combines stance displacement and flight
    // drift.
    Row iz = T * last.I.row(1) / mass;
    qp.scalarCost(T * last.I.row(0), ix, settings.ix);
    // Correct the stance-relative speed deficit in addition to the nominal
    // remaining impulse. A soft cost allows saturation and short horizons.
    const double vref = ref.front().v.x() - ref.front().leg[side].vel.x();
    qp.scalarCost(T / mass * last.I.row(0),
                  ix / mass + vref - state.com.v.x(), settings.recovery);
    qp.scalarCost(iz, touchdown.v.y() - state.com.v.y() + 9.81 * duration,
                  settings.vz);
    qp.scalarCost(T * T / mass * last.P.row(1) + air * iz,
                  touchdown.p.y() - state.com.p.y() -
                      duration * state.com.v.y() + 4.905 * duration * duration,
                  settings.height);
  } else {
    V impulse =
        mass * (touchdown.v - state.com.v + V(0, 9.81 * (T + flight * dt)));
    // Every feasible force spline also satisfies the integrated friction cone.
    if (impulse.y() < 0 || std::abs(impulse.x()) > .4 * impulse.y() + 1e-8) {
      result.status = "impulse_infeasible";
      result.build = micros(begin);
      return result;
    }
    qp.equal(T * grid.points.back().I, impulse);
  }
  Coeff c = Coeff::Zero();
  if (!previous.empty()) {
    qp.equal(grid.points.front().F, previous.front().leg[side].force);
    MatrixXd old = MatrixXd::Zero(n + 1, 2);
    for (int i = 0; i < n; i++)
      old.row(i) = previous[i].leg[side].force.transpose();
    for (int j = 0; j < 2; j++)
      c.segment<7>(7 * j) = grid.fit * old.col(j);
  }
  for (int i = 0; i < 7; i++) {
    qp.bound(Row::Unit(7 + i), 0, 1e10);
    for (double sign : {-1., 1.})
      qp.bound(sign * Row::Unit(i) - .4 * Row::Unit(i + 7), -1e10, 0);
  }
  using Affine = Matrix<double, 5, 15>;
  std::vector<Affine> maps(n + 1);
  for (int i = 0; i <= n; i++) {
    auto &r = ref[i];
    auto &l = r.leg[side];
    auto &b = grid.points[i];
    double t = i * dt, w = (i == 0 || i == n ? .5 : 1.) / n;
    V p = state.com.p + t * state.com.v - V(0, 4.905 * t * t);
    Map2 P = T * T / mass * b.P;
    if (settings.periodic) {
      qp.scalarCost(T / mass * b.I.row(0),
                    r.v.x() - l.vel.x() - state.com.v.x(), w * settings.vx);
      qp.scalarCost(P.row(0),
                    (r.com.x() - l.foot.x()) - (p.x() - state.feet[side].p.x()),
                    w * settings.weight);
      qp.scalarCost(P.row(1), r.com.y() - p.y(), w * settings.wz);
      qp.scalarCost(b.F.row(0), l.force.x(), w * settings.fx);
      qp.scalarCost(b.F.row(1), l.force.y(), w * settings.fz);
    } else {
      qp.cost(P, r.com - p, w * settings.weight);
      qp.cost(b.F, l.force, w);
    }
    auto &m = maps[i];
    m.leftCols<14>().noalias() =
        l.affine.middleCols<2>(2) * b.F - l.affine.leftCols<2>() * P;
    m.col(14) = l.affine.col(4) + l.affine.leftCols<2>() *
                                      (state.feet[side].p - r.body + r.com - p);
    auto bounded = [&](Matrix<double, 1, 15> row, double low, double high) {
      qp.bound(row.head<14>(), low - row[14], high - row[14]);
    };
    bounded(m.row(2), 0, .012);
    for (int j = 0; j < 2; j++) {
      double low = j ? -.942478 : -.959931, high = j ? 1.29154 : .785398;
      if (settings.angle > 0) {
        low = std::max(low, l.q[j] - settings.angle);
        high = std::min(high, l.q[j] + settings.angle);
      }
      bounded(m.row(j), low, high);
      if (settings.force > 0)
        qp.bound(b.F.row(j), l.force[j] - settings.force,
                 l.force[j] + settings.force);
      bounded(m.row(3 + j), -9, 9);
      if (i) {
        auto speed = ((m.row(j) - maps[i - 1].row(j)) / dt).eval();
        bounded(speed, -285 * M_PI / 30, 285 * M_PI / 30);
        bounded(maps[i - 1].row(3 + j) + (9. / 130 * 30 / M_PI) * speed,
                -285 * 9. / 130, 285 * 9. / 130);
      }
    }
  }
  result.build = micros(begin);
  if (!qp.solve(c, result, settings.iterations, !previous.empty()))
    return result;
  begin = Clock::now();
  for (int i = 0; i <= n; i++) {
    auto &l = ref[i].leg[side];
    Output y = maps[i].leftCols<14>() * c + maps[i].col(14);
    if (!y.allFinite())
      return result;
    l.q = y.head<2>();
    l.ds = y[2];
    l.tau = y.tail<2>();
    l.force = grid.points[i].F * c;
    ref[i].body -= ref[i].com;
    ref[i].com = state.com.p + i * dt * state.com.v -
                 V(0, 4.905 * i * i * dt * dt) +
                 T * T / mass * grid.points[i].P * c;
    ref[i].body += ref[i].com;
    if (i)
      ref[i - 1].leg[side].dq = (l.q - ref[i - 1].leg[side].q) / dt;
  }
  result.restore = micros(begin);
  result.status = "solved";
  ref.pop_back();
  result.rows = std::move(ref);
  return result;
}
V diagnostic(const Plan &rows, int i, V foot) {
  V residual = V::Zero();
  for (auto &r : rows) {
    auto &l = r.leg[i];
    Input x;
    x << foot - r.body, l.force, l.q[1] + knee0, l.ds;
    auto o = geometry(x);
    if (!o.allFinite())
      return V::Constant(INFINITY);
    residual = residual.cwiseMax(o.head<2>().cwiseAbs());
  }
  return residual;
}
