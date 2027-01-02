#include "model.hpp"
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
using Msg = std_msgs::msg::Float64MultiArray;
using X = Eigen::Matrix<double, 7, 1>;
using M = Eigen::Matrix<double, 7, 7>;
struct Estimator : rclcpp::Node {
  rclcpp::Publisher<Msg>::SharedPtr pub, diag;
  rclcpp::Subscription<Msg>::SharedPtr sub, plans;
  Msg output;
  std::optional<Model> old;
  X x = X::Zero();
  M P = M::Identity();
  double prior[2] = {1, 1};
  bool down[2] = {true, true};
  long last = 0;
  void observe(X h, double y, double variance) {
    X p = P * h;
    double s = h.dot(p) + variance;
    x += p * ((y - h.dot(x)) / s);
    P -= p * p.transpose() / s;
  }
  void update(const Msg &in) {
    if (in.data.size() != 21 || in.layout.dim.empty())
      return;
    long seq = std::stol(in.layout.dim[0].label);
    if (seq <= last) {
      if (seq == last)
        pub->publish(output);
      return;
    }
    auto start = std::chrono::steady_clock::now();
    last = seq;
    output.layout = in.layout;
    output.layout.dim[0].size = output.layout.dim[0].stride = 34;
    auto &a = in.data;
    auto &z = output.data;
    z.assign(34, 0);
    z[0] = a[0];
    z[3] = a[1];
    z[16] = a[2];
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 3; j++) {
        z[4 + 5 * i + j] = a[5 + 8 * i + j];
        z[17 + 5 * i + j] = a[8 + 8 * i + j];
      }
    Model body(z);
    double floor = .0125;
    if (!old) {
      x[0] = body.com.y() + floor -
             std::min(body.foot[0].p.y(), body.foot[1].p.y());
      x[1] = body.vel.y();
      P.diagonal() << 1e-6, .001, 100, 100, 1, 1, .0004;
    } else {
      V f = V(a[3], a[4]) - (body.sensorV - old->sensorV) / dt;
      double total = m * (f.y() + (body.vel.y() - old->vel.y()) / dt);
      for (int i = 0; i < 2; i++) {
        P(2 + i, 2 + i) += 900;
        observe(X::Unit(2 + i),
                body.force(*old, i, f, V(a[11 + 8 * i], a[12 + 8 * i])), 100);
      }
      observe(X::Unit(2) + X::Unit(3) + m * X::Unit(6), total, .25);
      // Project onto nonnegative forces preserving their measured sum.
      double sum = std::max(0., x[2] + x[3]);
      x[2] = std::clamp(x[2], 0., sum);
      x[3] = sum - x[2];
      M A = M::Identity();
      A(0, 1) = dt;
      for (int i : {2, 3}) {
        A(1, i) = dt / m;
        A(0, i) = .5 * dt * dt / m;
      }
      x = A * x;
      x[0] -= .5 * g * dt * dt;
      x[1] -= g * dt;
      P = A * P * A.transpose();
      P(0, 0) += 1e-8;
      P(1, 1) += .00001;
      P(6, 6) += 1e-9;
    }
    auto phi = [](double t) { return .5 * std::erfc(-t / std::sqrt(2.)); };
    for (int i = 0; i < 2; i++) {
      int k = 4 + i;
      P.row(k).setZero();
      P.col(k).setZero();
      P(k, k) = 1;
      x[k] = prior[i];
      auto &foot = body.foot[i];
      double h = foot.p.y() - body.com.y() - floor;
      double high = std::max(0., foot.p.y() - body.foot[1 - i].p.y());
      double gap = std::max(0., x[0] + h);
      // One-way force likelihood. Geometry gates the kinematic update.
      observe(X::Unit(k), phi((x[2 + i] - 5) / 3), .18);
      observe(X::Unit(k), phi((body.ds[i] - .00045) / .00024), .65);
      x[k] *= exp(-.5 * (high * high / .000225 + gap * gap / .0001));
      down[i] = !old ? std::abs(x[0] + h) < .001 : x[k] > (down[i] ? .42 : .48);
      if (down[i] && gap < .02) {
        double w = std::max(.1, x[k]);
        observe(X::Unit(0), -h, 1e-6 / (w * w));
      }
      z[27 + 3 * i] = down[i];
      z[29 + 3 * i] = x[2 + i];
    }
    z[2] = x[0] - body.com.y();
    z[15] = x[1] - body.vel.y();
    old = std::move(body);
    pub->publish(output);
    Msg info;
    info.data = {a[0],
                 x[0],
                 x[1],
                 x[2],
                 x[3],
                 x[4],
                 x[5],
                 x[6],
                 std::chrono::duration<double, std::micro>(
                     std::chrono::steady_clock::now() - start)
                     .count()};
    diag->publish(info);
  }
  Estimator() : Node("state_estimator") {
    pub = create_publisher<Msg>("control_state", 1);
    diag = create_publisher<Msg>("estimator/diagnostics", 1);
    plans =
        create_subscription<Msg>("motion_plan", 1, [this](Msg::SharedPtr p) {
          if (p->data.size() >= 59)
            for (int i = 0; i < 2; i++)
              prior[i] = p->data[55 + 2 * i] > 2 ? .85 : .15;
        });
    sub = create_subscription<Msg>("estimator/sensors", 1,
                                   [this](Msg::SharedPtr p) { update(*p); });
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Estimator>());
  rclcpp::shutdown();
}
