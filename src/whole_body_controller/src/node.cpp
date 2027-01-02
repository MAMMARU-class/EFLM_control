#include "whole_body_controller/tracking_modes.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
using Msg = std_msgs::msg::Float64MultiArray;
class Controller : public rclcpp::Node {
  std::string mode;
  double posture_weight;
  rclcpp::Publisher<Msg>::SharedPtr pub;
  rclcpp::Subscription<Msg>::SharedPtr plans, states;
  Msg::SharedPtr plan, state;
  Msg output;
  WarmStart warm_start;
  long last = 0;
  long failures = 0;
  double total_us = 0, peak_us = 0;
  void stats() {
    if (mode == "qp" && last > 0)
      RCLCPP_INFO(get_logger(),
                  "QP samples %ld mean %.2f us peak %.2f us fallbacks %ld",
                  last, total_us / last, peak_us, failures);
  }
  void update() {
    if (!state || !plan || state->data.size() != 34 ||
        state->layout.dim.empty())
      return;
    auto &x = state->data;
    long seq = std::stol(state->layout.dim.front().label);
    if (seq <= last) {
      if (seq == last)
        pub->publish(output);
      return;
    }
    auto &p = plan->data;
    if (p.empty())
      return;
    long offset = 1 + 29 * (seq - 1 - long(p[0]));
    if (offset < 1 || offset + 29 > long(p.size()))
      return;
    Reference ref;
    ref.posture_weight = posture_weight;
    for (auto field : {&ref.tau, &ref.q, &ref.v, &ref.foot, &ref.vel, &ref.acc,
                       &ref.force}) {
      *field = Eigen::Map<const Torque>(p.data() + offset);
      offset += 4;
    }
    ref.next = int(p[offset]);
    State q, v;
    for (int i = 0; i < 9; i++) {
      int k = i + (i >= 6 ? 2 : 0);
      q[i] = x[1 + k];
      v[i] = x[14 + k];
    }
    bool contact[] = {x[27] != 0, x[30] != 0};
    Torque tau = ref.tau;
    if (mode == "position_pd")
      tau = position_pd(ref, q, v);
    if (mode == "qp") {
      const auto begin = std::chrono::steady_clock::now();
      bool ok;
      tau = qp(q, v, contact, ref, warm_start, ok);
      const double elapsed = std::chrono::duration<double, std::micro>(
                                 std::chrono::steady_clock::now() - begin)
                                 .count();
      total_us += elapsed;
      peak_us = std::max(peak_us, elapsed);
      failures += !ok;
      if (!ok)
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "QP failed: bounded reference fallback");
    }
    output.layout.dim.front().label = std::to_string(seq);
    output.data.assign(tau.data(), tau.data() + 4);
    last = seq;
    if (last % 500 == 0)
      stats();
    pub->publish(output);
  }

public:
  ~Controller() { stats(); }
  Controller() : Node("whole_body_controller") {
    posture_weight = declare_parameter("posture_weight", 0.0);
    mode = declare_parameter<std::string>("mode", "direct");
    if (mode != "direct" && mode != "position_pd" && mode != "qp")
      throw std::invalid_argument("unknown mode");
    output.layout.dim.resize(1);
    output.layout.dim.front().size = output.layout.dim.front().stride = 4;
    pub = create_publisher<Msg>("motor_commands", 1);
    plans = create_subscription<Msg>(
        "motion_plan", rclcpp::QoS(1).transient_local(),
        [this](Msg::SharedPtr m) {
          plan = m;
          if (state && !state->layout.dim.empty() &&
              std::stol(state->layout.dim.front().label) > last)
            update();
        });
    states = create_subscription<Msg>("control_state", 1,
                                      [this](Msg::SharedPtr m) {
                                        state = m;
                                        update();
                                      });
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Controller>());
  rclcpp::shutdown();
}
