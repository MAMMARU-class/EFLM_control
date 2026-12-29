#include "motion_planner/plan.hpp"
#include <future>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
using Msg = std_msgs::msg::Float64MultiArray;
struct Swing {
  int start = -1, end = -1;
  V a, b, c, d, e;
  void reset(int t, int landing, Point foot, const Leg &initial,
             const Leg &target) {
    start = t;
    end = landing;
    a = foot.p - initial.foot;
    b = (foot.v - initial.vel) * ((end - start) * dt);
    V delta = -a;
    V finalRate = -target.vel * ((end - start) * dt);
    c = 10 * delta - 6 * b - 4 * finalRate;
    d = -15 * delta + 8 * b + 7 * finalRate;
    e = 6 * delta - 3 * b - 3 * finalRate;
  }
  void apply(int t, Leg &l) const {
    if (start < 0 || t < start || t > end)
      return;
    double duration = (end - start) * dt,
           u = std::min(1., (t - start) * dt / duration);
    l.foot += a + b * u + c * pow(u, 3) + d * pow(u, 4) + e * pow(u, 5);
    l.vel +=
        (b + 3 * c * u * u + 4 * d * pow(u, 3) + 5 * e * pow(u, 4)) / duration;
    l.acc += (6 * c * u + 12 * d * u * u + 20 * e * pow(u, 3)) /
             (duration * duration);
  }
};
struct Phase {
  bool down = false;
  int changed = 0, offset = 0, off = 0, landing = 0;
  double shift = 0;
  Swing swing;
};
class Planner : public rclcpp::Node {
  Reference ref;
  bool enabled;
  int period, delay, limit;
  Phase phase[2];
  int last = -1, epoch = 0, lastSolve = -100, jobEpoch = 0, apply = 0,
      validFrom = 0;
  double maxUs = 0;
  int accepted = 0, failed = 0, late = 0, consecutive = 0;
  Plan active;
  std::future<Result> job;
  rclcpp::Publisher<Msg>::SharedPtr pub;
  rclcpp::Subscription<Msg>::SharedPtr sub;
  Sample sample(int t, int i) {
    auto &s = phase[i];
    auto r = ref.at(t + s.offset);
    r.body.x() += s.shift;
    r.com.x() += s.shift;
    r.leg[i].foot.x() += s.shift;
    return r;
  }
  void event(int t, int i, bool contact, const Robot &robot) {
    auto &s = phase[i];
    if (contact == s.down) {
      s.changed = 0;
      return;
    }
    if (++s.changed < 2)
      return;
    s.changed = 0;
    s.down = contact;
    epoch++;
    active.clear();
    lastSolve = -100;
    int k = t + s.offset;
    if (contact) {
      s.swing.start = -1;
      if (t < s.off - 3)
        return;
      int on = s.landing;
      if (!on || std::abs(on - t) > 12) {
        on = ref.transition(k, i, true) - s.offset;
        if (on - t > 12)
          on = t;
      }
      s.offset = std::clamp(s.offset + on - t, -std::min(t, 12), 12);
      auto r = ref.at(t + s.offset);
      s.shift = robot.feet[i].p.x() - r.leg[i].foot.x();
      s.off = ref.transition(t + s.offset, i, false) - s.offset;
    } else {
      if (t < s.off - 6 || !s.off)
        return;
      int from = std::max(t, s.off);
      s.landing = ref.transition(from + s.offset, i, true) - s.offset;
      if (s.landing - t < 10)
        return;
      auto target = sample(s.landing, i).leg[i];
      s.swing.reset(t, s.landing, robot.feet[i], sample(t, i).leg[i], target);
    }
  }
  Leg planned(int t, int i) {
    auto leg = sample(t, i).leg[i];
    if (!enabled)
      return leg;
    if (!phase[i].down) {
      phase[i].swing.apply(t, leg);
    } else if (t >= phase[i].off)
      leg.force.setZero();
    else if (t >= validFrom && t - validFrom < int(active.size()))
      leg = active[t - validFrom].leg[i];
    else {
      leg.force.y() = std::max(0., leg.force.y());
      leg.force.x() =
          std::clamp(leg.force.x(), -.4 * leg.force.y(), .4 * leg.force.y());
    }
    return leg;
  }
  void update(int t, const std::vector<double> &x) {
    auto robot = measure(x);
    for (int i = 0; i < 2; i++)
      event(t, i, x[27 + 3 * i] != 0, robot);
    if (job.valid() && t >= apply &&
        job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      auto result = job.get();
      maxUs = std::max(maxUs, result.us);
      if (jobEpoch != epoch)
        late++;
      else if (t > apply) {
        late++;
        consecutive++;
      } else if (result.rows.empty()) {
        failed++;
        consecutive++;
      } else {
        active = std::move(result.rows);
        validFrom = apply;
        accepted++;
        consecutive = 0;
      }
    }
    if (t % 250 == 0)
      RCLCPP_INFO(get_logger(),
                  "sample %d accepted %d rejected %d expired %d com %.3f %.3f "
                  "vx %.3f peak_us %.0f",
                  t, accepted, failed, late, robot.com.p.x(), robot.com.p.y(),
                  robot.com.v.x(), maxUs);
    if (job.valid() || t - lastSolve < period ||
        phase[0].down == phase[1].down || consecutive >= limit)
      return;
    int i = phase[1].down;
    if (!x[27 + 3 * i] || x[30 - 3 * i])
      return;
    int end = phase[i].off;
    if (end - t < delay + 4)
      return;
    apply = t + delay;
    jobEpoch = epoch;
    lastSolve = t;
    V prev;
    for (int k = t; k < apply; k++) {
      prev = planned(k, i).force;
      V a = prev / robotMass - V(0, 9.81);
      robot.com.p += dt * robot.com.v + .5 * dt * dt * a;
      robot.com.v += dt * a;
    }
    Plan rows;
    for (int k = apply; k <= end; k++)
      rows.push_back(sample(k, i));
    int flight = std::min(ref.transition(end + phase[i].offset, 0, true),
                          ref.transition(end + phase[i].offset, 1, true)) -
                 end - phase[i].offset;
    job = std::async(std::launch::async, [rows = std::move(rows), i, robot,
                                          flight, prev]() mutable {
      auto start = std::chrono::steady_clock::now();
      auto result = optimize(std::move(rows), i, robot, flight, prev);
      result.us = std::chrono::duration<double, std::micro>(
                      std::chrono::steady_clock::now() - start)
                      .count();
      return result;
    });
  }
  void publish(int t) {
    Msg m;
    m.data.push_back(t);
    for (int k = t; k < t + 12; k++) {
      Leg legs[] = {planned(k, 0), planned(k, 1)};
      for (auto field : {&Leg::tau, &Leg::q, &Leg::dq, &Leg::foot, &Leg::vel,
                         &Leg::acc, &Leg::force})
        for (auto &leg : legs) {
          V y = leg.*field;

          m.data.push_back(y.x());
          m.data.push_back(y.y());
        }
      auto next = [&](int i) {
        int offset = phase[i].offset;
        return ref.transition(k + offset, i, true) - offset;
      };
      m.data.push_back(next(1) < next(0));
    }
    pub->publish(m);
  }

public:
  Planner()
      : Node("motion_planner"),
        ref(declare_parameter<std::string>("reference", "")),
        enabled(declare_parameter("mpc", false)) {
    period = std::max(
        1, int(std::round(
               500. / std::clamp(declare_parameter("mpc_hz", 50.), 1., 500.))));
    delay = std::clamp<long>(declare_parameter("delay_samples", 4), 1, 10);
    limit = std::max<long>(1, declare_parameter("failure_limit", 50));
    pub =
        create_publisher<Msg>("motion_plan", rclcpp::QoS(1).transient_local());
    sub = create_subscription<Msg>(
        "ground_truth/control_state", 1, [this](Msg::SharedPtr msg) {
          if (msg->data.size() != 34)
            return;
          int t = std::lround(msg->data[0] * 500);
          if (t <= last)
            return;
          last = t;
          if (enabled)
            update(t, msg->data);
          else if (t % 500 == 0) {
            auto r = measure(msg->data);
            RCLCPP_INFO(get_logger(), "sample %d CoM %.3f %.3f", t, r.com.p.x(),
                        r.com.p.y());
          }
          if (consecutive >= limit) {
            RCLCPP_ERROR(get_logger(), "MPC failure limit reached");
            rclcpp::shutdown();
            return;
          }
          publish(t);
        });
    publish(0);
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Planner>());
  rclcpp::shutdown();
}
