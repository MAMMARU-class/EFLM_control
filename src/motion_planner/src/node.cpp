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
  Settings settings;
  int phaseWindow;
  Reference ref;
  std::vector<Result> history;
  std::map<std::string, int> reasons;
  V anchor;
  V tdError = V::Zero();
  int tdCount = 0;
  struct Landing {
    int sample;
    double z, vz, vx;
  };
  std::vector<Landing> landings;
  void report() {
    for (const auto &td : landings)
      RCLCPP_INFO(get_logger(), "TD error %d z %.6f vz %.6f vx %.6f", td.sample,
                  td.z, td.vz, td.vx);
    if (tdCount)
      RCLCPP_INFO(get_logger(), "steady scheduled TD %d RMS z/vz %.6f %.6f",
                  tdCount, sqrt(tdError.x() / tdCount),
                  sqrt(tdError.y() / tdCount));
    if (samples) {
      V rms = (squaredError / samples).cwiseSqrt(),
        forceRms = (forceError / samples).cwiseSqrt();
      RCLCPP_INFO(get_logger(),
                  "samples %ld CoM RMS x/z %.5f %.5f m GRF RMS %.3f %.3f N "
                  "phase mismatch %.3f",
                  samples, rms.x(), rms.y(), forceRms.x(), forceRms.y(),
                  double(mismatch) / samples);
    }
    for (size_t j = 0; j < diagnostics.size(); j++) {
      auto error =
          diagnostic(diagnostics[j].first, sides[j], diagnostics[j].second);
      closure = std::max(closure, error.x());
      spring = std::max(spring, error.y());
    }
    RCLCPP_INFO(get_logger(), "nonlinear peak m %.6g N %.6g", closure, spring);
    if (history.empty())
      return;
    auto summary = [&](const char *name, double Result::*field) {
      std::vector<double> values;
      double sum = 0;
      for (auto &r : history) {
        if ((field == &Result::eq || field == &Result::violation) &&
            r.status != "solved" && r.status != "residual")
          continue;
        if ((field == &Result::restore || field == &Result::solve) &&
            r.*field == 0)
          continue;
        values.push_back(r.*field);
        sum += r.*field;
      }
      if (values.empty())
        return;
      std::sort(values.begin(), values.end());
      RCLCPP_INFO(get_logger(), "%s mean/p95/p99/max %.6g %.6g %.6g %.6g", name,
                  sum / values.size(),
                  values[std::ceil(.95 * values.size()) - 1],
                  values[std::ceil(.99 * values.size()) - 1], values.back());
    };
    summary("prediction_us", &Result::prediction);
    summary("build_us", &Result::build);
    summary("solver_us", &Result::solve);
    summary("restore_us", &Result::restore);
    summary("total_us", &Result::us);
    summary("equality", &Result::eq);
    summary("violation", &Result::violation);
    for (auto &[name, count] : reasons)
      RCLCPP_INFO(get_logger(), "%s %d", name.c_str(), count);
  }
  bool enabled;
  int period, delay, limit;
  Phase phase[2];
  int last = -1, epoch = 0, lastSolve = -100, jobEpoch = 0, apply = 0,
      validFrom = 0;
  double maxUs = 0;
  V squaredError = V::Zero(), forceError = V::Zero();
  long samples = 0, mismatch = 0;
  double closure = 0, spring = 0;
  std::vector<std::pair<Plan, V>> diagnostics;
  std::vector<int> sides;
  int accepted = 0, failed = 0, late = 0, consecutive = 0;
  Plan active;
  std::future<Result> job;
  rclcpp::Publisher<Msg>::SharedPtr pub;
  rclcpp::Subscription<Msg>::SharedPtr sub, evaluation;
  int evaluated = -1;
  Sample sample(int t, int i) {
    auto &s = phase[i];
    auto r = ref.at(t + s.offset);
    r.body.x() += s.shift;
    r.com.x() += s.shift;
    r.leg[i].foot.x() += s.shift;
    return r;
  }
  // Horizontal swing coordinates follow the translating base, not its pitch.
  Leg relative(int t, int i, Leg leg) {
    int k = t + phase[i].offset;
    auto r = sample(t, i);
    leg.foot.x() -= r.body.x();
    leg.vel.x() -= r.bodyVelocity.x();
    int first = std::max(0, k - 1);
    leg.acc.x() -=
        (ref.at(k + 1).bodyVelocity.x() - ref.at(first).bodyVelocity.x()) /
        ((k + 1 - first) * dt);
    return leg;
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
      // Lock to the nearest scheduled rising edge, including late touchdown.
      int on = ref.transition(k, i, true);
      if (on == k) {
        while (on > 0 && ref.at(on - 1).leg[i].contact)
          --on;
      } else if (on - k > 20) {
        int back = k;
        while (back > 0 && k - back < 60 && !ref.at(back).leg[i].contact)
          --back;
        if (!ref.at(back).leg[i].contact)
          return;
        on = back;
        while (on > 0 && ref.at(on - 1).leg[i].contact)
          --on;
      }
      if (std::abs(on - k) > 60)
        return;
      // Limit accumulated contact timing drift against the reference clock.
      s.offset = std::clamp(on - t, -phaseWindow, phaseWindow);
      auto r = ref.at(t + s.offset);
      s.shift = robot.feet[i].p.x() - r.leg[i].foot.x();
      s.off = ref.transition(on, i, false) - s.offset;
    } else {
      if (!s.off || t < s.off - 20)
        return;
      int from = std::max(t, s.off);
      s.landing = ref.transition(from + s.offset, i, true) - s.offset;
      if (s.landing - t < 10)
        return;
      auto target = sample(s.landing, i).leg[i];
      s.swing.reset(t, s.landing, robot.feet[i],
                    relative(t, i, sample(t, i).leg[i]), target);
    }
  }
  Leg planned(int t, int i) {
    auto leg = sample(t, i).leg[i];
    if (!enabled)
      return relative(t, i, leg);
    if (!phase[i].down) {
      leg = relative(t, i, leg);
      phase[i].swing.apply(t, leg);
      return leg;
    } else if (t >= phase[i].off)
      leg.force.setZero();
    else if (t >= validFrom && t - validFrom < int(active.size()))
      leg = active[t - validFrom].leg[i];
    else {
      leg.force.y() = std::max(0., leg.force.y());
      leg.force.x() =
          std::clamp(leg.force.x(), -.4 * leg.force.y(), .4 * leg.force.y());
    }
    return relative(t, i, leg);
  }
  void update(int t, const std::vector<double> &x) {
    auto robot = measure(x);
    for (auto &foot : robot.feet) {
      foot.p.x() -= x[1];
      foot.v.x() -= x[14];
    }
    robot.com.p.x() -= x[1];
    robot.com.v.x() -= x[14];
    for (int i = 0; i < 2; i++)
      event(t, i, x[27 + 3 * i] != 0, robot);
    if (job.valid() && t >= apply &&
        job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      auto result = job.get();
      maxUs = std::max(maxUs, result.us);
      std::string status = result.status;
      if (jobEpoch != epoch || !x[27 + 3 * int(phase[1].down)] ||
          x[30 - 3 * int(phase[1].down)]) {
        late++;
        status = "phase_change";
      } else if (t > apply || result.us > delay * 2000.) {
        status = "deadline";
        late++;
        consecutive++;
      } else if (result.rows.empty()) {
        failed++;
        consecutive++;
      } else {
        active = std::move(result.rows);
        if (diagnostics.size() < 512) {
          diagnostics.emplace_back(active, anchor);
          sides.push_back(phase[1].down);
        }
        validFrom = apply;
        accepted++;
        consecutive = 0;
      }
      reasons[status]++;
      result.rows.clear();
      if (history.size() < 10000)
        history.push_back(result);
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
    auto start = Clock::now();
    robot.com.p.x() -= robot.feet[i].p.x();
    robot.com.v.x() -= robot.feet[i].v.x();
    robot.feet[i].p.x() = 0;
    anchor = robot.feet[i].p;
    V prev;
    for (int k = t; k < apply; k++) {
      prev = planned(k, i).force;
      V a = prev / robotMass - V(0, 9.81);
      robot.com.p += dt * robot.com.v + .5 * dt * dt * a;
      robot.com.v += dt * a;
    }
    double prediction = micros(start);
    Plan prior;
    if (!active.empty() && apply >= validFrom &&
        end == validFrom + int(active.size()))
      prior.assign(active.begin() + apply - validFrom, active.end());
    Plan rows;
    rows.reserve(end - apply + 1);
    for (int k = apply; k <= end; k++) {
      auto row = sample(k, i);
      const double origin = row.leg[i].foot.x();
      row.body.x() -= origin;
      row.com.x() -= origin;
      row.leg[i].foot.x() = 0;
      rows.push_back(row);
    }
    int flight = std::min(ref.transition(end + phase[i].offset, 0, true),
                          ref.transition(end + phase[i].offset, 1, true)) -
                 end - phase[i].offset;
    auto td = sample(end + flight, i);
    Point touchdown{td.com, td.v};
    touchdown.v.x() -= td.leg[1 - i].vel.x();
    job = std::async(std::launch::async, [rows = std::move(rows),
                                          prior = std::move(prior), i, robot,
                                          flight, touchdown, start, prediction,
                                          config = settings]() mutable {
      auto result =
          optimize(std::move(rows), i, robot, flight, touchdown, prior, config);
      result.prediction = prediction;
      result.us = micros(start);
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
  ~Planner() { report(); }
  Planner()
      : Node("motion_planner"),
        ref(declare_parameter<std::string>("reference", "")), enabled(false) {
    auto mode = declare_parameter<std::string>("mpc_mode", "off");
    if (mode != "off" && mode != "tracking" && mode != "periodic")
      throw std::invalid_argument("invalid mpc_mode");
    enabled = mode != "off";
    settings.periodic = mode == "periodic";
    RCLCPP_INFO(get_logger(), "MPC mode %s", mode.c_str());
    if (enabled)
      prepare(ref);
    phaseWindow = std::max<long>(0, declare_parameter("phase_window", 0));
    settings.angle = declare_parameter("trust_angle", .35);
    settings.force = declare_parameter("trust_force", 75.);
    auto weight = [this](const char *name, double value) {
      double w = declare_parameter(name, value);
      if (!std::isfinite(w) || w < 0)
        throw std::invalid_argument(name);
      return w;
    };
    settings.weight = weight("position_weight", settings.periodic ? 2e7 : 3e5);
    settings.wz = weight("height_weight", 3e5);
    settings.fx = weight("fx_weight", 1.);
    settings.fz = weight("fz_weight", 1.);
    settings.vx = weight("velocity_weight", 40000.);
    settings.recovery = weight("recovery_weight", 40000.);
    settings.ix = weight("impulse_weight", 100.);
    settings.vz = weight("td_vz_weight", 20000.);
    settings.height = weight("td_z_weight", 2e6);
    settings.iterations = declare_parameter("iterations", 100);
    period = std::max(
        1, int(std::round(
               500. / std::clamp(declare_parameter("mpc_hz", 50.), 1., 500.))));
    delay = std::clamp<long>(declare_parameter("delay_samples", 4), 1, 10);
    limit = std::max<long>(1, declare_parameter("failure_limit", 50));
    pub =
        create_publisher<Msg>("motion_plan", rclcpp::QoS(1).transient_local());
    // Evaluation only. Never pass simulation measurements into update().
    if (declare_parameter("simulation_metrics", false))
      evaluation = create_subscription<Msg>(
          "ground_truth/control_state", 1, [this](Msg::SharedPtr msg) {
            if (msg->data.size() != 34)
              return;
            int t = std::lround(msg->data[0] * 500);
            if (t <= evaluated)
              return;
            evaluated = t;
            auto actual = measure(msg->data);
            auto target = ref.at(t);
            if (t >= int(ref.start.size()) && t > 0) {
              auto prev = ref.at(t - 1);
              for (int i = 0; i < 2; i++)
                if (target.leg[i].contact && !prev.leg[i].contact) {
                  tdError += V(actual.com.p.y() - target.com.y(),
                               actual.com.v.y() - target.v.y())
                                 .cwiseAbs2();
                  if (landings.size() < 512)
                    landings.push_back({t, actual.com.p.y() - target.com.y(),
                                        actual.com.v.y() - target.v.y(),
                                        actual.com.v.x() - target.v.x()});
                  tdCount++;
                }
            }
            squaredError += (actual.com.p - target.com).cwiseAbs2();
            V force = V::Zero(), grf = V::Zero();
            bool mismatchNow = false;
            for (int i = 0; i < 2; i++) {
              force += planned(t, i).force;
              grf += V(msg->data[28 + 3 * i], msg->data[29 + 3 * i]);
              mismatchNow |=
                  bool(msg->data[27 + 3 * i]) != target.leg[i].contact;
            }
            forceError += (force - grf).cwiseAbs2();
            mismatch += mismatchNow;
            samples++;
            if (t < 250 && t % 10 == 0)
              RCLCPP_DEBUG(
                  get_logger(),
                  "step %d height %.3f desired %.3f Fz %.2f measured %.2f", t,
                  actual.com.p.y(), target.com.y(), force.y(), grf.y());
          });
    sub = create_subscription<Msg>(
        "control_state", 1, [this](Msg::SharedPtr msg) {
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
