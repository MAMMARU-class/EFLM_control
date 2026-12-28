#pragma once
#include "actor.hpp"
#include <complex>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

class Cpg {
  using Msg = std_msgs::msg::Float64MultiArray;
  using Vec = std::vector<double>;
  using Pub = rclcpp::Publisher<Msg>::SharedPtr;
  Actor actor;
  struct State {
    double r[2] = {1, 1}, dr[2] = {}, phase[2] = {0, M_PI},
           freq[2] = {2.25, 2.25}, mu[2] = {};
    double sum[4] = {}, residual[4] = {};
    int tick = 0;
  } state;
  struct Point {
    double radius, beta, knee;
  };
  std::vector<Point> table;
  double target;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity;
  Pub observation, action, info, angles, feet, pd, residual, commands;
  static void send(const Pub &pub, const Vec &data) {
    if (!pub->get_subscription_count())
      return;
    Msg msg;
    msg.data = data;
    pub->publish(msg);
  }

public:
  Cpg(rclcpp::Node &node) : target(node.declare_parameter("target", 0.5)) {
    velocity = node.create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 1, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
          target = msg->linear.x;
        });
    auto debug = [&](std::string topic) {
      return node.create_publisher<Msg>("cpg_rl/" + topic, 10);
    };
    observation = debug("observation");
    action = debug("action");
    info = debug("cpg_info");
    angles = debug("desired_joint_positions");
    feet = debug("desired_foot_positions");
    pd = debug("pd_torques");
    residual = debug("residual_torques");
    commands = node.create_publisher<Msg>("motor_commands", 1);
    // MJCF knee zero is 70 degrees. Nominal AD = 137.763 - 2.763 mm.
    for (int i = 0; i < 2048; i++) {
      double k = (144. - 128. * i / 2047) * M_PI / 180;
      auto c = .13 + std::polar(.14, k), v = c - .107;
      double a = std::arg(v) - acos((std::norm(v) + .03 * .03 - .135 * .135) /
                                    (.06 * abs(v)));
      auto end = c + std::polar(.08, a);
      if (!std::isfinite(abs(end)) ||
          (!table.empty() && abs(end) <= table.back().radius))
        throw std::runtime_error("Invalid IK branch");
      table.push_back({abs(end), arg(end), k});
    }
  }
  Vec update(const sensor_msgs::msg::JointState &motors, double height,
             double pitch, double gyro, const std::vector<uint8_t> &touch) {
    auto &s = state;
    Vec torque(4), q(4), request(4), foot(4);
    auto stop = [&]() {
      s = State{};
      send(commands, Vec(4));
      return Vec(4);
    };
    if (!std::isfinite(target) || target < .5 ||
        !std::isfinite(height + pitch + gyro))
      return stop();
    for (int i = 0; i < 4; i++)
      if (!std::isfinite(motors.position[i] + motors.velocity[i]))
        return stop();
    if (!s.tick) {
      Vec x(32);
      x[0] = target;
      x[1] = gyro;
      x[2] = pitch;
      x[3] = height;
      for (int i = 0; i < 4; i++) {
        x[4 + i] = motors.position[i];
        x[8 + i] = motors.velocity[i] / 20;
        x[24 + i] = s.sum[i] / 45;
        x[28 + i] = s.residual[i] / 3;
        s.sum[i] = 0;
      }
      for (int i = 0; i < 2; i++) {
        x[12 + i] = touch[i];
        x[14 + i] = s.r[i];
        x[16 + i] = sin(s.phase[i]);
        x[18 + i] = cos(s.phase[i]);
        x[20 + i] = s.dr[i] / 75;
        x[22 + i] = s.freq[i] / 4.5;
      }
      auto u = actor.predict(
          Eigen::Map<Eigen::VectorXd>(x.data(), 32).cast<float>());
      if (!u.allFinite())
        return stop();
      for (int i = 0; i < 2; i++) {
        s.mu[i] = 1.5 + .5 * u[i];
        s.freq[i] = 2.25 * (1 + u[i + 2]);
      }
      for (int i = 0; i < 4; i++)
        s.residual[i] = 3 * u[i + 4];
      send(observation, x);
      send(action, Vec(u.data(), u.data() + 8));
      send(residual, Vec(s.residual, s.residual + 4));
    }
    for (int i = 0; i < 2; i++) {
      for (int sub = 0; sub < 2; sub++) {
        s.dr[i] += .15 * (37.5 * (s.mu[i] - s.r[i]) - s.dr[i]);
        s.r[i] += .001 * s.dr[i];
        s.phase[i] = fmod(s.phase[i] + .002 * M_PI * s.freq[i], 2 * M_PI);
      }
      double sn = sin(s.phase[i]), x = -.09 * (s.r[i] - 1) * cos(s.phase[i]),
             z = -.27 + (sn > 0 ? .045 : .012) * sn;
      foot[2 * i] = x;
      foot[2 * i + 1] = z;
      double radius =
          std::clamp(hypot(x, z), table.front().radius, table.back().radius);
      auto hi =
          std::lower_bound(table.begin() + 1, table.end(), radius,
                           [](Point p, double d) { return p.radius < d; });
      auto lo = hi - 1;
      double t = (radius - lo->radius) / (hi->radius - lo->radius);
      q[2 * i] = std::clamp(atan2(-z, x) - lo->beta -
                                t * (hi->beta - lo->beta) - 65 * M_PI / 180,
                            -.959931, .785398);
      q[2 * i + 1] = lo->knee + t * (hi->knee - lo->knee) - 70 * M_PI / 180;
    }
    for (int i = 0; i < 4; i++) {
      request[i] = 55 * (q[i] - motors.position[i]) - 1.2 * motors.velocity[i];
      s.sum[i] += request[i];
      torque[i] = request[i] + s.residual[i];
    }
    s.tick = (s.tick + 1) % 5;
    send(info, {s.r[0], s.r[1], s.freq[0], s.freq[1], s.phase[0], s.phase[1]});
    send(angles, q);
    send(feet, foot);
    send(pd, request);
    send(commands, torque);
    return torque;
  }
};
