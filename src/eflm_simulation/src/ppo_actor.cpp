#include "eflm_simulation/actor.hpp"
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ppo_actor");
  Actor actor;
  auto pub = node->create_publisher<Array>("cpg/action", 1);
  auto sub = node->create_subscription<Array>(
      "cpg/observation", 1, [&](Array::ConstSharedPtr msg) {
        if (msg->data.size() != 32)
          return;
        Eigen::VectorXf x =
            Eigen::Map<const Eigen::VectorXf>(msg->data.data(), 32);
        if (!x.allFinite())
          return;
        Array action;
        x = actor.predict(x);
        action.data.assign(x.data(), x.data() + x.size());
        pub->publish(action);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
