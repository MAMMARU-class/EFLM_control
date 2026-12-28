#pragma once
#include <Eigen/Core>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <fstream>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

using Array = std_msgs::msg::Float32MultiArray;
using Matrix =
    Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

struct Layer {
  Matrix weights;
  Eigen::VectorXf bias;

  Layer(std::istream &stream, int inputs, int outputs)
      : weights(outputs, inputs), bias(outputs) {
    stream.read(reinterpret_cast<char *>(weights.data()),
                weights.size() * sizeof(float));
    stream.read(reinterpret_cast<char *>(bias.data()), outputs * sizeof(float));
  }
};

class Actor {
  std::vector<Layer> layers;

public:
  Actor() {
    auto path =
        ament_index_cpp::get_package_share_directory("eflm_simulation") +
        "/actor.bin";
    std::ifstream stream(path, std::ios::binary);
    char magic[4];
    if (!stream.read(magic, 4) || std::string(magic, 4) != "CPG1")
      throw std::runtime_error("Invalid actor file: " + path);

    constexpr int sizes[] = {32, 512, 256, 128, 8};
    for (int i = 0; i < 4; ++i)
      layers.emplace_back(stream, sizes[i], sizes[i + 1]);
    if (!stream || stream.peek() != EOF)
      throw std::runtime_error("Unexpected actor file size");
  }
  Eigen::VectorXf predict(Eigen::VectorXf x) const {
    for (const auto &layer : layers) {
      x = (layer.weights * x + layer.bias).eval();
      if (x.size() != 8)
        x = x.unaryExpr([](float v) { return v >= 0 ? v : std::expm1(v); });
    }

    return x.cwiseMax(-1.f).cwiseMin(1.f);
  }
};
