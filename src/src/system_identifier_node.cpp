#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "gem_mpc/csv_utils.hpp"
#include "gem_mpc/vehicle_model.hpp"

namespace {
double rmse(const std::vector<double>& errors) {
  if (errors.empty()) return 0.0;
  double squared_sum = 0.0;
  for (double error : errors) squared_sum += error * error;
  return std::sqrt(squared_sum / static_cast<double>(errors.size()));
}

Eigen::Vector3d fitLeastSquares(const Eigen::MatrixXd& features,
                               const Eigen::VectorXd& targets) {
  return features.colPivHouseholderQr().solve(targets);
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("gem_system_identifier");
  const std::string input_csv =
      node->declare_parameter<std::string>("input_csv", "/tmp/gem_training.csv");
  const std::string model_file =
      node->declare_parameter<std::string>("model_file", "/tmp/learned_model.yaml");
  const std::string validation_csv =
      node->declare_parameter<std::string>("validation_csv", "/tmp/model_validation.csv");
  double training_fraction = node->declare_parameter("training_fraction", 0.8);
  training_fraction = std::clamp(training_fraction, 0.5, 0.95);

  std::vector<gem_mpc::Transition> samples;
  std::string error;
  if (!gem_mpc::loadTransitions(input_csv, samples, error)) {
    RCLCPP_FATAL(node->get_logger(), "%s", error.c_str());
    rclcpp::shutdown();
    return 1;
  }

  double minimum_speed_command = samples.front().input.speed_command;
  double maximum_speed_command = minimum_speed_command;
  double maximum_absolute_steering = 0.0;
  for (const auto& sample : samples) {
    minimum_speed_command = std::min(minimum_speed_command, sample.input.speed_command);
    maximum_speed_command = std::max(maximum_speed_command, sample.input.speed_command);
    maximum_absolute_steering =
        std::max(maximum_absolute_steering, std::abs(sample.input.steering));
  }
  RCLCPP_INFO(node->get_logger(),
              "Training command coverage: speed %.3f..%.3f m/s, steering +/-%.3f rad",
              minimum_speed_command, maximum_speed_command, maximum_absolute_steering);
  if (maximum_speed_command < 5.0 || maximum_absolute_steering < 0.43) {
    RCLCPP_WARN(node->get_logger(),
                "Training data does not cover the MPC envelope (5.556 m/s, +/-0.48 rad); "
                "high-speed predictions will be extrapolation");
  }

  std::vector<std::size_t> indices(samples.size());
  std::iota(indices.begin(), indices.end(), 0);
  std::mt19937 random_engine(2025);
  std::shuffle(indices.begin(), indices.end(), random_engine);
  const std::size_t training_count =
      static_cast<std::size_t>(training_fraction * indices.size());

  Eigen::MatrixXd speed_features(training_count, 3);
  Eigen::VectorXd speed_targets(training_count);
  Eigen::MatrixXd rate_features(training_count, 3);
  Eigen::VectorXd rate_targets(training_count);
  double dt_sum = 0.0;
  for (std::size_t row = 0; row < training_count; ++row) {
    const auto& s = samples[indices[row]];
    speed_features.row(row) << s.current.speed, s.input.speed_command, 1.0;
    speed_targets(row) = s.next.speed;
    rate_features.row(row) << s.current.yaw_rate,
        s.current.speed * std::tan(s.input.steering), 1.0;
    rate_targets(row) = s.next.yaw_rate;
    dt_sum += s.dt;
  }

  const Eigen::Vector3d speed = fitLeastSquares(speed_features, speed_targets);
  const Eigen::Vector3d rate = fitLeastSquares(rate_features, rate_targets);
  gem_mpc::ModelParameters model;
  model.sample_time = dt_sum / static_cast<double>(training_count);
  model.speed_a = speed(0); model.speed_b = speed(1); model.speed_c = speed(2);
  model.rate_a = rate(0); model.rate_b = rate(1); model.rate_c = rate(2);
  if (!gem_mpc::saveModel(model_file, model, &error)) {
    RCLCPP_FATAL(node->get_logger(), "%s", error.c_str());
    rclcpp::shutdown();
    return 1;
  }

  std::ofstream output(validation_csv);
  if (!output) {
    RCLCPP_FATAL(node->get_logger(), "Cannot write %s", validation_csv.c_str());
    rclcpp::shutdown();
    return 1;
  }
  output << "time,speed_command,steering_command,actual_speed,predicted_speed,"
            "actual_yaw_rate,predicted_yaw_rate,actual_x,predicted_x,actual_y,"
            "predicted_y,position_error\n";
  output << std::setprecision(12);
  std::vector<double> speed_errors, rate_errors, x_errors, y_errors, position_errors;
  for (std::size_t row = training_count; row < indices.size(); ++row) {
    const auto& sample = samples[indices[row]];
    const auto prediction = gem_mpc::predictNext(sample.current, sample.input, model, sample.dt);
    const double dx = prediction.x - sample.next.x;
    const double dy = prediction.y - sample.next.y;
    speed_errors.push_back(prediction.speed - sample.next.speed);
    rate_errors.push_back(prediction.yaw_rate - sample.next.yaw_rate);
    x_errors.push_back(dx);
    y_errors.push_back(dy);
    position_errors.push_back(std::hypot(dx, dy));
    output << sample.time << ',' << sample.input.speed_command << ',' << sample.input.steering
           << ',' << sample.next.speed << ',' << prediction.speed << ','
           << sample.next.yaw_rate << ',' << prediction.yaw_rate << ','
           << sample.next.x << ',' << prediction.x << ',' << sample.next.y << ','
           << prediction.y << ',' << std::hypot(dx, dy) << '\n';
  }

  RCLCPP_INFO(node->get_logger(), "Learned model saved to %s", model_file.c_str());
  RCLCPP_INFO(node->get_logger(),
      "speed_next = %.8f speed + %.8f speed_command + %.8f",
      model.speed_a, model.speed_b, model.speed_c);
  RCLCPP_INFO(node->get_logger(),
      "rate_next = %.8f rate + %.8f speed*tan(steering) + %.8f",
      model.rate_a, model.rate_b, model.rate_c);
  RCLCPP_INFO(node->get_logger(),
      "VALIDATION RMSE: speed=%.6f m/s, yaw_rate=%.6f rad/s, x=%.6f m, "
      "y=%.6f m, position=%.6f m",
      rmse(speed_errors), rmse(rate_errors), rmse(x_errors), rmse(y_errors),
      rmse(position_errors));
  RCLCPP_INFO(node->get_logger(), "Validation rows saved to %s", validation_csv.c_str());
  rclcpp::shutdown();
  return 0;
}
