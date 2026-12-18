#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>

#include "gem_mpc/vehicle_model.hpp"

namespace {
class DataCollector : public rclcpp::Node {
 public:
  DataCollector() : Node("gem_data_collector") {
    output_csv_ = declare_parameter<std::string>("output_csv", "/tmp/gem_training.csv");
    publish_excitation_ = declare_parameter("publish_excitation", true);
    duration_ = declare_parameter("duration", 120.0);
    record_period_ = declare_parameter("record_period", 0.1);
    maximum_speed_ = declare_parameter("maximum_training_speed", 20.0 / 3.6);
    maximum_steering_ = declare_parameter("maximum_steering", 0.48);
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    command_topic_ = declare_parameter<std::string>("command_topic", "/ackermann_cmd");

    file_.open(output_csv_);
    if (!file_) throw std::runtime_error("Cannot create " + output_csv_);
    file_ << "time,dt,x,y,yaw,speed,yaw_rate,speed_cmd,steering_cmd,"
             "next_x,next_y,next_yaw,next_speed,next_yaw_rate\n";
    file_ << std::setprecision(12);

    using std::placeholders::_1;
    command_sub_ = create_subscription<ackermann_msgs::msg::AckermannDrive>(
        command_topic_, rclcpp::QoS(10),
        std::bind(&DataCollector::commandCallback, this, _1));
    // Gazebo sensor bridges may offer best-effort data, so SensorDataQoS avoids
    // a reliable/best-effort mismatch that would silently lose odometry.
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DataCollector::odomCallback, this, _1));
    command_pub_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(
        command_topic_, rclcpp::QoS(10));
    if (publish_excitation_) {
      excitation_timer_ = create_wall_timer(
          std::chrono::milliseconds(50), std::bind(&DataCollector::excitationCallback, this));
    }
    start_ = get_clock()->now();
    RCLCPP_INFO(get_logger(), "Recording transitions to %s", output_csv_.c_str());
  }

  ~DataCollector() override { stopCar(); }

 private:
  static gem_mpc::State stateFromMessage(const nav_msgs::msg::Odometry& msg) {
    gem_mpc::State s;
    s.x = msg.pose.pose.position.x;
    s.y = msg.pose.pose.position.y;
    s.yaw = tf2::getYaw(msg.pose.pose.orientation);
    s.speed = msg.twist.twist.linear.x;
    s.yaw_rate = msg.twist.twist.angular.z;
    return s;
  }

  void commandCallback(const ackermann_msgs::msg::AckermannDrive::SharedPtr msg) {
    latest_input_.speed_command = msg->speed;
    latest_input_.steering = msg->steering_angle;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() == 0) stamp = get_clock()->now();
    const gem_mpc::State now = stateFromMessage(*msg);
    if (!have_previous_) {
      previous_state_ = now;
      previous_input_ = latest_input_;
      previous_stamp_ = stamp;
      have_previous_ = true;
      return;
    }

    const double dt = (stamp - previous_stamp_).seconds();
    if (dt < record_period_) return;
    if (dt > 0.5) {
      previous_state_ = now;
      previous_input_ = latest_input_;
      previous_stamp_ = stamp;
      return;
    }

    const double t = (stamp - start_).seconds();
    file_ << t << ',' << dt << ',' << previous_state_.x << ',' << previous_state_.y
          << ',' << previous_state_.yaw << ',' << previous_state_.speed << ','
          << previous_state_.yaw_rate << ',' << previous_input_.speed_command << ','
          << previous_input_.steering << ',' << now.x << ',' << now.y << ','
          << now.yaw << ',' << now.speed << ',' << now.yaw_rate << '\n';
    ++rows_;
    if (rows_ % 100 == 0) {
      file_.flush();
      RCLCPP_INFO(get_logger(), "Collected %zu transitions", rows_);
    }
    previous_state_ = now;
    previous_input_ = latest_input_;
    previous_stamp_ = stamp;
  }

  void excitationCallback() {
    const double t = (get_clock()->now() - start_).seconds();
    if (t >= duration_) {
      stopCar();
      file_.flush();
      RCLCPP_INFO(get_logger(), "Collection complete: %zu rows in %s",
                  rows_, output_csv_.c_str());
      excitation_timer_->cancel();
      rclcpp::shutdown();
      return;
    }

    // Excite the complete MPC operating range. Different frequencies keep
    // speed and steering from always changing together, which improves fit.
    const double raw_speed =
        3.0 + 1.65 * std::sin(0.13 * t) + 0.85 * std::sin(0.47 * t);
    const double raw_steer =
        0.32 * std::sin(0.29 * t) + 0.17 * std::sin(0.79 * t);
    ackermann_msgs::msg::AckermannDrive command;
    command.speed = std::clamp(raw_speed, 0.5, maximum_speed_);
    command.steering_angle = std::clamp(raw_steer, -maximum_steering_, maximum_steering_);
    command.acceleration = 1.0;
    command.steering_angle_velocity = 0.7;
    command_pub_->publish(command);
  }

  void stopCar() {
    if (!publish_excitation_ || !command_pub_ || !rclcpp::ok()) return;
    ackermann_msgs::msg::AckermannDrive stop;
    command_pub_->publish(stop);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDrive>::SharedPtr command_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr command_pub_;
  rclcpp::TimerBase::SharedPtr excitation_timer_;
  std::ofstream file_;
  std::string output_csv_, odom_topic_, command_topic_;
  bool publish_excitation_{true}, have_previous_{false};
  double duration_{120.0}, record_period_{0.1};
  double maximum_speed_{20.0 / 3.6}, maximum_steering_{0.48};
  std::size_t rows_{0};
  rclcpp::Time start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time previous_stamp_{0, 0, RCL_ROS_TIME};
  gem_mpc::State previous_state_;
  gem_mpc::Control latest_input_, previous_input_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<DataCollector>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("gem_data_collector"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
