#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "gem_mpc/csv_utils.hpp"
#include "gem_mpc/vehicle_model.hpp"

namespace {
struct Candidate {
  std::vector<gem_mpc::Control> controls;
  std::vector<gem_mpc::State> states;
  double cost{std::numeric_limits<double>::infinity()};
};

class MpcController : public rclcpp::Node {
 public:
  MpcController() : Node("gem_learned_mpc_controller"), random_engine_(73) {
    path_csv_ = declare_parameter<std::string>("path_csv", "");
    model_file_ = declare_parameter<std::string>("model_file", "");
    evaluation_csv_ = declare_parameter<std::string>("evaluation_csv", "/tmp/mpc_tracking.csv");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    command_topic_ = declare_parameter<std::string>("command_topic", "/ackermann_cmd");
    frame_id_ = declare_parameter<std::string>("frame_id", "odom");
    control_rate_ = declare_parameter("control_rate", 10.0);
    horizon_ = declare_parameter("horizon_steps", 25);
    candidate_count_ = declare_parameter("candidate_count", 800);
    target_speed_ = declare_parameter("target_speed", 3.0);
    maximum_speed_ = declare_parameter("maximum_speed", 20.0 / 3.6);
    maximum_steering_ = declare_parameter("maximum_steering", 0.48);
    maximum_lateral_acceleration_ =
        declare_parameter("maximum_lateral_acceleration", 2.5);
    goal_tolerance_ = declare_parameter("goal_tolerance", 1.0);
    horizon_ = std::max(5, horizon_);
    candidate_count_ = std::max(50, candidate_count_);
    maximum_speed_ = std::min(maximum_speed_, 20.0 / 3.6);  // hard assignment limit
    target_speed_ = std::clamp(target_speed_, 0.2, maximum_speed_);
    maximum_lateral_acceleration_ =
        std::clamp(maximum_lateral_acceleration_, 0.5, 4.0);

    std::string error;
    if (!gem_mpc::loadPath(path_csv_, path_, error)) throw std::runtime_error(error);
    if (!gem_mpc::loadModel(model_file_, model_, &error)) throw std::runtime_error(error);
    path_remaining_.assign(path_.size(), 0.0);
    for (std::size_t i = path_.size() - 1; i > 0; --i) {
      path_remaining_[i - 1] = path_remaining_[i] +
          std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y);
    }
    calculatePathCurvature();

    // The identified steady-state yaw model gives an effective wheelbase.
    // This tunes feed-forward steering to the learned vehicle, not a guess.
    if (std::abs(model_.rate_b) > 1e-6 && model_.rate_a < 0.999) {
      effective_wheelbase_ = std::clamp(
          (1.0 - model_.rate_a) / model_.rate_b, 0.5, 4.0);
    }

    evaluation_.open(evaluation_csv_);
    if (!evaluation_) throw std::runtime_error("Cannot write " + evaluation_csv_);
    evaluation_ << "time,x,y,yaw,speed,cross_track_error,absolute_cross_track_error,"
                   "speed_command,steering_command,nearest_path_index\n";
    evaluation_ << std::setprecision(12);

    command_pub_ = create_publisher<ackermann_msgs::msg::AckermannDrive>(command_topic_, 10);
    reference_pub_ = create_publisher<nav_msgs::msg::Path>(
        "mpc/reference_path", rclcpp::QoS(1).transient_local().reliable());
    predicted_pub_ = create_publisher<nav_msgs::msg::Path>("mpc/predicted_path", 1);
    driven_pub_ = create_publisher<nav_msgs::msg::Path>("mpc/driven_path", 1);
    cte_pub_ = create_publisher<std_msgs::msg::Float64>("mpc/cross_track_error", 1);
    using std::placeholders::_1;
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::SensorDataQoS(),
        std::bind(&MpcController::odomCallback, this, _1));
    timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / control_rate_),
        std::bind(&MpcController::controlCallback, this));
    start_time_ = get_clock()->now();
    publishReferencePath();
    previous_controls_.assign(horizon_, gem_mpc::Control{target_speed_, 0.0});
    RCLCPP_INFO(get_logger(),
                "MPC loaded %zu path points and model %s (learned wheelbase %.3f m)",
                path_.size(), model_file_.c_str(), effective_wheelbase_);
  }

  ~MpcController() override { publishCommand({0.0, 0.0}); }

 private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    state_.x = msg->pose.pose.position.x;
    state_.y = msg->pose.pose.position.y;
    state_.yaw = tf2::getYaw(msg->pose.pose.orientation);
    state_.speed = msg->twist.twist.linear.x;
    state_.yaw_rate = msg->twist.twist.angular.z;
    have_state_ = true;

    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg->header;
    pose.header.frame_id = frame_id_;
    pose.pose = msg->pose.pose;
    driven_path_.header = pose.header;
    // Limit memory while retaining a useful visible trail.
    if (driven_path_.poses.size() > 5000) driven_path_.poses.erase(driven_path_.poses.begin());
    driven_path_.poses.push_back(pose);
  }

  // Return the closest path point, searching a little backward and far enough
  // forward.  Restricting the search prevents jumps to a nearby wrong side of
  // a loop or figure-eight.
  std::size_t nearestIndex(const gem_mpc::State& s, std::size_t hint,
                           std::size_t forward = 80) const {
    const std::size_t begin = hint > 5 ? hint - 5 : 0;
    const std::size_t end = std::min(path_.size(), hint + forward + 1);
    std::size_t best = begin;
    double best_distance = std::numeric_limits<double>::infinity();
    for (std::size_t i = begin; i < end; ++i) {
      const double distance = std::hypot(s.x - path_[i].x, s.y - path_[i].y);
      if (distance < best_distance) { best_distance = distance; best = i; }
    }
    return best;
  }

  // Signed distance from the car to a short line segment of the path.  Positive
  // and negative tell us on which side of the painted line the car is located.
  double signedCrossTrackError(const gem_mpc::State& s, std::size_t index) const {
    const std::size_t next = std::min(index + 1, path_.size() - 1);
    const std::size_t prev = (next == index && index > 0) ? index - 1 : index;
    const double ax = path_[prev].x, ay = path_[prev].y;
    const double bx = path_[next].x, by = path_[next].y;
    const double dx = bx - ax, dy = by - ay;
    const double length = std::hypot(dx, dy);
    if (length < 1e-9) return std::hypot(s.x - ax, s.y - ay);
    return (dx * (s.y - ay) - dy * (s.x - ax)) / length;
  }

  void calculatePathCurvature() {
    path_curvature_.assign(path_.size(), 0.0);
    for (std::size_t i = 0; i < path_.size(); ++i) {
      const std::size_t previous = i > 0 ? i - 1 : i;
      const std::size_t next = std::min(i + 1, path_.size() - 1);
      const double distance = std::hypot(path_[next].x - path_[previous].x,
                                         path_[next].y - path_[previous].y);
      if (distance > 1e-6) {
        path_curvature_[i] =
            gem_mpc::wrapAngle(path_[next].yaw - path_[previous].yaw) / distance;
      }
    }
  }

  double curvatureSpeed(std::size_t index) const {
    // v = sqrt(lateral_acceleration / curvature). Inspect ahead so braking
    // begins before a bend; straight sections can use the full target speed.
    double largest_curvature = 0.0;
    const std::size_t future = std::min(index + 12, path_.size() - 1);
    for (std::size_t i = index; i <= future; ++i) {
      largest_curvature = std::max(largest_curvature, std::abs(path_curvature_[i]));
    }
    const double curve_limit = largest_curvature > 1e-4
        ? std::sqrt(maximum_lateral_acceleration_ / largest_curvature)
        : target_speed_;
    const double corner_speed = std::clamp(curve_limit, 0.8, target_speed_);
    // Gradually request zero near the final waypoint instead of reaching the
    // finish at full speed and braking too late.
    const double goal_speed = std::clamp(0.8 * path_remaining_[index], 0.0, target_speed_);
    return std::min(corner_speed, goal_speed);
  }

  gem_mpc::Control nominalControl(const gem_mpc::State& s, std::size_t index) const {
    const double cte = signedCrossTrackError(s, index);
    const double heading_error = gem_mpc::wrapAngle(path_[index].yaw - s.yaw);
    const std::size_t feedforward_index = std::min(index + 3, path_.size() - 1);
    const double feedforward = std::atan(
        effective_wheelbase_ * path_curvature_[feedforward_index]);
    // Feed-forward turns for the upcoming curve; feedback corrects errors.
    // With our sign convention, positive CTE means the car is left of the
    // path, so the correction must steer right (negative).
    const double steering = feedforward + 1.4 * heading_error
        - std::atan2(2.0 * cte, std::abs(s.speed) + 0.8);
    return {curvatureSpeed(index), std::clamp(steering, -maximum_steering_, maximum_steering_)};
  }

  double evaluate(Candidate& candidate, const gem_mpc::State& initial,
                  std::size_t start_index) const {
    candidate.states.clear();
    candidate.states.reserve(horizon_);
    gem_mpc::State predicted = initial;
    gem_mpc::Control last = last_applied_;
    std::size_t index = start_index;
    double cost = 0.0;
    for (int k = 0; k < horizon_; ++k) {
      const auto& input = candidate.controls[k];
      predicted = gem_mpc::predictNext(predicted, input, model_, 1.0 / control_rate_);
      candidate.states.push_back(predicted);
      index = nearestIndex(predicted, index, 25);
      const double cte = signedCrossTrackError(predicted, index);
      const double heading_error = gem_mpc::wrapAngle(predicted.yaw - path_[index].yaw);
      const double desired_speed = curvatureSpeed(index);
      const double speed_error = predicted.speed - desired_speed;
      const double steering_change = input.steering - last.steering;
      const double speed_change = input.speed_command - last.speed_command;
      // Large CTE weight makes staying within one metre the main objective.
      cost += 36.0 * cte * cte + 7.0 * heading_error * heading_error
              + 1.0 * speed_error * speed_error + 0.10 * input.steering * input.steering
              + 2.0 * steering_change * steering_change + 0.08 * speed_change * speed_change;
      // Start a soft safety barrier before the assignment's 1 m limit.
      const double boundary_excess = std::abs(cte) - 0.75;
      if (boundary_excess > 0.0) cost += 250.0 * boundary_excess * boundary_excess;
      if (predicted.speed > maximum_speed_) {
        const double excess = predicted.speed - maximum_speed_;
        cost += 1000.0 * excess * excess;  // predicted hard-limit violation
      }
      last = input;
    }
    // Reward forward progress slightly, while the tracking costs prevent corner cutting.
    cost -= 0.08 * static_cast<double>(index - std::min(index, start_index));
    candidate.cost = cost;
    return cost;
  }

  Candidate solveMpc(std::size_t start_index) {
    Candidate best;
    best.controls.resize(horizon_);
    const gem_mpc::Control nominal = nominalControl(state_, start_index);
    std::normal_distribution<double> steering_noise(0.0, 0.16);
    std::normal_distribution<double> speed_noise(0.0, 0.65);

    for (int sample = 0; sample < candidate_count_; ++sample) {
      Candidate candidate;
      candidate.controls.resize(horizon_);
      for (int k = 0; k < horizon_; ++k) {
        const int block = k / 3;  // Hold each choice for 0.3 s to prevent twitching.
        if (k % 3 == 0) {
          double steer = nominal.steering;
          double speed = nominal.speed_command;
          if (sample == 0) {  // Always evaluate the shifted previous best sequence.
            const std::size_t warm = std::min<std::size_t>(k + 1, previous_controls_.size() - 1);
            steer = previous_controls_[warm].steering;
            speed = previous_controls_[warm].speed_command;
          } else if (sample > 1) {
            // Noise grows for later blocks because far-future guesses are less certain.
            steer += steering_noise(random_engine_) * (1.0 + 0.12 * block);
            speed += speed_noise(random_engine_);
          }
          candidate.controls[k] = {
              std::clamp(speed, 0.0, maximum_speed_),
              std::clamp(steer, -maximum_steering_, maximum_steering_)};
        } else {
          candidate.controls[k] = candidate.controls[k - 1];
        }
      }
      evaluate(candidate, state_, start_index);
      if (candidate.cost < best.cost) best = std::move(candidate);
    }
    return best;
  }

  void controlCallback() {
    if (!have_state_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Waiting for odometry on %s", odom_topic_.c_str());
      return;
    }
    progress_index_ = nearestIndex(state_, progress_index_, 100);
    const double distance_to_goal = std::hypot(state_.x - path_.back().x,
                                                state_.y - path_.back().y);
    if (progress_index_ + 2 >= path_.size() && distance_to_goal < goal_tolerance_) {
      publishCommand({0.0, 0.0});
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Goal reached. Vehicle stopped.");
      evaluation_.flush();
      return;
    }

    Candidate best = solveMpc(progress_index_);
    if (best.controls.empty()) return;
    last_applied_ = best.controls.front();
    previous_controls_ = best.controls;
    publishCommand(last_applied_);
    publishPredictedPath(best.states);
    driven_pub_->publish(driven_path_);

    const double cte = signedCrossTrackError(state_, progress_index_);
    std_msgs::msg::Float64 cte_message;
    cte_message.data = cte;
    cte_pub_->publish(cte_message);
    const double time = (get_clock()->now() - start_time_).seconds();
    evaluation_ << time << ',' << state_.x << ',' << state_.y << ',' << state_.yaw << ','
                << state_.speed << ',' << cte << ',' << std::abs(cte) << ','
                << last_applied_.speed_command << ',' << last_applied_.steering << ','
                << progress_index_ << '\n';
    if (++iterations_ % 20 == 0) {
      evaluation_.flush();
      RCLCPP_INFO(get_logger(), "CTE=%.4f m, speed=%.4f m/s, path=%zu/%zu",
                  cte, state_.speed, progress_index_, path_.size() - 1);
    }
  }

  void publishCommand(const gem_mpc::Control& input) {
    if (!rclcpp::ok() || !command_pub_) return;
    ackermann_msgs::msg::AckermannDrive command;
    command.speed = std::clamp(input.speed_command, 0.0, maximum_speed_);
    command.steering_angle = std::clamp(input.steering, -maximum_steering_, maximum_steering_);
    command.acceleration = 1.0;
    command.steering_angle_velocity = 0.7;
    command_pub_->publish(command);
  }

  geometry_msgs::msg::PoseStamped poseMessage(
      double x, double y, double yaw,
      const rclcpp::Time& stamp) const {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = frame_id_;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    pose.pose.orientation = tf2::toMsg(q);
    return pose;
  }

  void publishReferencePath() {
    nav_msgs::msg::Path message;
    const rclcpp::Time stamp = get_clock()->now();
    message.header.stamp = stamp;
    message.header.frame_id = frame_id_;
    for (const auto& point : path_)
      message.poses.push_back(poseMessage(point.x, point.y, point.yaw, stamp));
    reference_pub_->publish(message);
  }

  void publishPredictedPath(const std::vector<gem_mpc::State>& states) {
    nav_msgs::msg::Path message;
    const rclcpp::Time stamp = get_clock()->now();
    message.header.stamp = stamp;
    message.header.frame_id = frame_id_;
    for (const auto& s : states)
      message.poses.push_back(poseMessage(s.x, s.y, s.yaw, stamp));
    predicted_pub_->publish(message);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr command_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr predicted_pub_, driven_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr cte_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string path_csv_, model_file_, evaluation_csv_, odom_topic_, command_topic_, frame_id_;
  std::vector<gem_mpc::Waypoint> path_;
  std::vector<double> path_remaining_, path_curvature_;
  gem_mpc::ModelParameters model_;
  gem_mpc::State state_;
  gem_mpc::Control last_applied_;
  std::vector<gem_mpc::Control> previous_controls_;
  nav_msgs::msg::Path driven_path_;
  std::ofstream evaluation_;
  std::mt19937 random_engine_;
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  bool have_state_{false};
  int horizon_{25}, candidate_count_{800};
  double control_rate_{10.0}, target_speed_{3.0}, maximum_speed_{20.0 / 3.6};
  double maximum_steering_{0.48}, maximum_lateral_acceleration_{2.5};
  double goal_tolerance_{1.0}, effective_wheelbase_{2.0};
  std::size_t progress_index_{0}, iterations_{0};
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<MpcController>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("gem_learned_mpc_controller"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
