#include "gem_mpc/vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

namespace gem_mpc {

double wrapAngle(double angle) {
  // atan2(sin, cos) maps every equivalent angle into [-pi, pi].
  return std::atan2(std::sin(angle), std::cos(angle));
}

State predictNext(const State& s, const Control& u,
                  const ModelParameters& p, double requested_dt) {
  const double dt = requested_dt > 0.0 ? requested_dt : p.sample_time;
  State next;

  // These two equations are the part learned from the simulated vehicle.
  next.speed = p.speed_a * s.speed + p.speed_b * u.speed_command + p.speed_c;
  const double turning_request = s.speed * std::tan(u.steering);
  next.yaw_rate = p.rate_a * s.yaw_rate + p.rate_b * turning_request + p.rate_c;

  // Keep a noisy fitted model physically sensible during long MPC rollouts.
  next.speed = std::clamp(next.speed, -1.0, 7.0);
  next.yaw_rate = std::clamp(next.yaw_rate, -1.5, 1.5);

  // Midpoint integration is like estimating a curved step using the direction
  // halfway through the step.  It is more accurate than using the old yaw only.
  const double mid_yaw = s.yaw + 0.5 * next.yaw_rate * dt;
  next.x = s.x + next.speed * std::cos(mid_yaw) * dt;
  next.y = s.y + next.speed * std::sin(mid_yaw) * dt;
  next.yaw = wrapAngle(s.yaw + next.yaw_rate * dt);
  return next;
}

bool saveModel(const std::string& filename, const ModelParameters& p,
               std::string* error) {
  std::ofstream out(filename);
  if (!out) {
    if (error) *error = "Cannot open model file for writing: " + filename;
    return false;
  }
  out << std::setprecision(17)
      << "sample_time: " << p.sample_time << '\n'
      << "speed_a: " << p.speed_a << '\n'
      << "speed_b: " << p.speed_b << '\n'
      << "speed_c: " << p.speed_c << '\n'
      << "rate_a: " << p.rate_a << '\n'
      << "rate_b: " << p.rate_b << '\n'
      << "rate_c: " << p.rate_c << '\n';
  return true;
}

bool loadModel(const std::string& filename, ModelParameters& p,
               std::string* error) {
  std::ifstream in(filename);
  if (!in) {
    if (error) *error = "Cannot open learned model: " + filename;
    return false;
  }

  bool has_sample_time = false;
  bool has_speed_a = false;
  bool has_speed_b = false;
  bool has_speed_c = false;
  bool has_rate_a = false;
  bool has_rate_b = false;
  bool has_rate_c = false;

  std::string line;
  while (std::getline(in, line)) {
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;

    const std::string key = line.substr(0, colon);
    double value = 0.0;
    try {
      value = std::stod(line.substr(colon + 1));
    } catch (const std::exception&) {
      if (error) *error = "Bad number in model line: " + line;
      return false;
    }

    if (key == "sample_time") {
      p.sample_time = value;
      has_sample_time = true;
    } else if (key == "speed_a") {
      p.speed_a = value;
      has_speed_a = true;
    } else if (key == "speed_b") {
      p.speed_b = value;
      has_speed_b = true;
    } else if (key == "speed_c") {
      p.speed_c = value;
      has_speed_c = true;
    } else if (key == "rate_a") {
      p.rate_a = value;
      has_rate_a = true;
    } else if (key == "rate_b") {
      p.rate_b = value;
      has_rate_b = true;
    } else if (key == "rate_c") {
      p.rate_c = value;
      has_rate_c = true;
    }
  }

  const bool complete = has_sample_time && has_speed_a && has_speed_b &&
      has_speed_c && has_rate_a && has_rate_b && has_rate_c;
  if (!complete) {
    if (error) *error = "Model file is missing one or more required fields";
    return false;
  }
  if (p.sample_time <= 0.0) {
    if (error) *error = "sample_time must be positive";
    return false;
  }
  return true;
}

}  // namespace gem_mpc

