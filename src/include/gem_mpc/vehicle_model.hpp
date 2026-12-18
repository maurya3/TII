#pragma once

#include <string>

namespace gem_mpc {

// The smallest useful description of the car on a flat floor.
struct State {
  double x{0.0};         // metres, world x position
  double y{0.0};         // metres, world y position
  double yaw{0.0};       // radians, direction in which the car points
  double speed{0.0};     // m/s, forward speed in the car's own frame
  double yaw_rate{0.0};  // rad/s, how quickly its direction changes
};

struct Control {
  double speed_command{0.0};  // desired speed sent to the simulator (m/s)
  double steering{0.0};       // front wheel steering angle (radians)
};

// Coefficients learned by ordinary least squares from simulator observations.
//
// speed_next = speed_a * speed + speed_b * speed_command + speed_c
// rate_next  = rate_a  * yaw_rate
//            + rate_b  * speed * tan(steering) + rate_c
struct ModelParameters {
  double sample_time{0.1};
  double speed_a{0.85};
  double speed_b{0.15};
  double speed_c{0.0};
  double rate_a{0.70};
  double rate_b{0.12};
  double rate_c{0.0};
};

double wrapAngle(double angle);
State predictNext(const State& current, const Control& input,
                  const ModelParameters& model, double dt = -1.0);

// A tiny dependency-free parameter-file reader/writer.  The format is simply
// "name: number", which is also valid YAML and is easy for humans to inspect.
bool saveModel(const std::string& filename, const ModelParameters& model,
               std::string* error = nullptr);
bool loadModel(const std::string& filename, ModelParameters& model,
               std::string* error = nullptr);

}  // namespace gem_mpc

