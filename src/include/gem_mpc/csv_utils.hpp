#pragma once

#include <string>
#include <vector>

#include "gem_mpc/vehicle_model.hpp"

namespace gem_mpc {

struct Transition {
  double time{0.0};
  double dt{0.0};
  State current;
  Control input;
  State next;
};

struct Waypoint {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool has_yaw{false};
};

bool loadTransitions(const std::string& filename,
                     std::vector<Transition>& samples, std::string& error);
bool loadPath(const std::string& filename, std::vector<Waypoint>& path,
              std::string& error);

}  // namespace gem_mpc

