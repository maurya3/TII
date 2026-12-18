#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include "gem_mpc/csv_utils.hpp"
#include "gem_mpc/vehicle_model.hpp"

namespace {
bool check(bool condition, const char* message) {
  if (!condition) std::cerr << "Test failed: " << message << '\n';
  return condition;
}
}  // namespace

int main(int argc, char** argv) {
  if (!check(argc == 2, "pass the example path CSV as the only argument")) return 1;

  gem_mpc::ModelParameters model;
  model.speed_a = 0.8;
  model.speed_b = 0.2;
  model.rate_a = 0.5;
  model.rate_b = 0.4;
  gem_mpc::State state;
  state.speed = 2.0;
  gem_mpc::Control straight{3.0, 0.0};
  const auto next = gem_mpc::predictNext(state, straight, model, 0.1);
  if (!check(std::abs(next.speed - 2.2) < 1e-12, "speed prediction")) return 1;
  if (!check(std::abs(next.y) < 1e-12, "straight-line lateral prediction")) return 1;
  if (!check(next.x > 0.0, "forward position prediction")) return 1;

  const std::string temporary_model = "/tmp/gem_model_round_trip.yaml";
  std::string error;
  if (!check(gem_mpc::saveModel(temporary_model, model, &error), "save model")) return 1;
  gem_mpc::ModelParameters loaded;
  if (!check(gem_mpc::loadModel(temporary_model, loaded, &error), "load model")) return 1;
  if (!check(std::abs(loaded.speed_b - model.speed_b) < 1e-12,
             "model save/load round trip")) return 1;
  std::remove(temporary_model.c_str());

  std::vector<gem_mpc::Waypoint> path;
  if (!check(gem_mpc::loadPath(argv[1], path, error), "load path CSV")) return 1;
  if (!check(path.size() > 2, "path contains enough points")) return 1;
  if (!check(std::isfinite(path.back().yaw), "path heading is finite")) return 1;
  std::cout << "All model/CSV tests passed (" << path.size() << " waypoints).\n";
  return 0;
}
