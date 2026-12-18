#include "gem_mpc/csv_utils.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>

namespace gem_mpc {
namespace {
std::string trim(std::string value) {
  auto not_space = [](unsigned char c) { return !std::isspace(c); };
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
  value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());
  return value;
}

std::string lower(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return trim(value);
}

bool number(const std::vector<std::string>& row, std::size_t i, double& out) {
  if (i >= row.size()) return false;
  try {
    std::size_t used = 0;
    out = std::stod(trim(row[i]), &used);
    return used > 0 && std::isfinite(out);
  } catch (const std::exception&) {
    return false;
  }
}

std::vector<std::string> splitCsvLine(const std::string& line) {
  std::vector<std::string> cells;
  std::stringstream stream(line);
  std::string cell;
  while (std::getline(stream, cell, ',')) cells.push_back(trim(cell));
  return cells;
}
}  // namespace

bool loadTransitions(const std::string& filename,
                     std::vector<Transition>& samples, std::string& error) {
  std::ifstream in(filename);
  if (!in) {
    error = "Cannot open transition CSV: " + filename;
    return false;
  }
  std::string line;
  if (!std::getline(in, line)) {
    error = "Transition CSV is empty";
    return false;
  }
  const std::vector<std::string> header = splitCsvLine(line);
  const std::vector<std::string> expected_header{
      "time", "dt", "x", "y", "yaw", "speed", "yaw_rate",
      "speed_cmd", "steering_cmd", "next_x", "next_y", "next_yaw",
      "next_speed", "next_yaw_rate"};

  if (header.size() != expected_header.size()) {
    error = "Transition CSV must have 14 columns";
    return false;
  }
  for (std::size_t i = 0; i < expected_header.size(); ++i) {
    if (lower(header[i]) != expected_header[i]) {
      error = "Unexpected transition CSV column: " + header[i];
      return false;
    }
  }

  std::size_t line_number = 1;
  while (std::getline(in, line)) {
    ++line_number;
    if (trim(line).empty() || trim(line).front() == '#') continue;
    const auto row = splitCsvLine(line);
    Transition s;
    const bool ok = number(row, 0, s.time) &&
        number(row, 1, s.dt) &&
        number(row, 2, s.current.x) &&
        number(row, 3, s.current.y) &&
        number(row, 4, s.current.yaw) &&
        number(row, 5, s.current.speed) &&
        number(row, 6, s.current.yaw_rate) &&
        number(row, 7, s.input.speed_command) &&
        number(row, 8, s.input.steering) &&
        number(row, 9, s.next.x) &&
        number(row, 10, s.next.y) &&
        number(row, 11, s.next.yaw) &&
        number(row, 12, s.next.speed) &&
        number(row, 13, s.next.yaw_rate);
    if (!ok || s.dt <= 0.0) {
      error = "Invalid number or non-positive dt at CSV line " + std::to_string(line_number);
      return false;
    }
    samples.push_back(s);
  }
  if (samples.size() < 20) {
    error = "Need at least 20 transitions; found " + std::to_string(samples.size());
    return false;
  }
  return true;
}

bool loadPath(const std::string& filename, std::vector<Waypoint>& path,
              std::string& error) {
  std::ifstream in(filename);
  if (!in) {
    error = "Cannot open path CSV: " + filename;
    return false;
  }
  std::string line;
  if (!std::getline(in, line)) {
    error = "Path CSV is empty";
    return false;
  }
  const auto first = splitCsvLine(line);
  const bool first_is_header = first.size() >= 2 &&
      lower(first[0]) == "x" && lower(first[1]) == "y";
  const bool yaw_column = first_is_header && first.size() >= 3 &&
      lower(first[2]) == "yaw";

  if (first_is_header) {
    const std::size_t expected_columns = yaw_column ? 3 : 2;
    if (first.size() != expected_columns) {
      error = "Path header must be x,y or x,y,yaw";
      return false;
    }
  }

  std::size_t line_number = first_is_header ? 1 : 0;
  auto add_row = [&](const std::vector<std::string>& row) -> bool {
    Waypoint p;
    if (!number(row, 0, p.x) || !number(row, 1, p.y)) return false;
    p.has_yaw = yaw_column && number(row, 2, p.yaw);
    path.push_back(p);
    return true;
  };
  if (!first_is_header && !add_row(first)) {
    error = "Invalid first path row";
    return false;
  }
  while (std::getline(in, line)) {
    ++line_number;
    if (trim(line).empty() || trim(line).front() == '#') continue;
    if (!add_row(splitCsvLine(line))) {
      error = "Invalid x or y at path CSV line " + std::to_string(line_number);
      return false;
    }
  }
  if (path.size() < 2) {
    error = "Path needs at least two points";
    return false;
  }

  // Automatically fill large gaps.  A human-friendly CSV can contain points
  // one metre apart, while MPC receives a smooth reference at most 0.4 m
  // apart.  Linear interpolation does not invent a different route.
  std::vector<Waypoint> dense_path;
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const Waypoint& a = path[i];
    const Waypoint& b = path[i + 1];
    const double distance = std::hypot(b.x - a.x, b.y - a.y);
    const int pieces = std::max(1, static_cast<int>(std::ceil(distance / 0.4)));
    for (int piece = 0; piece < pieces; ++piece) {
      const double fraction = static_cast<double>(piece) / pieces;
      Waypoint point;
      point.x = a.x + fraction * (b.x - a.x);
      point.y = a.y + fraction * (b.y - a.y);
      point.has_yaw = a.has_yaw && b.has_yaw;
      if (point.has_yaw) {
        point.yaw = a.yaw + fraction * wrapAngle(b.yaw - a.yaw);
      }
      dense_path.push_back(point);
    }
  }
  dense_path.push_back(path.back());
  path.swap(dense_path);

  // If yaw was omitted, point each waypoint toward the next waypoint.
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (path[i].has_yaw) continue;
    if (i + 1 < path.size()) {
      path[i].yaw = std::atan2(path[i + 1].y - path[i].y,
                               path[i + 1].x - path[i].x);
    } else {
      // The last point keeps the direction from the previous point to itself.
      path[i].yaw = std::atan2(path[i].y - path[i - 1].y,
                               path[i].x - path[i - 1].x);
    }
  }
  return true;
}

}  // namespace gem_mpc
