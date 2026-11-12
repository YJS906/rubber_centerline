#pragma once
#include <cmath>
#include <cstddef>
#include <string>

namespace rubber_control {
struct InputLimits {
  double max_age{0.3}, wall_timeout{0.5}, future_tolerance{0.05};
  std::size_t max_points{2000};
};
inline std::string invalid_input(double stamp, double expiry, double scale,
  const std::string & state, std::size_t points, double now, double wall_age,
  const InputLimits & limits)
{
  if (!std::isfinite(stamp) || !std::isfinite(expiry) || !std::isfinite(scale) ||
    !std::isfinite(now) || !std::isfinite(wall_age)) {return "nonfinite_input";}
  if (scale < 0 || scale > 1) {return "invalid_speed_scale";}
  if (scale == 0) {return "planner_stop";}
  if (state != "CURRENT" && state != "TRACKED" && state != "HELD") {return "invalid_state";}
  if (points < 2 || points > limits.max_points) {return "invalid_path_size";}
  if (stamp <= 0 || stamp > now + limits.future_tolerance) {return "future_or_zero_stamp";}
  if (expiry <= stamp || expiry > stamp + limits.max_age + 1e-6) {return "invalid_validity_interval";}
  if (now >= expiry || now - stamp > limits.max_age) {return "path_expired";}
  if (wall_age < 0 || wall_age > limits.wall_timeout) {return "input_wall_timeout";}
  return {};
}
}  // namespace rubber_control
