#pragma once

#include <cmath>
#include <optional>

namespace autorace_control
{
constexpr double kPi = 3.14159265358979323846;
inline bool valid_time(double time) { return std::isfinite(time) && time >= 0.0; }
inline double wrap_angle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
inline bool fresh(double stamp, double now, double max_age)
{
  return valid_time(stamp) && valid_time(now) && now >= stamp && now - stamp <= max_age;
}
inline std::optional<double> quaternion_yaw(double x, double y, double z, double w)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w)) {
    return std::nullopt;
  }
  const double norm = std::hypot(std::hypot(x, y), std::hypot(z, w));
  if (!std::isfinite(norm) || norm < 1e-9) { return std::nullopt; }
  x /= norm; y /= norm; z /= norm; w /= norm;
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}
}  // namespace autorace_control
