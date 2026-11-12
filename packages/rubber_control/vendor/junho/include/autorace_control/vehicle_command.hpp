#pragma once
#include <cmath>
#include <optional>

namespace autorace_control
{
// Convert the limited central steering angle to Twist yaw rate. Driver-specific
// inner-wheel conversion and calibration remain in limo_base, applied once.
inline std::optional<double> steering_to_yaw_rate(double speed, double steering, double wheelbase)
{
  constexpr double half_pi = 1.5707963267948966;
  if (!std::isfinite(speed) || speed < 0 || !std::isfinite(steering) ||
    std::abs(steering) >= half_pi || !std::isfinite(wheelbase) || wheelbase <= 0)
  { return std::nullopt; }
  const double rate = speed * std::tan(steering) / wheelbase;
  return std::isfinite(rate) ? std::optional<double>(rate) : std::nullopt;
}
}  // namespace autorace_control
