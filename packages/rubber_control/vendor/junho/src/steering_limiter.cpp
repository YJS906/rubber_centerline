#include "autorace_control/steering_limiter.hpp"
#include "autorace_control/input_validator.hpp"
#include <algorithm>
#include <limits>
#include <stdexcept>

namespace autorace_control
{
SteeringLimiter::SteeringLimiter(SteeringConfig config) { configure(config); }
void SteeringLimiter::configure(SteeringConfig config)
{
  if (!std::isfinite(config.angle_limit) || config.angle_limit <= 0 ||
    config.angle_limit > std::numeric_limits<float>::max() ||
    !std::isfinite(config.max_rate) || config.max_rate <= 0)
  { throw std::invalid_argument("steering angle/rate limits must be positive and finite"); }
  config_ = config;
  value_ = std::clamp(value_, -config_.angle_limit, config_.angle_limit);
}
void SteeringLimiter::reset(double value)
{
  if (!std::isfinite(value)) { throw std::invalid_argument("invalid steering seed"); }
  value_ = std::clamp(value, -config_.angle_limit, config_.angle_limit);
  stamp_.reset();
}
std::optional<double> SteeringLimiter::update(double target, double stamp)
{
  if (!std::isfinite(target) || !valid_time(stamp)) { return std::nullopt; }
  if (!stamp_) { stamp_ = stamp; return value_; }
  if (stamp <= *stamp_) { return value_; }
  const double step = config_.max_rate * (stamp - *stamp_);
  target = std::clamp(target, -config_.angle_limit, config_.angle_limit);
  value_ += std::clamp(target - value_, -step, step);
  stamp_ = stamp;
  return value_;
}
}  // namespace autorace_control
