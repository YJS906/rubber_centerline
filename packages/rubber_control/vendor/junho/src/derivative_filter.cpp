#include "autorace_control/derivative_filter.hpp"
#include "autorace_control/input_validator.hpp"
#include <stdexcept>

namespace autorace_control
{
DerivativeFilter::DerivativeFilter(DerivativeConfig config) { configure(config); }
void DerivativeFilter::configure(DerivativeConfig config)
{
  if (!std::isfinite(config.tau) || config.tau < 0 || !std::isfinite(config.min_dt) ||
    !std::isfinite(config.max_dt) || config.min_dt <= 0 || config.max_dt < config.min_dt)
  { throw std::invalid_argument("invalid derivative tau/dt range"); }
  config_ = config;
  reset();
}
void DerivativeFilter::reset() { stamp_.reset(); filtered_ = 0.0; }
std::optional<double> DerivativeFilter::update(double error, double stamp)
{
  if (!std::isfinite(error) || !valid_time(stamp)) { reset(); return std::nullopt; }
  if (stamp_) {
    const double dt = stamp - *stamp_;
    if (dt < config_.min_dt) { return std::nullopt; }
    if (dt <= config_.max_dt) {
      const double raw = (error - error_) / dt;
      const double alpha = config_.tau / (config_.tau + dt);
      const double value = alpha * filtered_ + (1.0 - alpha) * raw;
      if (!std::isfinite(value)) { reset(); return std::nullopt; }
      filtered_ = value;
    } else { filtered_ = 0.0; }
  }
  error_ = error;
  stamp_ = stamp;
  return filtered_;
}
}  // namespace autorace_control
