#include "autorace_control/pd_controller.hpp"
#include <cmath>
#include <stdexcept>

namespace autorace_control
{
PdController::PdController(PdConfig config) { configure(config); }
void PdController::configure(PdConfig config)
{
  if (!std::isfinite(config.kp) || !std::isfinite(config.kd) || config.kp < 0 || config.kd < 0)
  { throw std::invalid_argument("PD gains must be finite and nonnegative"); }
  DerivativeFilter check_derivative(config.derivative);
  SteeringLimiter check_steering(config.steering);
  config_ = config;
  derivative_.configure(config.derivative);
  limiter_.configure(config.steering);
  // Keep the limited candidate until the next new lane sample after retuning.
  if (target_) { target_ = limiter_.value(); }
}
bool PdController::observe(double error, double stamp)
{
  const auto d = derivative_.update(error, stamp);
  if (!d) { return false; }
  const double target = config_.kp * error + config_.kd * *d;
  if (!std::isfinite(target)) { derivative_.reset(); return false; }
  error_ = error;
  target_ = target;
  return true;
}
void PdController::hold(bool reset_derivative)
{
  if (target_) { target_ = limiter_.value(); }
  if (reset_derivative) { derivative_.reset(); }
}
void PdController::reset()
{
  derivative_.reset(); limiter_.reset(); target_.reset(); error_.reset();
}
std::optional<double> PdController::command(double stamp)
{
  return target_ ? limiter_.update(*target_, stamp) : std::nullopt;
}
}  // namespace autorace_control
