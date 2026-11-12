#pragma once
#include "autorace_control/derivative_filter.hpp"
#include "autorace_control/steering_limiter.hpp"

namespace autorace_control
{
struct PdConfig
{
  double kp{0.8}; double kd{0.05};
  DerivativeConfig derivative;
  SteeringConfig steering;
};
class PdController
{
public:
  explicit PdController(PdConfig config = {});
  void configure(PdConfig config);
  bool observe(double error, double stamp);
  void reset_derivative() { derivative_.reset(); }
  void hold(bool reset_derivative = true);
  void reset();
  std::optional<double> command(double stamp);
  double derivative() const { return derivative_.value(); }
  double steering() const { return limiter_.value(); }
private:
  PdConfig config_;
  DerivativeFilter derivative_;
  SteeringLimiter limiter_;
  std::optional<double> target_;
  std::optional<double> error_;
};
}  // namespace autorace_control
