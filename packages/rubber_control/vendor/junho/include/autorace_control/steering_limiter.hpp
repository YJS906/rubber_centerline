#pragma once
#include <optional>

namespace autorace_control
{
struct SteeringConfig { double angle_limit{0.511}; double max_rate{1.0}; };
class SteeringLimiter
{
public:
  explicit SteeringLimiter(SteeringConfig config = {});
  void configure(SteeringConfig config);
  void reset(double value = 0.0);
  std::optional<double> update(double target, double stamp);
  double value() const { return value_; }
private:
  SteeringConfig config_;
  std::optional<double> stamp_;
  double value_{0.0};
};
}  // namespace autorace_control
