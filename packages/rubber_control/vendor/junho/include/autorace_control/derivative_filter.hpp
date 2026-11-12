#pragma once
#include <optional>

namespace autorace_control
{
struct DerivativeConfig { double tau{0.1}; double min_dt{0.001}; double max_dt{0.5}; };
class DerivativeFilter
{
public:
  explicit DerivativeFilter(DerivativeConfig config = {});
  void configure(DerivativeConfig config);
  void reset();
  std::optional<double> update(double error, double stamp);
  double value() const { return filtered_; }
private:
  DerivativeConfig config_;
  std::optional<double> stamp_;
  double error_{0.0};
  double filtered_{0.0};
};
}  // namespace autorace_control
