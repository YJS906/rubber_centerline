#pragma once
#include <optional>
#include <vector>

namespace autorace_control
{
struct Point2 { double x; double y; };
struct PathTarget { Point2 point; bool used_fallback; };
// First forward circle intersection in path order; bounded endpoint fallback if absent.
std::optional<PathTarget> radial_path_target(
  const std::vector<Point2> & points, double radius, double fallback_max_x = 1.0);
bool covers_lookahead(const std::vector<Point2> & points, double x);
class LaneAdapter
{
public:
  explicit LaneAdapter(double lookahead_x = 0.5, double fallback_max_x = 1.0);
  void configure(double lookahead_x, double fallback_max_x = 1.0);
  std::optional<PathTarget> target(const std::vector<Point2> & points) const;
  std::optional<double> error(const std::vector<Point2> & points) const;
private:
  double lookahead_x_, fallback_max_x_;
};
}  // namespace autorace_control
