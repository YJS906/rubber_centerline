#include "autorace_control/lane_adapter.hpp"
#include <cmath>
#include <algorithm>
#include <limits>
#include <stdexcept>

namespace autorace_control
{
std::optional<PathTarget> radial_path_target(
  const std::vector<Point2> & points, double radius, double fallback_max_x)
{
  if (!std::isfinite(radius) || radius <= 0.0 ||
    !std::isfinite(fallback_max_x) || fallback_max_x <= 0.0) { return std::nullopt; }
  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) { return std::nullopt; }
  }
  const double rr = radius * radius;
  if (!std::isfinite(rr)) { return std::nullopt; }
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & a = points[i];
    if (a.x > 0 && std::abs(std::hypot(a.x, a.y) - radius) < 1e-9) {
      return PathTarget{a, false};
    }
    if (i + 1 == points.size()) { continue; }
    const auto & b = points[i + 1];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double aa = dx * dx + dy * dy;
    if (aa < 1e-12) { continue; }
    const double bb = 2 * (a.x * dx + a.y * dy);
    const double cc = a.x * a.x + a.y * a.y - rr;
    const double disc = bb * bb - 4 * aa * cc;
    if (!std::isfinite(disc) || disc < -1e-12) { continue; }
    const double root = std::sqrt(std::max(0.0, disc));
    // Smaller t is encountered first along this ordered segment, including entry crossings.
    for (double t : {(-bb - root) / (2 * aa), (-bb + root) / (2 * aa)}) {
      if (t < -1e-9 || t > 1 + 1e-9) { continue; }
      t = std::clamp(t, 0.0, 1.0);
      const Point2 target{a.x + t * dx, a.y + t * dy};
      if (target.x > 0) { return PathTarget{target, false}; }
    }
  }
  // A short visible path uses its last forward point; a path starting beyond
  // the circle uses its first forward point. Never extrapolate missing geometry.
  std::optional<Point2> endpoint;
  bool starts_inside = false;
  for (const auto & p : points) {
    if (p.x <= 0 || p.x > fallback_max_x) { continue; }
    if (!endpoint) {
      endpoint = p;
      starts_inside = std::hypot(p.x, p.y) < radius;
    } else if (starts_inside) { endpoint = p; }
  }
  return endpoint ? std::optional<PathTarget>(PathTarget{*endpoint, true}) : std::nullopt;
}

bool covers_lookahead(const std::vector<Point2> & points, double x)
{
  for (std::size_t i = 1; i < points.size(); ++i) {
    const auto & a = points[i-1]; const auto & b = points[i];
    if (std::abs(b.x-a.x) > 1e-9 && (x-a.x)*(x-b.x) <= 0) { return true; }
  }
  return false;
}
LaneAdapter::LaneAdapter(double lookahead_x, double fallback_max_x)
{ configure(lookahead_x, fallback_max_x); }
void LaneAdapter::configure(double lookahead_x, double fallback_max_x)
{
  if (!std::isfinite(lookahead_x) || lookahead_x < 0.0) {
    throw std::invalid_argument("lookahead_x must be finite and nonnegative");
  }
  if (!std::isfinite(fallback_max_x) || fallback_max_x <= 0.0) {
    throw std::invalid_argument("fallback_max_x must be finite and positive");
  }
  lookahead_x_ = lookahead_x;
  fallback_max_x_ = fallback_max_x;
}
std::optional<PathTarget> LaneAdapter::target(const std::vector<Point2> & points) const
{
  std::optional<double> crossing;
  std::optional<Point2> nearest;
  double distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) { return std::nullopt; }
    if (p.x >= 0.0 && p.x <= fallback_max_x_ && std::abs(p.x - lookahead_x_) < distance) {
      distance = std::abs(p.x - lookahead_x_);
      nearest = p;
    }
    if (std::abs(p.x-lookahead_x_) < 1e-12) {
      if (crossing && std::abs(*crossing-p.y) > 1e-9) { return std::nullopt; }
      crossing = p.y;
    }
    if (i == 0) { continue; }
    const auto & a = points[i - 1];
    if (std::abs(p.x - a.x) < 1e-12) {
      if (std::abs(p.x - lookahead_x_) < 1e-12 && std::abs(p.y - a.y) > 1e-9) {
        return std::nullopt;  // Ambiguous vertical segment at the reference x.
      }
      continue;
    }
    const double t = (lookahead_x_ - a.x) / (p.x - a.x);
    if (t >= 0.0 && t <= 1.0) {
      const double y = (1.0 - t) * a.y + t * p.y;
      if (!std::isfinite(y) || (crossing && std::abs(*crossing - y) > 1e-9)) {
        return std::nullopt;  // Multiple branches cannot define a unique lateral error.
      }
      crossing = y;
    }
  }
  if (crossing) { return PathTarget{{lookahead_x_, *crossing}, false}; }
  if (nearest) { return PathTarget{*nearest, true}; }
  return std::nullopt;
}
std::optional<double> LaneAdapter::error(const std::vector<Point2> & points) const
{
  const auto selected = target(points);
  return selected ? std::optional<double>(selected->point.y) : std::nullopt;
}
}  // namespace autorace_control
