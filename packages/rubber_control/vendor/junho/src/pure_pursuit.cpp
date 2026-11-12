// Copyright 2026 AICASTLE Inc.
// SPDX-License-Identifier: GPL-3.0-or-later
// Adapted from DCAM1/2026_hack_real, commit 2d1a43ef51a3b738cbd9430421e4bb380c39a489.
#include "autorace_control/pure_pursuit.hpp"
#include <algorithm>
#include <cmath>
namespace autorace_control {
bool select_rear_axle_lookahead(
  const std::vector<Point2> & ordered_path,
  double lookahead_distance_m,
  Point2 & target)
{
  if (ordered_path.empty() || !std::isfinite(lookahead_distance_m) ||
    lookahead_distance_m <= 0.0)
  {
    return false;
  }
  const auto finite_point = [](const Point2 & point) {
      return std::isfinite(point.x) &&
             std::isfinite(point.y);
    };
  if (!finite_point(ordered_path.front())) {
    return false;
  }

  const double radius_squared = lookahead_distance_m * lookahead_distance_m;
  const auto norm_squared = [](const Point2 & point) {
      return point.x * point.x +
             point.y * point.y;
    };
  if (norm_squared(ordered_path.front()) >= radius_squared) {
    target = ordered_path.front();
    return true;
  }

  for (std::size_t index = 1U; index < ordered_path.size(); ++index) {
    const Point2 & previous = ordered_path[index - 1U];
    const Point2 & current = ordered_path[index];
    if (!finite_point(current)) {
      return false;
    }
    if (norm_squared(current) < radius_squared) {
      continue;
    }

    const double delta_forward = current.x - previous.x;
    const double delta_left = current.y - previous.y;
    const double a = delta_forward * delta_forward + delta_left * delta_left;
    const double b = 2.0 * (
      previous.x * delta_forward +
      previous.y * delta_left);
    const double c = norm_squared(previous) - radius_squared;
    double interpolation = 1.0;
    const double discriminant = b * b - 4.0 * a * c;
    if (a > 1.0e-12 && discriminant >= 0.0) {
      const double root = std::sqrt(std::max(0.0, discriminant));
      const double first = (-b - root) / (2.0 * a);
      const double second = (-b + root) / (2.0 * a);
      if (second >= 0.0 && second <= 1.0) {
        interpolation = second;
      } else if (first >= 0.0 && first <= 1.0) {
        interpolation = first;
      }
    }
    interpolation = std::clamp(interpolation, 0.0, 1.0);
    target = {
      previous.x + interpolation * delta_forward,
      previous.y + interpolation * delta_left,
    };
    return true;
  }

  target = ordered_path.back();
  return finite_point(target);
}


std::optional<PathTarget> pure_pursuit_target(const std::vector<Point2> & points, double radius)
{
  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) { return std::nullopt; }
  }
  Point2 target;
  if (!select_rear_axle_lookahead(points, radius, target) || target.x <= 0.0) {
    return std::nullopt;
  }
  return PathTarget{target, std::abs(std::hypot(target.x, target.y) - radius) > 1e-6};
}
std::optional<double> pure_pursuit_steering(Point2 target, double wheelbase)
{
  const double distance_squared = target.x * target.x + target.y * target.y;
  if (!std::isfinite(distance_squared) || distance_squared < 0.01 || target.x <= 0.0 ||
    !std::isfinite(wheelbase) || wheelbase <= 0.0) { return std::nullopt; }
  const double steering = std::atan2(2.0 * wheelbase * target.y, distance_squared);
  return std::isfinite(steering) ? std::optional<double>(steering) : std::nullopt;
}
}  // namespace autorace_control
