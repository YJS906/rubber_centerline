// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "autorace_control/lane_adapter.hpp"
namespace autorace_control {
// Ordered path and target are expressed in the rear-axle frame, x forward, y left.
std::optional<PathTarget> pure_pursuit_target(const std::vector<Point2> & points, double radius);
std::optional<double> pure_pursuit_steering(Point2 target, double wheelbase);
}
