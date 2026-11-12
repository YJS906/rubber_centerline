#include "core.hpp"
namespace rubber {
Path detect(const Scan &s, const YAML::Node &c) {
  return detect(s, c, nullptr);
}
Path detect(const Scan &s, const YAML::Node &c, std::vector<Path> *clusters) {
  if (clusters)
    clusters->clear();
  Path p(s.ranges.size(), V::Zero());
  std::vector<std::vector<size_t>> groups;
  std::vector<size_t> group;
  auto close = [&](size_t i, size_t j, size_t gap) {
    return gap <= c["max_missing_rays"].as<size_t>() + 1 &&
           (p[i] - p[j]).norm() <=
               std::min(number(c, "cluster_max_gap"),
                        number(c, "cluster_base") + number(c, "cluster_angle_scale") *
                                                        std::min(s.ranges[i], s.ranges[j]) *
                                                        std::abs(s.angle_increment) * gap);
  };
  for (size_t i = 0; i < s.ranges.size(); ++i) {
    double r = s.ranges[i];
    if (!std::isfinite(r) || r < std::max(s.range_min, number(c, "min_range")) ||
        r > std::min(s.range_max, number(c, "max_range")))
      continue;
    double a = s.angle_min + i * s.angle_increment;
    p[i] = V(r * std::cos(a), r * std::sin(a));
    if (!group.empty() && !close(i, group.back(), i - group.back())) {
      groups.push_back(std::move(group));
      group.clear();
    }
    group.push_back(i);
  }
  if (!group.empty())
    groups.push_back(std::move(group));
  if (groups.size() > 1 &&
      std::abs(std::abs(s.angle_increment) * s.ranges.size() - 2 * M_PI) < .03) {
    auto &first = groups.front();
    auto &last = groups.back();
    if (close(first.front(), last.back(), first.front() + s.ranges.size() - last.back())) {
      auto merged = last;
      merged.insert(merged.end(), first.begin(), first.end());
      first = std::move(merged);
      groups.pop_back();
    }
  }
  Path out;
  for (const auto &g : groups) {
    V center = V::Zero();
    for (auto i : g)
      center += p[i];
    center /= g.size();
    if (center.x() < c["roi_x"][0].as<double>() || center.x() > c["roi_x"][1].as<double>() ||
        center.y() < c["roi_y"][0].as<double>() || center.y() > c["roi_y"][1].as<double>() ||
        g.size() < c["min_points"].as<size_t>() || g.size() > c["max_points"].as<size_t>())
      continue;
    double diameter = 0, rmin = INFINITY, rmax = 0;
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
    for (auto i : g) {
      rmin = std::min(rmin, s.ranges[i]);
      rmax = std::max(rmax, s.ranges[i]);
      V d = p[i] - center;
      covariance += d * d.transpose();
      for (auto j : g)
        diameter = std::max(diameter, (p[i] - p[j]).norm());
    }
    if (diameter < number(c, "min_diameter") || diameter > number(c, "max_diameter") ||
        rmax - rmin > number(c, "max_radial_depth"))
      continue;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen(covariance / g.size());
    double thickness = std::sqrt(std::max(0., eigen.eigenvalues()[0]));
    if (diameter > number(c, "line_reject_length") && thickness < number(c, "line_max_thickness"))
      continue;
    out.push_back(center + center / std::max(center.norm(), 1e-9) * number(c, "nominal_radius"));
    if (clusters) {
      Path cluster;
      cluster.reserve(g.size());
      for (auto i : g)
        cluster.push_back(p[i]);
      clusters->push_back(std::move(cluster));
    }
  }
  return out;
}
double length(const Path &p) {
  double s = 0;
  for (size_t i = 1; i < p.size(); ++i)
    s += (p[i] - p[i - 1]).norm();
  return s;
}
Path resample(const Path &p, double step) {
  if (p.size() < 2)
    return p;
  Path q{p[0]};
  std::vector<double> s{0};
  double sum = 0;
  for (size_t i = 1; i < p.size(); ++i) {
    double d = (p[i] - p[i - 1]).norm();
    sum += d;
    if (d > 1e-8) {
      q.push_back(p[i]);
      s.push_back(sum);
    }
  }
  if (q.size() < 2)
    return q;
  Path out;
  size_t j = 1;
  for (size_t i = 0; i * step < s.back(); ++i) {
    double t = i * step;
    while (j + 1 < s.size() && s[j] < t)
      ++j;
    out.push_back(q[j - 1] + (q[j] - q[j - 1]) * ((t - s[j - 1]) / (s[j] - s[j - 1])));
  }
  out.push_back(q.back());
  return out;
}
Projection project(const Path &p, const V &position) {
  Projection out;
  if (p.size() < 2)
    return out;
  size_t best = 0;
  V foot;
  double sum = 0;
  for (size_t i = 0; i + 1 < p.size(); ++i) {
    V d = p[i + 1] - p[i];
    double t = std::clamp((position - p[i]).dot(d) / std::max(d.squaredNorm(), 1e-12), 0., 1.);
    V f = p[i] + t * d;
    double distance = (f - position).norm();
    if (distance < out.offset) {
      out.offset = distance;
      out.progress = sum + t * d.norm();
      best = i;
      foot = f;
    }
    sum += d.norm();
  }
  out.path.push_back(foot);
  out.path.insert(out.path.end(), p.begin() + best + 1, p.end());
  return out;
}
Path clip(const Path &path, double distance) {
  auto p = resample(path, .05);
  if (p.size() < 2 || length(p) <= distance)
    return p;
  Path out{p[0]};
  double sum = 0;
  for (size_t i = 1; i < p.size(); ++i) {
    double d = (p[i] - p[i - 1]).norm();
    if (sum + d >= distance) {
      out.push_back(p[i - 1] + (p[i] - p[i - 1]) * ((distance - sum) / d));
      break;
    }
    sum += d;
    out.push_back(p[i]);
  }
  return out;
}
static double median(std::vector<double> v) {
  if (v.empty())
    return 0;
  std::sort(v.begin(), v.end());
  size_t n = v.size();
  return (v[(n - 1) / 2] + v[n / 2]) / 2;
}
std::array<double, 3> geometry(const Path &path) {
  auto p = resample(path, .12);
  if (p.size() < 2)
    return {0, 0, 0};
  std::vector<double> h, d, k;
  double maximum = 0;
  for (size_t i = 1; i < p.size(); ++i) {
    V v = p[i] - p[i - 1];
    double a = std::atan2(v.y(), v.x());
    if (!h.empty())
      a = h.back() + angle(a - h.back());
    h.push_back(a);
    d.push_back(v.norm());
  }
  for (size_t i = 1; i < h.size(); ++i) {
    double v = (h[i] - h[i - 1]) / std::max(.05, (d[i] + d[i - 1]) / 2);
    maximum = std::max(maximum, std::abs(v));
    if (k.size() < 3)
      k.push_back(v);
  }
  return {h[0], median(k), maximum};
}
std::optional<std::array<double, 3>> difference(const Path &x, const Path &y) {
  auto a = project(x, V::Zero()).path, b = project(y, V::Zero()).path;
  double extent = std::min({length(a), length(b), .8});
  if (extent < .12)
    return {};
  auto aa = resample(clip(a, extent)), bb = resample(clip(b, extent));
  size_t n = std::min(aa.size(), bb.size());
  double sum = 0;
  for (size_t i = 0; i < n; ++i)
    sum += (aa[i] - bb[i]).norm();
  auto ga = geometry(a), gb = geometry(b);
  return std::array<double, 3>{sum / n, std::abs(angle(ga[0] - gb[0])), std::abs(ga[1] - gb[1])};
}
std::string evidence(const Scan &s, const Path &path, double radius) {
  auto p = resample(path, .06);
  if (p.size() < 2)
    return "short";
  if (s.ranges.empty() || s.angle_increment == 0)
    return "unknown";
  auto valid = [&](double r) {
    return std::isfinite(r) && r >= s.range_min && r <= s.range_max && r > 0;
  };
  for (size_t i = 0; i < s.ranges.size(); ++i)
    if (valid(s.ranges[i])) {
      double a = s.angle_min + i * s.angle_increment;
      V q(s.ranges[i] * std::cos(a), s.ranges[i] * std::sin(a));
      for (const auto &center : p)
        if ((q - center).norm() <= radius)
          return "obstacle";
    }
  double end = s.angle_min + (s.ranges.size() - 1) * s.angle_increment;
  for (const auto &center : p) {
    double distance = center.norm();
    if (distance <= radius)
      continue;
    double a = std::atan2(center.y(), center.x()),
           half = std::asin(std::min(1., radius / distance));
    if (a - half < std::min(s.angle_min, end) || a + half > std::max(s.angle_min, end))
      return "unknown";
    bool selected = false;
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      double offset = s.angle_min + i * s.angle_increment - a;
      if (std::abs(offset) > half + std::abs(s.angle_increment) / 2)
        continue;
      selected = true;
      if (!valid(s.ranges[i]))
        return "unknown";
      double v = distance * std::sin(offset);
      double far = distance * std::cos(offset) + std::sqrt(std::max(0., radius * radius - v * v));
      if (s.ranges[i] < far + .01)
        return "unknown";
    }
    if (!selected)
      return "unknown";
  }
  return "clear";
}
} // namespace rubber
