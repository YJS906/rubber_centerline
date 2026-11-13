#include "core.hpp"
#include "boundary_constraints.hpp"
#include "modules/DelaunayTri.hpp"
#include "modules/WayComputer.hpp"
#include "trajectory_cost.hpp"
namespace rubber {
Result Core::plan(const Path &xy, const std::map<uint32_t, double> &priors, const Path &reference) {
  const auto &cfg = cfg_.urinay;
  std::vector<::Node> nodes;
  for (size_t i = 0; i < xy.size(); ++i) {
    V v = Eigen::Rotation2Dd(-heading_) * xy[i];
    nodes.emplace_back(v.x(), v.y(), v.x(), v.y(), i);
  }
  auto triangles = DelaunayTri::compute(nodes);
  WayComputer computer(cfg.way);
  const auto &options = cfg.trajectory;
  TrajectoryWeights weights{
      options.progress_weight,    options.heuristic_weight,
      options.start_weight,       options.lateral_weight,
      options.heading_weight,     options.curvature_weight,
      options.progress_horizon_m, options.comparison_horizon_m};
  std::vector<Point> previous;
  for (auto &v : reference) {
    V q = Eigen::Rotation2Dd(-heading_) * v;
    previous.emplace_back(q.x(), q.y());
  }
  TrajectoryCost trajectory(weights, previous);
  computer.traceCost = [&](const Trace &t) { return trajectory(t); };
  computer.beamWidth = options.beam_width;
  const auto &guard = cfg.boundary_constraints;
  BoundaryLimits limits{guard.max_gap_m,
                        guard.max_turn_rad,
                        guard.max_heading_error_rad,
                        guard.min_width_m,
                        guard.max_width_m,
                        guard.max_width_ratio,
                        guard.prior_weight};
  limits.overlap_group_distance = guard.overlap_group_distance_m;
  std::map<uint32_t, uint32_t> groups;
  if (guard.overlap_grouping) {
    std::vector<size_t> parent(xy.size());
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](size_t i) {
      while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
      }
      return i;
    };
    double diameter = guard.overlap_group_diameter;
    for (size_t i = 0; i < xy.size(); ++i)
      for (size_t j = i + 1; j < xy.size(); ++j)
        if ((xy[i] - xy[j]).norm() <= diameter + 1e-9) {
          auto a = root(i), b = root(j);
          if (a != b)
            parent[b] = a;
        }
    std::map<size_t, uint32_t> minimum;
    for (size_t i = 0; i < xy.size(); ++i) {
      auto r = root(i);
      if (!minimum.count(r))
        minimum[r] = i;
      else
        minimum[r] = std::min(minimum[r], uint32_t(i));
    }
    for (size_t i = 0; i < xy.size(); ++i)
      groups[i] = minimum[root(i)];
  }
  BoundaryConstraints constraints(limits, priors, groups, {});
  computer.candidateCost = [&](const Trace *t, const Edge &e) { return constraints.cost(t, e); };
  computer.setLocalFrame();
  computer.update(triangles);
  auto bounds = constraints.check(&computer.getTrace());
  if (!bounds.reason.empty())
    throw std::runtime_error("invalid final boundary: " + bounds.reason);
  Result out;
  for (auto &v : computer.getPath())
    out.path.push_back(Eigen::Rotation2Dd(heading_) * V(v.x, v.y));
  for (auto &v : bounds.left) {
    out.left.push_back(Eigen::Rotation2Dd(heading_) * V(v.x(), v.y()));
    out.left_ids.push_back(v.id);
  }
  for (auto &v : bounds.right) {
    out.right.push_back(Eigen::Rotation2Dd(heading_) * V(v.x(), v.y()));
    out.right_ids.push_back(v.id);
  }
  for (Trace t = computer.getTrace(); !t.empty(); t = t.before())
    out.gates.push_back({t.edge().n0.id, t.edge().n1.id});
  std::reverse(out.gates.begin(), out.gates.end());
  std::set<uint32_t> left_groups, right_groups;
  for (auto i : out.left_ids)
    if (groups.count(i))
      left_groups.insert(groups[i]);
  for (auto i : out.right_ids)
    if (groups.count(i))
      right_groups.insert(groups[i]);
  for (auto g : left_groups)
    if (right_groups.count(g))
      throw std::runtime_error("Overlap component assigned to both boundaries");
  if (out.path.size() < 2)
    out.reason = computer.triangleCount == 0 ? "no_retained_triangles"
                                             : "search_returned_fewer_than_two_midpoints";
  if (computer.relaxationUsed)
    out.reason += (out.reason.empty() ? "" : ";") + std::string("search_relaxation_used");
  return out;
}
Result Core::process(const Scan &scan, int64_t stamp, const Pose &pose) {
  const auto &gate = cfg_.detector.arc_gate;
  arc_evidence_.clear();
  arc_count_ = 0;
  if (gate.enabled) {
    std::vector<Path> clusters;
    detections_ = detect(scan, cfg_.detector, &clusters);
    for (const auto &cluster : clusters) {
      arc_evidence_.push_back(check_arc(cluster, gate));
      arc_count_ += arc_evidence_.back().passed;
    }
    if (arc_count_ < gate.min_cones) {
      // No latch, timeout, or cached-path fallback: the current scan alone permits planning.
      memory_.reset();
      selection_.reset();
      Result blocked;
      blocked.reason = "arc_gate_insufficient_cones";
      return blocked;
    }
  } else {
    detections_ = detect(scan, cfg_.detector);
  }
  // The original full detection set, not the arc-pass subset, enters the planner.
  auto priors = memory_.observe(detections_, stamp, pose);
  auto reference = selection_.prepare(stamp, pose, scan, memory_.status);
  Result out;
  if (detections_.size() < 3)
    out.reason = "fewer_than_three_cones";
  else {
    Eigen::MatrixXd centered(detections_.size(), 2);
    V mean = V::Zero();
    for (auto &p : detections_)
      mean += p;
    mean /= detections_.size();
    for (size_t i = 0; i < detections_.size(); ++i)
      centered.row(i) = (detections_[i] - mean).transpose();
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(centered);
    if (svd.singularValues()[1] <= 1e-6)
      out.reason = "collinear_cones";
    else
      try {
        out = plan(detections_, priors, reference);
      } catch (const std::exception &e) {
        out.reason = std::string("RuntimeError: ") + e.what();
      }
  }
  memory_.commit(out);
  selection_.finish(out, detections_, priors, heading_);
  if (out.path.size() < 2) {
    out.path.clear();
    auto reason = out.reason.substr(0, out.reason.find(';'));
    if (reason == "fewer_than_three_cones" || reason == "collinear_cones" ||
        reason == "no_retained_triangles" || reason == "search_returned_fewer_than_two_midpoints")
      out.reason = "no_cached_path";
  }
  return out;
}
} // namespace rubber
