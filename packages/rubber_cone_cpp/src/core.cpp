#include "core.hpp"
#include "boundary_constraints.hpp"
#include "modules/DelaunayTri.hpp"
#include "modules/WayComputer.hpp"
#include "trajectory_cost.hpp"
namespace rubber {
void Core::validate() {
  if (!std::isfinite(heading_))
    throw std::invalid_argument("Invalid heading_rad");
  auto c = cfg_["urinay"];
  for (const auto *section :
       {"boundary_constraints", "temporal", "trajectory", "recovery", "supervisor"})
    for (auto item : c[section]) {
      auto key = item.first.as<std::string>();
      auto value = item.second.as<std::string>();
      if (value == "true" || value == "false")
        continue;
      double d = item.second.as<double>();
      if (!std::isfinite(d) || d < 0 || (d == 0 && key != "prior_weight"))
        throw std::invalid_argument("Invalid " + std::string(section) + "." + key);
    }
  for (const auto *section : {"temporal", "trajectory", "boundary_constraints"})
    if (!c[section]["enabled"].as<bool>())
      throw std::invalid_argument("Native real_best_rubber requires enabled " +
                                  std::string(section));
  auto b = c["boundary_constraints"];
  if (number(b, "min_width_m") >= number(b, "max_width_m") || number(b, "max_width_ratio") < 1 ||
      c["trajectory"]["beam_width"].as<int>() > 128)
    throw std::invalid_argument("Invalid width/beam bounds");
  for (const auto *section : {"tracking", "path_hold", "offset_recovery"})
    if (c[section] && c[section]["enabled"].as<bool>())
      throw std::invalid_argument("Unsupported profile option: " + std::string(section));
  auto d = cfg_["detector"];
  if (d["arc_filter"] && d["arc_filter"]["enabled"].as<bool>())
    throw std::invalid_argument("Native real_best_rubber uses centroid detector");
  if (d["arc_gate"] && d["arc_gate"]["enabled"].as<bool>())
    validate_arc_gate(d["arc_gate"]);
}
Result Core::plan(const Path &xy, const std::map<uint32_t, double> &priors, const Path &reference) {
  auto cfg = cfg_["urinay"];
  Params::WayComputer p{};
#define SET(field) p.field = cfg[#field].as<decltype(p.field)>()
  SET(max_triangle_edge_len);
  SET(min_triangle_angle);
  SET(failsafe_max_way_horizon_size);
  SET(general_failsafe);
  SET(general_failsafe_safetyFactor);
#undef SET
#define SET(field) p.search.field = cfg[#field].as<decltype(p.search.field)>()
  SET(max_way_horizon_size);
  SET(tree_search_max_height);
  SET(overnext_midpoint_angle);
  SET(search_radius);
  SET(max_angle_diff);
  SET(min_track_width);
  SET(max_search_options);
  SET(max_next_heuristic);
  SET(heur_dist_weight);
  SET(heur_track_width_diff_weight);
  SET(allow_intersection);
  SET(min_dist_between_midpoints);
#undef SET
  p.trace.max_dist_loop_closure = 0;
  p.trace.max_angle_diff_loop_closure = 0;
  p.trace.vital_num_midpoints = 3;
  std::vector<::Node> nodes;
  for (size_t i = 0; i < xy.size(); ++i) {
    V v = Eigen::Rotation2Dd(-heading_) * xy[i];
    nodes.emplace_back(v.x(), v.y(), v.x(), v.y(), i);
  }
  auto triangles = DelaunayTri::compute(nodes);
  WayComputer computer(p);
  auto options = cfg["trajectory"];
  TrajectoryWeights weights{
      number(options, "progress_weight"),    number(options, "heuristic_weight"),
      number(options, "start_weight"),       number(options, "lateral_weight"),
      number(options, "heading_weight"),     number(options, "curvature_weight"),
      number(options, "progress_horizon_m"), number(options, "comparison_horizon_m")};
  std::vector<Point> previous;
  for (auto &v : reference) {
    V q = Eigen::Rotation2Dd(-heading_) * v;
    previous.emplace_back(q.x(), q.y());
  }
  TrajectoryCost trajectory(weights, previous);
  computer.traceCost = [&](const Trace &t) { return trajectory(t); };
  computer.beamWidth = options["beam_width"].as<size_t>();
  auto guard = cfg["boundary_constraints"];
  BoundaryLimits limits{number(guard, "max_gap_m"),
                        number(guard, "max_turn_rad"),
                        number(guard, "max_heading_error_rad"),
                        number(guard, "min_width_m"),
                        number(guard, "max_width_m"),
                        number(guard, "max_width_ratio"),
                        number(guard, "prior_weight")};
  if (guard["overlap_group_distance_m"])
    limits.overlap_group_distance = number(guard, "overlap_group_distance_m");
  std::map<uint32_t, uint32_t> groups;
  if (guard["overlap_grouping"].as<bool>()) {
    std::vector<size_t> parent(xy.size());
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](size_t i) {
      while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
      }
      return i;
    };
    double diameter = guard["overlap_group_distance_m"] ? number(guard, "overlap_group_distance_m")
                                                        : number(guard, "max_gap_m");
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
  auto gate = cfg_["detector"]["arc_gate"];
  arc_evidence_.clear();
  arc_count_ = 0;
  if (gate && gate["enabled"].as<bool>()) {
    std::vector<Path> clusters;
    detections_ = detect(scan, cfg_["detector"], &clusters);
    for (const auto &cluster : clusters) {
      arc_evidence_.push_back(check_arc(cluster, gate));
      arc_count_ += arc_evidence_.back().passed;
    }
    if (arc_count_ < gate["min_cones"].as<size_t>()) {
      // No latch, timeout, or cached-path fallback: the current scan alone permits planning.
      memory_.reset();
      selection_.reset();
      Result blocked;
      blocked.reason = "arc_gate_insufficient_cones";
      return blocked;
    }
  } else {
    detections_ = detect(scan, cfg_["detector"]);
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
