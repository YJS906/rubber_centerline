#include "core.hpp"
namespace rubber {
static Path move(const Path &p, const Pose &from, const Pose &to) {
  Path out;
  for (auto &v : p)
    out.push_back(inverse(transform(v, from), to));
  return out;
}
void Selection::reset() {
  selection_.reset();
  anchor_.reset();
  reference_.clear();
  pending_.clear();
  pending_pose_.reset();
  previous_stamp_.reset();
  width_.reset();
  stable_ = 0;
  curvature_ = 0;
  active_ = false;
}
double Selection::radius() const {
  return number(cfg_["supervisor"], "test_footprint_radius_m") +
         number(cfg_["supervisor"], "clearance_margin_m");
}
Path Selection::prepare(int64_t stamp, const Pose &pose, const Scan &scan,
                        const std::string &status) {
  stamp_ = stamp;
  pose_ = pose;
  scan_ = scan;
  dt_ = previous_stamp_ ? (stamp - *previous_stamp_) * 1e-9 : 0;
  bool fault = status == "no_pose" || status == "motion_jump" || status == "time_reset";
  if (fault || (previous_stamp_ && (dt_ <= 0 || dt_ > .3))) {
    reset();
    if (fault)
      pose_.reset();
    dt_ = 0;
  }
  previous_stamp_ = stamp;
  reference_.clear();
  if (!pending_.empty() && pending_pose_ && pose_)
    pending_ = move(pending_, *pending_pose_, *pose_);
  if (selection_ && pose_ &&
      (stamp - selection_->stamp) * 1e-9 <= number(cfg_["trajectory"], "reference_max_age_s")) {
    auto projected = project(move(selection_->path, selection_->pose, *pose_), V::Zero());
    if (projected.path.size() >= 2 &&
        projected.offset <= number(cfg_["trajectory"], "reference_start_distance_m") &&
        evidence(scan_, clip(projected.path, .8), radius()) != "obstacle")
      reference_ = projected.path;
  }
  return reference_;
}
Path Selection::recover(const Path &xy, const std::map<uint32_t, double> &priors,
                        std::string &source) {
  auto c = cfg_["recovery"];
  if (!pose_)
    return {};
  if (c["hold_enabled"].as<bool>() && anchor_ &&
      (stamp_ - anchor_->stamp) * 1e-9 <= number(c, "max_hold_s") &&
      (pose_->head<2>() - anchor_->pose.head<2>()).norm() <= number(c, "max_hold_travel_m")) {
    auto p = project(move(anchor_->path, anchor_->pose, *pose_), V::Zero());
    if (p.offset <= number(cfg_["supervisor"], "max_start_offset_m") &&
        length(p.path) >= number(c, "min_remaining_m") &&
        evidence(scan_, p.path, radius()) == "clear") {
      source = "HELD";
      return p.path;
    }
  }
  if (c["one_side_enabled"].as<bool>() && width_ &&
      (stamp_ - width_->stamp) * 1e-9 <= number(c, "max_one_side_s"))
    for (int sign : {1, -1}) {
      std::vector<size_t> chosen;
      size_t other = 0;
      for (size_t i = 0; i < xy.size(); ++i) {
        auto it = priors.find(i);
        double value = it == priors.end() ? 0 : it->second * sign;
        if (value >= number(c, "min_side_confidence"))
          chosen.push_back(i);
        if (value <= -number(c, "min_side_confidence"))
          ++other;
      }
      if (chosen.size() < 3 || other >= 2)
        continue;
      auto old = move(sign == 1 ? width_->left : width_->right, width_->pose, *pose_);
      std::stable_sort(chosen.begin(), chosen.end(), [&](size_t a, size_t b) {
        return project(old, xy[a]).progress < project(old, xy[b]).progress;
      });
      Path boundary, delta;
      for (auto i : chosen)
        boundary.push_back(xy[i]);
      bool valid = true;
      for (size_t i = 1; i < boundary.size(); ++i) {
        delta.push_back(boundary[i] - boundary[i - 1]);
        double gap = delta.back().norm();
        if (gap < .02 || gap > number(cfg_["boundary_constraints"], "max_gap_m"))
          valid = false;
        if (delta.size() > 1 &&
            std::abs(angle(std::atan2(delta.back().y(), delta.back().x()) -
                           std::atan2(delta[delta.size() - 2].y(), delta[delta.size() - 2].x()))) >
                number(cfg_["boundary_constraints"], "max_turn_rad"))
          valid = false;
      }
      if (!valid)
        continue;
      Path path;
      for (size_t i = 0; i < boundary.size(); ++i) {
        V d = i == 0 ? delta.front()
                     : (i == boundary.size() - 1 ? delta.back() : V(delta[i - 1] + delta[i]));
        V normal(-d.y(), d.x());
        path.push_back(boundary[i] - sign * width_->width / 2 * normal / std::max(d.norm(), 1e-9));
      }
      auto p = project(path, V::Zero());
      auto agreement = difference(reference_, p.path);
      if (p.offset <= number(cfg_["supervisor"], "max_start_offset_m") &&
          length(p.path) >= number(c, "min_remaining_m") && agreement &&
          (*agreement)[0] <= number(c, "max_inferred_deviation_m") &&
          evidence(scan_, p.path, radius()) == "clear") {
        source = "ONE_SIDED";
        return p.path;
      }
    }
  return {};
}
void Selection::finish(const Result &result, const Path &xy,
                       const std::map<uint32_t, double> &priors, double heading) {
  auto c = cfg_["supervisor"];
  Path path = result.path;
  std::string source = path.size() >= 2 ? "CURRENT" : "NONE";
  if (path.size() < 2)
    path = recover(xy, priors, source);
  auto projection = project(path, V::Zero());
  path = projection.path;
  double available = length(path);
  auto visible = evidence(scan_, path, radius());
  auto geo = geometry(path);
  auto change = difference(reference_, path);
  bool abrupt = change && ((*change)[0] > number(c, "switch_position_m") ||
                           (*change)[1] > number(c, "switch_heading_rad") ||
                           (*change)[2] > number(c, "switch_curvature_m_inv"));
  auto pending = difference(pending_, path);
  if (pending && (*pending)[0] <= number(c, "stable_position_m") &&
      (*pending)[1] <= number(c, "stable_heading_rad"))
    ++stable_;
  else
    stable_ = 1;
  pending_ = path.size() >= 2 ? path : Path{};
  pending_pose_ = pose_;
  double delta = number(c, "max_curvature_rate_m_inv_s") * std::clamp(dt_, 0., .3);
  curvature_ += std::clamp(geo[1] - curvature_, -delta, delta);
  bool settling = std::abs(geo[1] - curvature_) > number(c, "curvature_settle_tolerance");
  bool reacquire = false;
  if (path.size() >= 2 && ((!active_ && stable_ < c["reacquire_frames"].as<int>()) || abrupt || settling)) {
    reacquire = true;
    if (stable_ >= c["reacquire_frames"].as<int>() && !settling) {
      reacquire = false;
    }
  }
  // This state controls history caching, not an actuator stop/speed policy.
  active_ = path.size() >= 2 && !reacquire;
  if (source == "CURRENT" && pose_ && visible != "obstacle" && available >= .12 &&
      (!abrupt || stable_ >= c["reacquire_frames"].as<int>()))
    selection_ = Anchor{path, *pose_, stamp_};
  if (source == "CURRENT" && active_ && pose_) {
    anchor_ = Anchor{path, *pose_, stamp_};
    if (result.left.size() >= 2 && result.right.size() >= 2 && !result.gates.empty()) {
      std::vector<double> widths;
      std::optional<V> previous;
      for (auto gate : result.gates) {
        V mid = (xy[gate[0]] + xy[gate[1]]) / 2;
        V d = previous ? V(mid - *previous) : V(std::cos(heading), std::sin(heading));
        V cross = xy[gate[1]] - xy[gate[0]];
        widths.push_back(std::abs(d.x() * cross.y() - d.y() * cross.x()) /
                         std::max(d.norm(), 1e-9));
        previous = mid;
      }
      double mean = std::accumulate(widths.begin(), widths.end(), 0.) / widths.size(), var = 0;
      for (double w : widths)
        var += (w - mean) * (w - mean);
      std::sort(widths.begin(), widths.end());
      double median = (widths[(widths.size() - 1) / 2] + widths[widths.size() / 2]) / 2;
      if (std::sqrt(var / widths.size()) < number(cfg_["recovery"], "max_width_std_m"))
        width_ = Width{result.left, result.right, median, *pose_, stamp_};
    }
  }
}
} // namespace rubber
