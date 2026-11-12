#include "core.hpp"
namespace rubber {
// Rectangular minimum-cost assignment, including one unmatched column per track.
static std::vector<size_t> assignment(const std::vector<std::vector<double>> &a) {
  size_t n = a.size(), m = a[0].size();
  std::vector<double> u(n + 1), v(m + 1);
  std::vector<size_t> p(m + 1), way(m + 1);
  for (size_t i = 1; i <= n; ++i) {
    p[0] = i;
    size_t j0 = 0;
    std::vector<double> minv(m + 1, INFINITY);
    std::vector<bool> used(m + 1, false);
    do {
      used[j0] = true;
      size_t i0 = p[j0], j1 = 0;
      double delta = INFINITY;
      for (size_t j = 1; j <= m; ++j)
        if (!used[j]) {
          double cur = a[i0 - 1][j - 1] - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
      for (size_t j = 0; j <= m; ++j)
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else
          minv[j] -= delta;
      j0 = j1;
    } while (p[j0] != 0);
    do {
      size_t j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0);
  }
  std::vector<size_t> out(n, m);
  for (size_t j = 1; j <= m; ++j)
    if (p[j])
      out[p[j] - 1] = j - 1;
  return out;
}
void SideMemory::reset() {
  tracks_.clear();
  current_.clear();
  next_ = 0;
  stamp_.reset();
  status = "starting";
}
std::map<uint32_t, double> SideMemory::observe(const Path &xy, int64_t stamp, const Pose &pose) {
  current_.clear();
  double dt = stamp_ ? (stamp - *stamp_) * 1e-9 : 0;
  status = "starting";
  if (stamp_) {
    if (dt <= 0 || dt > number(cfg_, "max_pose_gap_s")) {
      reset();
      status = "time_reset";
    } else if ((pose.head<2>() - pose_.head<2>()).norm() >
                   number(cfg_, "max_speed_mps") * dt + number(cfg_, "motion_slack_m") ||
               std::abs(angle(pose.z() - pose_.z())) >
                   number(cfg_, "max_yaw_rate_rps") * dt + number(cfg_, "yaw_slack_rad")) {
      reset();
      status = "motion_jump";
    } else {
      status = "matching";
      for (auto &t : tracks_)
        t->score *= std::exp(-dt / number(cfg_, "score_decay_s"));
    }
  }
  stamp_ = stamp;
  pose_ = pose;
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const auto &t) {
                                 return (stamp - t->stamp) * 1e-9 > number(cfg_, "retention_s");
                               }),
                tracks_.end());
  Path observed;
  for (auto &p : xy)
    observed.push_back(transform(p, pose));
  struct Match {
    size_t i, j;
    double distance;
  };
  std::vector<Match> matches;
  std::set<size_t> used;
  double gate = number(cfg_, "association_distance_m");
  if (!tracks_.empty() && !observed.empty()) {
    std::vector<std::vector<double>> distances(tracks_.size(),
                                               std::vector<double>(observed.size())),
        costs(tracks_.size(), std::vector<double>(observed.size() + tracks_.size(), gate + 1e-6));
    for (size_t i = 0; i < tracks_.size(); ++i)
      for (size_t j = 0; j < observed.size(); ++j) {
        double d = (tracks_[i]->xy - observed[j]).norm();
        distances[i][j] = d;
        costs[i][j] = d <= gate ? d : 1e6;
      }
    auto chosen = assignment(costs);
    for (size_t i = 0; i < chosen.size(); ++i) {
      size_t j = chosen[i];
      if (j >= observed.size() || distances[i][j] > gate)
        continue;
      double alt = INFINITY;
      for (size_t k = 0; k < observed.size(); ++k)
        if (k != j)
          alt = std::min(alt, distances[i][k]);
      for (size_t k = 0; k < tracks_.size(); ++k)
        if (k != i)
          alt = std::min(alt, distances[k][j]);
      if (alt - distances[i][j] < number(cfg_, "ambiguity_margin_m"))
        continue;
      matches.push_back({i, j, distances[i][j]});
      used.insert(j);
    }
  }
  std::vector<double> residuals;
  for (auto &m : matches)
    residuals.push_back(m.distance);
  std::sort(residuals.begin(), residuals.end());
  bool reliable = residuals.size() >= cfg_["min_matches"].as<size_t>() &&
                  (residuals[(residuals.size() - 1) / 2] + residuals[residuals.size() / 2]) / 2 <=
                      number(cfg_, "max_median_residual_m");
  std::map<uint32_t, double> priors;
  for (auto &m : matches) {
    auto t = tracks_[m.i];
    if (reliable && t->hits >= cfg_["min_hits"].as<int>() &&
        std::abs(t->score) >= number(cfg_, "min_score"))
      priors[m.j] = t->score / number(cfg_, "max_score") * (1 - m.distance / gate);
    t->xy = observed[m.j];
    t->stamp = stamp;
    ++t->hits;
    current_[m.j] = t;
  }
  for (size_t j = 0; j < observed.size(); ++j)
    if (!used.count(j)) {
      auto t = std::make_shared<Track>(Track{next_++, observed[j], stamp});
      tracks_.push_back(t);
      current_[j] = t;
    }
  std::stable_sort(tracks_.begin(), tracks_.end(), [](const auto &a, const auto &b) {
    return a->stamp != b->stamp ? a->stamp > b->stamp : std::abs(a->score) > std::abs(b->score);
  });
  if (tracks_.size() > cfg_["max_tracks"].as<size_t>())
    tracks_.resize(cfg_["max_tracks"].as<size_t>());
  std::set<uint64_t> retained;
  for (auto &t : tracks_)
    retained.insert(t->id);
  for (auto i = current_.begin(); i != current_.end();)
    if (!retained.count(i->second->id)) {
      priors.erase(i->first);
      i = current_.erase(i);
    } else
      ++i;
  if (status == "matching")
    status = reliable ? "active" : "uncertain_association";
  return priors;
}
void SideMemory::commit(const Result &r) {
  if (r.path.size() < 2)
    return;
  std::set<uint32_t> left(r.left_ids.begin(), r.left_ids.end()),
      right(r.right_ids.begin(), r.right_ids.end());
  for (auto &[id, t] : current_)
    if (bool(left.count(id)) != bool(right.count(id)))
      t->score = std::clamp(t->score + (left.count(id) ? 1 : -1), -number(cfg_, "max_score"),
                            number(cfg_, "max_score"));
}
} // namespace rubber
