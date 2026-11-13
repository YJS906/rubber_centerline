// GPL-3.0-only. Native real_best_rubber adapter; see the Python reference modules.
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#include "config.hpp"
namespace rubber {
using V = Eigen::Vector2d;
using Pose = Eigen::Vector3d;
using Path = std::vector<V>;
struct Scan {
  std::vector<double> ranges;
  double angle_min, angle_increment, range_min, range_max;
};
struct Result {
  Path path, left, right;
  std::vector<uint32_t> left_ids, right_ids;
  std::vector<std::array<uint32_t, 2>> gates;
  std::string reason;
};
inline double angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline V transform(const V &p, const Pose &pose) {
  return Eigen::Rotation2Dd(pose.z()) * p + pose.head<2>();
}
inline V inverse(const V &p, const Pose &pose) {
  return Eigen::Rotation2Dd(-pose.z()) * (p - pose.head<2>());
}
Path detect(const Scan &, const DetectorConfig &);
Path detect(const Scan &, const DetectorConfig &, std::vector<Path> *clusters);
struct ArcEvidence {
  size_t points = 0;
  bool passed = false;
  std::string reason;
  V center = V::Zero();
  double radius = 0, rmse = 0, span = 0, min_angle = 0, max_angle = 0;
};
ArcEvidence check_arc(const Path &, const ArcGateConfig &);
Path resample(const Path &, double step = .08);
Path clip(const Path &, double);
double length(const Path &);
struct Projection {
  Path path;
  double offset = INFINITY, progress = 0;
};
Projection project(const Path &, const V &);
std::array<double, 3> geometry(const Path &);
std::optional<std::array<double, 3>> difference(const Path &, const Path &);
std::string evidence(const Scan &, const Path &, double);
struct Track {
  uint64_t id;
  V xy;
  int64_t stamp;
  double score = 0;
  int hits = 1;
};
class SideMemory {
public:
  explicit SideMemory(const TemporalConfig &cfg) : cfg_(cfg) {}
  void reset();
  std::map<uint32_t, double> observe(const Path &, int64_t, const Pose &);
  void commit(const Result &);
  std::string status;

private:
  const TemporalConfig cfg_;
  std::vector<std::shared_ptr<Track>> tracks_;
  std::map<uint32_t, std::shared_ptr<Track>> current_;
  uint64_t next_ = 0;
  std::optional<int64_t> stamp_;
  Pose pose_;
};
struct Anchor {
  Path path;
  Pose pose;
  int64_t stamp;
};
// Retain selection history from PathSupervisor. Diagnostic messages and display geometry are
// omitted.
class Selection {
public:
  explicit Selection(const PlannerConfig &cfg) : cfg_(cfg) {}
  void reset();
  Path prepare(int64_t, const Pose &, const Scan &, const std::string &);
  void finish(const Result &, const Path &, const std::map<uint32_t, double> &, double heading);

private:
  Path recover(const Path &, const std::map<uint32_t, double> &, std::string &source);
  double radius() const;
  const PlannerConfig cfg_;
  std::optional<Anchor> selection_, anchor_;
  Path reference_, pending_;
  std::optional<Pose> pending_pose_, pose_;
  std::optional<int64_t> previous_stamp_;
  int64_t stamp_ = 0;
  double dt_ = 0, curvature_ = 0;
  bool active_ = false;
  int stable_ = 0;
  Scan scan_;
  struct Width {
    Path left, right;
    double width;
    Pose pose;
    int64_t stamp;
  };
  std::optional<Width> width_;
};
class Core {
public:
  explicit Core(const YAML::Node &cfg, double heading = 0)
      : Core(load_config(cfg), heading) {}
  explicit Core(const Config &cfg, double heading = 0)
      : cfg_(cfg), heading_(heading), memory_(cfg_.urinay.temporal),
        selection_(cfg_.urinay) {
    if (!std::isfinite(heading_))
      throw std::invalid_argument("Invalid heading_rad");
  }
  void reset() {
    memory_.reset();
    selection_.reset();
    detections_.clear();
    arc_evidence_.clear();
    arc_count_ = 0;
  }
  Result process(const Scan &, int64_t, const Pose &);
  const Path &detections() const { return detections_; }
  const std::vector<ArcEvidence> &arc_evidence() const { return arc_evidence_; }
  size_t arc_cone_count() const { return arc_count_; }

private:
  Result plan(const Path &, const std::map<uint32_t, double> &, const Path &);
  const Config cfg_;
  double heading_;
  SideMemory memory_;
  Selection selection_;
  Path detections_;
  std::vector<ArcEvidence> arc_evidence_;
  size_t arc_count_ = 0;
};
} // namespace rubber
