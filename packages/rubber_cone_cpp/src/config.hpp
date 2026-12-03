// GPL-3.0-only. Startup-decoded settings; processing code does not retain YAML nodes.
#pragma once
#include <array>
#include <cstddef>
#include <yaml-cpp/yaml.h>
#include "utils/Params.hpp"
namespace rubber {
struct ArcGateConfig {
  bool enabled{};
  size_t min_cones{};
  size_t min_points{};
  int max_iterations{};
  double min_radius_m{};
  double max_radius_m{};
  double max_rmse_m{};
  double max_relative_rmse{};
  double max_line_rmse_ratio{};
  double min_arc_span_rad{};
  double max_arc_span_rad{};
  double min_facing_fraction{};
  double facing_tolerance_m{};
  double corner_rmse_ratio{};
  double corner_min_angle_rad{};
  double corner_min_circle_rmse_m{};
};
struct DetectorConfig {
  double min_range{};
  double max_range{};
  double cluster_base{};
  double cluster_angle_scale{};
  double cluster_max_gap{};
  double min_diameter{};
  double max_diameter{};
  double max_radial_depth{};
  double line_reject_length{};
  double line_max_thickness{};
  double nominal_radius{};
  size_t max_missing_rays{};
  size_t min_points{};
  size_t max_points{};
  std::array<double, 2> roi_x{};
  std::array<double, 2> roi_y{};
  ArcGateConfig arc_gate{};
};
struct TemporalConfig {
  double retention_s{};
  double association_distance_m{};
  double ambiguity_margin_m{};
  double max_median_residual_m{};
  double min_score{};
  double max_score{};
  double score_decay_s{};
  double max_pose_gap_s{};
  double max_speed_mps{};
  double motion_slack_m{};
  double max_yaw_rate_rps{};
  double yaw_slack_rad{};
  size_t min_matches{};
  size_t max_tracks{};
  int min_hits{};
};
struct TrajectoryConfig {
  size_t beam_width{};
  double progress_weight{};
  double heuristic_weight{};
  double start_weight{};
  double lateral_weight{};
  double heading_weight{};
  double curvature_weight{};
  double progress_horizon_m{};
  double comparison_horizon_m{};
  double reference_max_age_s{};
  double reference_start_distance_m{};
};
struct BoundaryConfig {
  bool overlap_grouping{};
  double max_gap_m{};
  double max_turn_rad{};
  double max_heading_error_rad{};
  double min_width_m{};
  double max_width_m{};
  double max_width_ratio{};
  double prior_weight{};
  double overlap_group_distance_m{};
  double overlap_group_diameter{};
};
struct RecoveryConfig {
  bool hold_enabled{};
  bool one_side_enabled{};
  double max_hold_s{};
  double max_hold_travel_m{};
  double min_remaining_m{};
  double max_one_side_s{};
  double min_side_confidence{};
  double max_inferred_deviation_m{};
  double max_width_std_m{};
};
struct SupervisorConfig {
  double test_footprint_radius_m{};
  double clearance_margin_m{};
  double max_start_offset_m{};
  double switch_position_m{};
  double switch_heading_rad{};
  double switch_curvature_m_inv{};
  double stable_position_m{};
  double stable_heading_rad{};
  double max_curvature_rate_m_inv_s{};
  double curvature_settle_tolerance{};
  int reacquire_frames{};
};
struct PlannerConfig {
  Params::WayComputer way{};
  BoundaryConfig boundary_constraints;
  TemporalConfig temporal;
  TrajectoryConfig trajectory;
  RecoveryConfig recovery;
  SupervisorConfig supervisor;
};
struct Config {
  DetectorConfig detector;
  PlannerConfig urinay;
};
// Call before processing starts. Disabled/absent arc gates need no shape parameters.
ArcGateConfig load_arc_gate_config(const YAML::Node &);
Config load_config(const YAML::Node &);
} // namespace rubber
