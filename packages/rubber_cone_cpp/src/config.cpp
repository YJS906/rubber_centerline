#include "config.hpp"
#include <cmath>
#include <stdexcept>
namespace rubber {
static double number(const YAML::Node &n, const char *key) { return n[key].as<double>(); }
static void validate_arc_gate(const YAML::Node &c) {
  for (const auto *key : {"min_radius_m", "max_radius_m", "max_rmse_m", "max_relative_rmse",
       "max_line_rmse_ratio", "min_arc_span_rad", "max_arc_span_rad", "min_facing_fraction",
       "facing_tolerance_m", "corner_rmse_ratio", "corner_min_angle_rad", "corner_min_circle_rmse_m"}) {
    const double value = number(c, key);
    if (!std::isfinite(value) || value <= 0)
      throw std::invalid_argument(std::string("Invalid arc gate parameter: ") + key);
  }
  if (number(c, "min_radius_m") >= number(c, "max_radius_m") ||
      number(c, "min_arc_span_rad") >= number(c, "max_arc_span_rad") ||
      number(c, "max_arc_span_rad") > 2 * M_PI ||
      number(c, "min_facing_fraction") > 1 || number(c, "max_line_rmse_ratio") > 1 ||
      number(c, "corner_rmse_ratio") > 1 || c["min_points"].as<int>() < 5 ||
      c["min_cones"].as<int>() < 1 || c["max_iterations"].as<int>() < 1 ||
      c["max_iterations"].as<int>() > 12)
    throw std::invalid_argument("Invalid arc gate bounds");
}
static void validate_config(const YAML::Node &cfg) {
  auto c = cfg["urinay"];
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
  auto d = cfg["detector"];
  if (d["arc_filter"] && d["arc_filter"]["enabled"].as<bool>())
    throw std::invalid_argument("Native real_best_rubber uses centroid detector");
}

ArcGateConfig load_arc_gate_config(const YAML::Node &node) {
  ArcGateConfig out{};
  if (!node || !node["enabled"].as<bool>())
    return out;
  validate_arc_gate(node);
#define READ(field) out.field = node[#field].as<decltype(out.field)>()
  READ(enabled);
  READ(min_cones);
  READ(min_points);
  READ(max_iterations);
  READ(min_radius_m);
  READ(max_radius_m);
  READ(max_rmse_m);
  READ(max_relative_rmse);
  READ(max_line_rmse_ratio);
  READ(min_arc_span_rad);
  READ(max_arc_span_rad);
  READ(min_facing_fraction);
  READ(facing_tolerance_m);
  READ(corner_rmse_ratio);
  READ(corner_min_angle_rad);
  READ(corner_min_circle_rmse_m);
#undef READ
  return out;
}
Config load_config(const YAML::Node &cfg) {
  validate_config(cfg);
  Config out{};
  {
    const auto node = cfg["detector"];
    auto &settings = out.detector;
#define READ(field) settings.field = node[#field].as<decltype(settings.field)>()
    READ(min_range);
    READ(max_range);
    READ(cluster_base);
    READ(cluster_angle_scale);
    READ(cluster_max_gap);
    READ(min_diameter);
    READ(max_diameter);
    READ(max_radial_depth);
    READ(line_reject_length);
    READ(line_max_thickness);
    READ(nominal_radius);
    READ(max_missing_rays);
    READ(min_points);
    READ(max_points);
#undef READ
    for (size_t i = 0; i < 2; ++i) {
      settings.roi_x[i] = node["roi_x"][i].as<double>();
      settings.roi_y[i] = node["roi_y"][i].as<double>();
    }
    settings.arc_gate = load_arc_gate_config(node["arc_gate"]);
  }
  {
    const auto node = cfg["urinay"];
    auto &p = out.urinay.way;
#define READ(field) p.field = node[#field].as<decltype(p.field)>()
    READ(max_triangle_edge_len);
    READ(min_triangle_angle);
    READ(failsafe_max_way_horizon_size);
    READ(general_failsafe);
    READ(general_failsafe_safetyFactor);
#undef READ
#define READ(field) p.search.field = node[#field].as<decltype(p.search.field)>()
    READ(max_way_horizon_size);
    READ(tree_search_max_height);
    READ(overnext_midpoint_angle);
    READ(search_radius);
    READ(max_angle_diff);
    READ(min_track_width);
    READ(max_search_options);
    READ(max_next_heuristic);
    READ(heur_dist_weight);
    READ(heur_track_width_diff_weight);
    READ(allow_intersection);
    READ(min_dist_between_midpoints);
#undef READ
    p.trace.max_dist_loop_closure = 0;
    p.trace.max_angle_diff_loop_closure = 0;
    p.trace.vital_num_midpoints = 3;
  }
  {
    const auto node = cfg["urinay"]["temporal"];
    auto &settings = out.urinay.temporal;
#define READ(field) settings.field = node[#field].as<decltype(settings.field)>()
    READ(retention_s);
    READ(association_distance_m);
    READ(ambiguity_margin_m);
    READ(max_median_residual_m);
    READ(min_score);
    READ(max_score);
    READ(score_decay_s);
    READ(max_pose_gap_s);
    READ(max_speed_mps);
    READ(motion_slack_m);
    READ(max_yaw_rate_rps);
    READ(yaw_slack_rad);
    READ(min_matches);
    READ(max_tracks);
    READ(min_hits);
#undef READ
  }
  {
    const auto node = cfg["urinay"]["trajectory"];
    auto &settings = out.urinay.trajectory;
#define READ(field) settings.field = node[#field].as<decltype(settings.field)>()
    READ(beam_width);
    READ(progress_weight);
    READ(heuristic_weight);
    READ(start_weight);
    READ(lateral_weight);
    READ(heading_weight);
    READ(curvature_weight);
    READ(progress_horizon_m);
    READ(comparison_horizon_m);
    READ(reference_max_age_s);
    READ(reference_start_distance_m);
#undef READ
  }
  {
    const auto node = cfg["urinay"]["boundary_constraints"];
    auto &settings = out.urinay.boundary_constraints;
#define READ(field) settings.field = node[#field].as<decltype(settings.field)>()
    READ(overlap_grouping);
    READ(max_gap_m);
    READ(max_turn_rad);
    READ(max_heading_error_rad);
    READ(min_width_m);
    READ(max_width_m);
    READ(max_width_ratio);
    READ(prior_weight);
    if (node["overlap_group_distance_m"])
      READ(overlap_group_distance_m);
    settings.overlap_group_diameter = node["overlap_group_distance_m"]
        ? settings.overlap_group_distance_m : settings.max_gap_m;
#undef READ
  }
  {
    const auto node = cfg["urinay"]["recovery"];
    auto &settings = out.urinay.recovery;
#define READ(field) settings.field = node[#field].as<decltype(settings.field)>()
    READ(hold_enabled);
    READ(one_side_enabled);
    READ(max_width_std_m);
    if (settings.hold_enabled) {
      READ(max_hold_s);
      READ(max_hold_travel_m);
    }
    if (settings.one_side_enabled) {
      READ(max_one_side_s);
      READ(min_side_confidence);
      READ(max_inferred_deviation_m);
    }
    if (settings.hold_enabled || settings.one_side_enabled)
      READ(min_remaining_m);
#undef READ
  }
  {
    const auto node = cfg["urinay"]["supervisor"];
    auto &settings = out.urinay.supervisor;
#define READ(field) settings.field = node[#field].as<decltype(settings.field)>()
    READ(test_footprint_radius_m);
    READ(clearance_margin_m);
    READ(max_start_offset_m);
    READ(switch_position_m);
    READ(switch_heading_rad);
    READ(switch_curvature_m_inv);
    READ(stable_position_m);
    READ(stable_heading_rad);
    READ(max_curvature_rate_m_inv_s);
    READ(curvature_settle_tolerance);
    READ(reacquire_frames);
#undef READ
  }
  return out;
}
} // namespace rubber
