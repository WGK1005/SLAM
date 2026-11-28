#pragma once

#include "stair_elevation_mapper/rolling_elevation_grid.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <utility>
#include <vector>

namespace stair_elevation_mapper {

struct PoleDetectorConfig {
  float min_pole_height = 0.045f;
  float max_pole_height = 0.22f;
  float min_area_m2 = 0.0020f;   // >= 5 cells @ 2cm
  float max_area_m2 = 0.0320f;   // <= 80 cells @ 2cm (phi 10cm ~ 20 cells)
  float min_diameter_m = 0.04f;
  float max_diameter_m = 0.22f;
  float max_aspect_ratio = 2.5f;
  float ground_percentile = 0.20f;
};

struct DetectedPole {
  double x = 0.0;
  double y = 0.0;
  float peak_height = 0.0f;
  float mean_height = 0.0f;
  float diameter = 0.0f;
  int cell_count = 0;
};

struct PoleMatcherConfig {
  // Default: 2027 ROBOCON 6 L-shaped poles (phi 100mm, 900mm spacing)
  std::vector<Eigen::Vector2d> template_poles = defaultRc2027SlalomPoles();
  double pair_dist_tol = 0.06;
  double inlier_dist_thresh = 0.05;
  double max_pos_drift = 0.40;
  double max_yaw_drift_rad = 0.30;
  int min_matched_poles = 2;

  static std::vector<Eigen::Vector2d> defaultRc2027SlalomPoles() {
    return {
        {10.25, 1.05},
        {11.15, 1.05},
        {12.05, 1.05},
        {12.95, 1.05},
        {12.95, 1.95},
        {12.95, 2.85},
    };
  }
};

struct SlalomMatchResult {
  bool valid = false;
  int matched_poles = 0;
  double rmse_m = 0.0;
  double dx = 0.0;
  double dy = 0.0;
  double dyaw = 0.0;
  // T_map_odom aligns drifted odom-frame pole centroids back to prior map template.
  Eigen::Isometry2d T_map_odom = Eigen::Isometry2d::Identity();
  // (detected_idx, template_idx)
  std::vector<std::pair<int, int>> correspondences;
};

/**
 * @brief Detects phi 10cm x H 10cm slalom poles in a 2cm elevation snapshot
 *        and aligns them via SE(2) correspondence + Kabsch SVD to recover drift.
 */
class SlalomPoleMatcher {
 public:
  static std::vector<DetectedPole> detectPoles(const GridSnapshot& snap,
                                               const PoleDetectorConfig& cfg,
                                               float* out_ground_z = nullptr);

  static SlalomMatchResult matchToTemplate(
      const std::vector<DetectedPole>& detected, const PoleMatcherConfig& cfg);
};

}  // namespace stair_elevation_mapper
