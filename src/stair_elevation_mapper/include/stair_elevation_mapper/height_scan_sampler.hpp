#pragma once

#include "stair_elevation_mapper/pose_ring_buffer.hpp"
#include "stair_elevation_mapper/rolling_elevation_grid.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <string>

namespace stair_elevation_mapper {

struct SamplerConfig {
  static constexpr int kNumPoints = 187;

  int nx = 17;
  int ny = 11;
  double res_x = 0.10;
  double res_y = 0.10;
  double x_min = -0.80;
  double y_min = -0.50;

  bool row_major = true;
  bool x_ascending = true;
  bool y_ascending = true;

  // "patch_percentile" (6cm foot-scale), "patch_max" (10cm seamless anti-miss), "nearest", or "bilinear"
  std::string sample_mode = "patch_percentile";
  int patch_radius_cells = 1;
  float patch_percentile = 0.75f;

  // "base_minus_map" (legged_gym) or "map_minus_base"
  std::string sign_convention = "base_minus_map";
  float height_offset = 0.50f;
  float height_scale = 1.0f;
  float max_ray_dist = 5.0f;
  float miss_value = 1.0f;
  bool use_miss_value_on_unobserved = false;
  float clip_min = -1.0f;
  float clip_max = 1.0f;

  float default_fallback_rel_z = -0.35f;
  int fallback_search_radius_cells = 8;

  // Overhang clearance alert bounds in robot-local frame (e.g. 29cm RC frame).
  double overhang_check_half_x = 0.45;
  double overhang_check_half_y = 0.30;
  float overhang_alert_thresh = 0.38f;

  Eigen::Isometry3d T_body_base = Eigen::Isometry3d::Identity();
};

struct HeightScanResult {
  std::array<float, SamplerConfig::kNumPoints> heights{};
  std::array<float, SamplerConfig::kNumPoints> world_x{};
  std::array<float, SamplerConfig::kNumPoints> world_y{};
  std::array<float, SamplerConfig::kNumPoints> world_z{};
  // 2 = direct raw/patch hit, 1 = hole-filled or nearest-valid fallback, 0 = blind fallback
  std::array<uint8_t, SamplerConfig::kNumPoints> validity{};
  float valid_ratio = 0.0f;
  float base_x = 0.0f;
  float base_y = 0.0f;
  float base_z = 0.0f;
  float base_yaw = 0.0f;
  float min_overhang_clearance = 9.9f;
  bool overhang_detected = false;
};

/**
 * @brief Samples a Yaw-only 17x11 (1.6m x 1.0m) locomotion submap from the
 *        2cm rolling elevation grid with guaranteed NaN-free fallback.
 */
class HeightScanSampler {
 public:
  static void sample(const RollingElevationGrid& grid,
                     const StampedPose& body_pose, const SamplerConfig& cfg,
                     HeightScanResult& out);

  static bool sampleGoalFlatPatch(const RollingElevationGrid& grid,
                                  double goal_x, double goal_y,
                                  double half_size_m, float& z_out,
                                  int min_valid_cells = 5);
};

}  // namespace stair_elevation_mapper
