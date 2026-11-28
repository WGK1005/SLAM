#pragma once

#include "stair_elevation_mapper/rolling_elevation_grid.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <vector>

namespace stair_elevation_mapper {

struct DepthConfig {
  int stride = 2;
  float min_range = 0.30f;
  float max_range = 2.20f;
  float flying_pixel_jump_thresh = 0.04f;
  float flying_pixel_dist_ratio = 0.025f;
  bool erode_invalid_border = false;
  float depth_scale = 0.001f;  // 16UC1 mm -> meters
  float min_valid_pixel_ratio = 0.05f;
  float var_base = 0.004f;
  float var_dist_sq_coeff = 0.008f;
  Eigen::Isometry3d T_body_cam = Eigen::Isometry3d::Identity();
  double time_offset_sec = 0.0;
};

struct CameraIntrinsics {
  float fx = 0.0f;
  float fy = 0.0f;
  float cx = 0.0f;
  float cy = 0.0f;
  int width = 0;
  int height = 0;
  bool valid = false;
};

struct DepthProjectionStats {
  std::size_t sampled_pixels = 0;
  std::size_t valid_depth_pixels = 0;
  std::size_t rejected_flying_pixels = 0;
  std::size_t output_points = 0;
  bool degraded = false;
};

/**
 * @brief Projects Berxel 100Q 16UC1 depth image directly to world-frame PointObservations
 *        with stride downsampling, flying-pixel rejection, and distance-squared variance.
 */
DepthProjectionStats projectDepth16U(
    const uint16_t* depth_mm, int width, int height, int row_stride_elems,
    const CameraIntrinsics& K, const Eigen::Isometry3d& T_map_body,
    const DepthConfig& cfg, std::vector<PointObservation>& out_obs);

/**
 * @brief Projects 32FC1 (meters) depth image directly to world-frame PointObservations.
 */
DepthProjectionStats projectDepth32F(
    const float* depth_m, int width, int height, int row_stride_elems,
    const CameraIntrinsics& K, const Eigen::Isometry3d& T_map_body,
    const DepthConfig& cfg, std::vector<PointObservation>& out_obs);

/**
 * @brief Converts raw depth-camera points (e.g., from PointCloud2) into world-frame
 *        PointObservations with range gating and the 100Q variance model.
 */
DepthProjectionStats projectDepthPointList(
    const std::vector<Eigen::Vector3f>& cam_or_map_points,
    bool already_in_map_frame, const Eigen::Isometry3d& T_map_body,
    const DepthConfig& cfg, std::vector<PointObservation>& out_obs);

}  // namespace stair_elevation_mapper
