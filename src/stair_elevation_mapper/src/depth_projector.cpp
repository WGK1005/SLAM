#include "stair_elevation_mapper/depth_projector.hpp"

#include <algorithm>
#include <cmath>

namespace stair_elevation_mapper {

namespace {

inline float computeDepthVariance(float d, const DepthConfig& cfg) {
  const float sigma_r = cfg.var_dist_sq_coeff * d * d;
  return cfg.var_base * cfg.var_base + sigma_r * sigma_r;
}

template <typename ReadMetersFn>
DepthProjectionStats projectDepthImpl(
    int width, int height, const CameraIntrinsics& K,
    const Eigen::Isometry3d& T_map_body, const DepthConfig& cfg,
    ReadMetersFn&& read_m, std::vector<PointObservation>& out_obs) {
  DepthProjectionStats stats;
  out_obs.clear();

  if (!K.valid || K.fx <= 1.0f || K.fy <= 1.0f || width <= 2 || height <= 2) {
    stats.degraded = true;
    return stats;
  }

  const int stride = std::max(1, cfg.stride);
  const Eigen::Isometry3f T_map_cam =
      (T_map_body * cfg.T_body_cam).cast<float>();
  const Eigen::Matrix3f R = T_map_cam.linear();
  const Eigen::Vector3f t = T_map_cam.translation();

  const float inv_fx = 1.0f / K.fx;
  const float inv_fy = 1.0f / K.fy;
  const float jump_thresh = cfg.flying_pixel_jump_thresh;

  out_obs.reserve(static_cast<std::size_t>((width / stride + 1) *
                                           (height / stride + 1)));

  for (int v = 0; v < height; v += stride) {
    for (int u = 0; u < width; u += stride) {
      ++stats.sampled_pixels;
      const float d = read_m(u, v);
      if (!std::isfinite(d) || d < cfg.min_range || d > cfg.max_range) {
        continue;
      }
      ++stats.valid_depth_pixels;

      // 4-neighbor distance-adaptive jump check + optional zero-border erosion.
      const float pix_jump_thresh =
          std::max(jump_thresh, cfg.flying_pixel_dist_ratio * d);
      auto neighborInvalidOrJump = [&](int nu, int nv) -> bool {
        const float dn = read_m(nu, nv);
        if (!std::isfinite(dn) || dn <= 0.0f) {
          return cfg.erode_invalid_border;
        }
        return std::abs(d - dn) > pix_jump_thresh;
      };

      bool is_flying = false;
      if (u > 0 && neighborInvalidOrJump(u - 1, v)) {
        is_flying = true;
      } else if (u + 1 < width && neighborInvalidOrJump(u + 1, v)) {
        is_flying = true;
      } else if (v > 0 && neighborInvalidOrJump(u, v - 1)) {
        is_flying = true;
      } else if (v + 1 < height && neighborInvalidOrJump(u, v + 1)) {
        is_flying = true;
      }
      if (is_flying) {
        ++stats.rejected_flying_pixels;
        continue;
      }

      const float x_c = (static_cast<float>(u) - K.cx) * d * inv_fx;
      const float y_c = (static_cast<float>(v) - K.cy) * d * inv_fy;
      const Eigen::Vector3f pw = R * Eigen::Vector3f(x_c, y_c, d) + t;

      out_obs.push_back(PointObservation{
          pw.x(), pw.y(), pw.z(), computeDepthVariance(d, cfg), 2});
    }
  }

  const float valid_ratio =
      (stats.sampled_pixels > 0)
          ? static_cast<float>(stats.valid_depth_pixels) /
                static_cast<float>(stats.sampled_pixels)
          : 0.0f;

  if (valid_ratio < cfg.min_valid_pixel_ratio) {
    stats.degraded = true;
    out_obs.clear();
    stats.output_points = 0;
    return stats;
  }

  stats.output_points = out_obs.size();
  return stats;
}

}  // namespace

DepthProjectionStats projectDepth16U(
    const uint16_t* depth_mm, int width, int height, int row_stride_elems,
    const CameraIntrinsics& K, const Eigen::Isometry3d& T_map_body,
    const DepthConfig& cfg, std::vector<PointObservation>& out_obs) {
  if (!depth_mm || row_stride_elems < width) {
    DepthProjectionStats s;
    s.degraded = true;
    out_obs.clear();
    return s;
  }
  const float scale = cfg.depth_scale;
  auto reader = [depth_mm, row_stride_elems, scale](int u, int v) -> float {
    const uint16_t raw = depth_mm[v * row_stride_elems + u];
    return (raw == 0) ? 0.0f : static_cast<float>(raw) * scale;
  };
  return projectDepthImpl(width, height, K, T_map_body, cfg, reader, out_obs);
}

DepthProjectionStats projectDepth32F(
    const float* depth_m, int width, int height, int row_stride_elems,
    const CameraIntrinsics& K, const Eigen::Isometry3d& T_map_body,
    const DepthConfig& cfg, std::vector<PointObservation>& out_obs) {
  if (!depth_m || row_stride_elems < width) {
    DepthProjectionStats s;
    s.degraded = true;
    out_obs.clear();
    return s;
  }
  auto reader = [depth_m, row_stride_elems](int u, int v) -> float {
    return depth_m[v * row_stride_elems + u];
  };
  return projectDepthImpl(width, height, K, T_map_body, cfg, reader, out_obs);
}

DepthProjectionStats projectDepthPointList(
    const std::vector<Eigen::Vector3f>& points, bool already_in_map_frame,
    const Eigen::Isometry3d& T_map_body, const DepthConfig& cfg,
    std::vector<PointObservation>& out_obs) {
  DepthProjectionStats stats;
  out_obs.clear();
  out_obs.reserve(points.size());

  const Eigen::Isometry3f T_map_cam =
      (T_map_body * cfg.T_body_cam).cast<float>();
  const Eigen::Matrix3f R = T_map_cam.linear();
  const Eigen::Vector3f t = T_map_cam.translation();
  const Eigen::Vector3f cam_origin = t;

  for (const auto& p : points) {
    ++stats.sampled_pixels;
    if (!p.allFinite()) {
      continue;
    }
    Eigen::Vector3f pw = p;
    float range = 0.0f;
    if (already_in_map_frame) {
      range = (p - cam_origin).norm();
    } else {
      range = p.norm();
      pw = R * p + t;
    }
    if (range < cfg.min_range || range > cfg.max_range) {
      continue;
    }
    ++stats.valid_depth_pixels;
    out_obs.push_back(PointObservation{
        pw.x(), pw.y(), pw.z(), computeDepthVariance(range, cfg), 2});
  }

  const float valid_ratio =
      (stats.sampled_pixels > 0)
          ? static_cast<float>(stats.valid_depth_pixels) /
                static_cast<float>(stats.sampled_pixels)
          : 0.0f;
  if (valid_ratio < cfg.min_valid_pixel_ratio) {
    stats.degraded = true;
    out_obs.clear();
    stats.output_points = 0;
    return stats;
  }

  stats.output_points = out_obs.size();
  return stats;
}

}  // namespace stair_elevation_mapper
