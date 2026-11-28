#include "stair_elevation_mapper/height_scan_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <shared_mutex>
#include <vector>

namespace stair_elevation_mapper {

namespace {

inline float clampVal(float v, float lo, float hi) {
  return std::max(lo, std::min(v, hi));
}

bool findNearestValidRing(const RollingElevationGrid& grid, int center_lx,
                          int center_ly, int max_radius, float& z_out) {
  float var_dummy = 0.0f;
  bool is_raw_dummy = false;
  for (int r = 1; r <= max_radius; ++r) {
    float sum_z = 0.0f;
    int cnt = 0;
    int best_dist_sq = 1000000;
    float best_z = 0.0f;
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        if (std::max(std::abs(dx), std::abs(dy)) != r) {
          continue;
        }
        float z_val = 0.0f;
        if (grid.queryRawOrFilledLogical(center_lx + dx, center_ly + dy, z_val,
                                         var_dummy, is_raw_dummy)) {
          const int d2 = dx * dx + dy * dy;
          if (d2 < best_dist_sq) {
            best_dist_sq = d2;
            best_z = z_val;
          }
          sum_z += z_val;
          ++cnt;
        }
      }
    }
    if (cnt > 0) {
      z_out = best_z;
      return true;
    }
  }
  return false;
}

}  // namespace

void HeightScanSampler::sample(const RollingElevationGrid& grid,
                               const StampedPose& body_pose,
                               const SamplerConfig& cfg,
                               HeightScanResult& out) {
  Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
  T_map_body.translation() = body_pose.position;
  T_map_body.linear() = body_pose.orientation.toRotationMatrix();

  const Eigen::Isometry3d T_map_base = T_map_body * cfg.T_body_base;
  const double base_x = T_map_base.translation().x();
  const double base_y = T_map_base.translation().y();
  const double base_z = T_map_base.translation().z();
  const double yaw = extractYaw(T_map_base.linear());
  const double cos_y = std::cos(yaw);
  const double sin_y = std::sin(yaw);

  out.base_x = static_cast<float>(base_x);
  out.base_y = static_cast<float>(base_y);
  out.base_z = static_cast<float>(base_z);
  out.base_yaw = static_cast<float>(yaw);
  const bool use_base_minus_map = (cfg.sign_convention != "map_minus_base");

  std::shared_lock<std::shared_mutex> lock(grid.mutex());
  const bool grid_ready = grid.initialized();
  const double res = grid.resolution();
  const double inv_res = grid.invResolution();

  std::vector<float> patch_vals;
  patch_vals.reserve(49);

  int direct_valid_count = 0;
  float min_overhang = 9.9f;
  bool has_overhang = false;
  const int nx = std::min(cfg.nx, 17);
  const int ny = std::min(cfg.ny, 11);

  for (int ix = 0; ix < nx; ++ix) {
    const double lx_body =
        cfg.x_min +
        static_cast<double>(cfg.x_ascending ? ix : (nx - 1 - ix)) * cfg.res_x;
    for (int iy = 0; iy < ny; ++iy) {
      const double ly_body =
          cfg.y_min +
          static_cast<double>(cfg.y_ascending ? iy : (ny - 1 - iy)) * cfg.res_y;

      const int out_idx = cfg.row_major ? (ix * ny + iy) : (iy * nx + ix);
      const double wx = base_x + cos_y * lx_body - sin_y * ly_body;
      const double wy = base_y + sin_y * lx_body + cos_y * ly_body;

      out.world_x[out_idx] = static_cast<float>(wx);
      out.world_y[out_idx] = static_cast<float>(wy);

      float z_map = static_cast<float>(base_z) + cfg.default_fallback_rel_z;
      uint8_t val_flag = 0;

      if (grid_ready) {
        int gx = 0, gy = 0, lx_cell = 0, ly_cell = 0;
        grid.worldToGlobalCell(wx, wy, gx, gy);
        const bool in_bounds =
            grid.globalCellToLogical(gx, gy, lx_cell, ly_cell);

        if (cfg.sample_mode == "nearest") {
          float z_tmp = 0.0f, var_tmp = 0.0f;
          bool is_raw = false;
          if (in_bounds &&
              grid.queryRawOrFilledLogical(lx_cell, ly_cell, z_tmp, var_tmp,
                                           is_raw)) {
            z_map = z_tmp;
            val_flag = is_raw ? 2 : 1;
          }
        } else if (cfg.sample_mode == "bilinear") {
          // Cell center coordinates in world space: (gx + 0.5) * res.
          const double fx = wx * inv_res - 0.5;
          const double fy = wy * inv_res - 0.5;
          const int gx0 = static_cast<int>(std::floor(fx));
          const int gy0 = static_cast<int>(std::floor(fy));
          const float tx = static_cast<float>(fx - gx0);
          const float ty = static_cast<float>(fy - gy0);

          const int ox[4] = {gx0, gx0 + 1, gx0, gx0 + 1};
          const int oy[4] = {gy0, gy0, gy0 + 1, gy0 + 1};
          const float w[4] = {(1.0f - tx) * (1.0f - ty), tx * (1.0f - ty),
                              (1.0f - tx) * ty, tx * ty};

          float w_sum = 0.0f;
          float z_sum = 0.0f;
          bool any_raw = false;
          for (int k = 0; k < 4; ++k) {
            int clx = 0, cly = 0;
            if (grid.globalCellToLogical(ox[k], oy[k], clx, cly)) {
              float z_tmp = 0.0f, var_tmp = 0.0f;
              bool is_raw = false;
              if (grid.queryRawOrFilledLogical(clx, cly, z_tmp, var_tmp,
                                               is_raw)) {
                z_sum += w[k] * z_tmp;
                w_sum += w[k];
                any_raw = any_raw || is_raw;
              }
            }
          }
          if (w_sum > 1e-4f) {
            z_map = z_sum / w_sum;
            val_flag = any_raw ? 2 : 1;
          }
        } else {
          // "patch_max" (seamless anti-miss for 10cm poles / 8cm thin walls)
          // or "patch_percentile" (default foot-scale percentile).
          const int rad = std::max(0, cfg.patch_radius_cells);
          patch_vals.clear();
          bool center_raw = false;
          bool any_raw = false;
          for (int dy = -rad; dy <= rad; ++dy) {
            for (int dx = -rad; dx <= rad; ++dx) {
              float z_tmp = 0.0f, var_tmp = 0.0f;
              bool is_raw = false;
              if (grid.queryRawOrFilledLogical(lx_cell + dx, ly_cell + dy, z_tmp,
                                               var_tmp, is_raw)) {
                patch_vals.push_back(z_tmp);
                any_raw = any_raw || is_raw;
                if (dx == 0 && dy == 0 && is_raw) {
                  center_raw = true;
                }
              }
            }
          }
          if (!patch_vals.empty()) {
            if (cfg.sample_mode == "patch_max") {
              z_map = *std::max_element(patch_vals.begin(), patch_vals.end());
            } else {
              std::sort(patch_vals.begin(), patch_vals.end());
              const std::size_t q_idx = static_cast<std::size_t>(std::floor(
                  clampVal(cfg.patch_percentile, 0.0f, 1.0f) *
                  static_cast<float>(patch_vals.size() - 1)));
              z_map = patch_vals[q_idx];
            }
            val_flag = (center_raw || any_raw) ? 2 : 1;
          }
        }

        // Check overhang clearance inside robot body footprint corridor.
        if (std::abs(lx_body) <= cfg.overhang_check_half_x &&
            std::abs(ly_body) <= cfg.overhang_check_half_y) {
          const int o_rad = std::max(1, cfg.patch_radius_cells);
          for (int dy = -o_rad; dy <= o_rad; ++dy) {
            for (int dx = -o_rad; dx <= o_rad; ++dx) {
              float cl = 0.0f;
              if (grid.queryOverhangLogical(lx_cell + dx, ly_cell + dy, cl)) {
                min_overhang = std::min(min_overhang, cl);
                has_overhang = true;
              }
            }
          }
        }

        // Nearest-valid fallback guarantees 0 NaNs even inside occluded cells.
        if (val_flag == 0 && cfg.fallback_search_radius_cells > 0) {
          float z_fb = 0.0f;
          if (findNearestValidRing(grid, lx_cell, ly_cell,
                                   cfg.fallback_search_radius_cells, z_fb)) {
            z_map = z_fb;
            val_flag = 1;
          }
        }
      }

      if (val_flag >= 1) {
        ++direct_valid_count;
      }

      out.world_z[out_idx] = z_map;
      out.validity[out_idx] = val_flag;

      if (val_flag == 0 && cfg.use_miss_value_on_unobserved) {
        out.heights[out_idx] = cfg.miss_value;
      } else {
        float raw_h = 0.0f;
        if (use_base_minus_map) {
          raw_h = static_cast<float>(base_z) - z_map - cfg.height_offset;
        } else {
          raw_h = z_map - static_cast<float>(base_z);
        }
        if (!std::isfinite(raw_h)) {
          out.heights[out_idx] =
              cfg.use_miss_value_on_unobserved ? cfg.miss_value : 0.0f;
        } else if (cfg.use_miss_value_on_unobserved && raw_h >= cfg.max_ray_dist) {
          out.heights[out_idx] = cfg.miss_value;
        } else {
          out.heights[out_idx] =
              clampVal(raw_h * cfg.height_scale, cfg.clip_min, cfg.clip_max);
        }
      }
    }
  }

  (void)res;
  out.valid_ratio = static_cast<float>(direct_valid_count) /
                    static_cast<float>(SamplerConfig::kNumPoints);
  out.min_overhang_clearance = has_overhang ? min_overhang : 9.9f;
  out.overhang_detected =
      has_overhang && (min_overhang < cfg.overhang_alert_thresh);
}

bool HeightScanSampler::sampleGoalFlatPatch(const RollingElevationGrid& grid,
                                            double goal_x, double goal_y,
                                            double half_size_m, float& z_out,
                                            int min_valid_cells) {
  std::shared_lock<std::shared_mutex> lock(grid.mutex());
  if (!grid.initialized() || half_size_m < 0.0) {
    return false;
  }

  const double res = grid.resolution();
  std::vector<float> vals;
  const int est_side = static_cast<int>(std::ceil(2.0 * half_size_m / res)) + 2;
  vals.reserve(static_cast<std::size_t>(est_side * est_side));

  int gx_min = 0, gy_min = 0, gx_max = 0, gy_max = 0;
  grid.worldToGlobalCell(goal_x - half_size_m, goal_y - half_size_m, gx_min, gy_min);
  grid.worldToGlobalCell(goal_x + half_size_m, goal_y + half_size_m, gx_max, gy_max);

  for (int gy = gy_min; gy <= gy_max; ++gy) {
    for (int gx = gx_min; gx <= gx_max; ++gx) {
      int lx = 0, ly = 0;
      if (!grid.globalCellToLogical(gx, gy, lx, ly)) {
        continue;
      }
      float z_tmp = 0.0f, var_tmp = 0.0f;
      bool is_raw = false;
      if (grid.queryRawOrFilledLogical(lx, ly, z_tmp, var_tmp, is_raw) &&
          std::isfinite(z_tmp)) {
        vals.push_back(z_tmp);
      }
    }
  }

  if (static_cast<int>(vals.size()) < std::max(1, min_valid_cells)) {
    return false;
  }
  const std::size_t mid = vals.size() / 2;
  std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
  z_out = vals[mid];
  return true;
}

}  // namespace stair_elevation_mapper
