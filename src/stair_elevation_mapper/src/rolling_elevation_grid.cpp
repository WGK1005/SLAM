#include "stair_elevation_mapper/rolling_elevation_grid.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace stair_elevation_mapper {

namespace {

inline int wrapMod(int a, int n) {
  const int r = a % n;
  return (r < 0) ? (r + n) : r;
}

inline float clampFloat(float v, float lo, float hi) {
  return std::max(lo, std::min(v, hi));
}

}  // namespace

RollingElevationGrid::RollingElevationGrid(const GridConfig& cfg) : cfg_(cfg) {
  cfg_.resolution = std::max(0.005, cfg_.resolution);
  inv_res_ = 1.0 / cfg_.resolution;
  nx_ = std::max(10, static_cast<int>(std::round(cfg_.length_x * inv_res_)));
  ny_ = std::max(10, static_cast<int>(std::round(cfg_.length_y * inv_res_)));
  const std::size_t total = static_cast<std::size_t>(nx_) * ny_;
  cells_.resize(total);
  filled_z_.assign(total, std::numeric_limits<float>::quiet_NaN());
  filled_valid_.assign(total, 0);
  filled_z_next_.assign(total, std::numeric_limits<float>::quiet_NaN());
  filled_valid_next_.assign(total, 0);
  spike_kill_mask_.assign(total, 0);
  frame_buckets_.reserve(16384);
  scratch_z_.reserve(64);
}

void RollingElevationGrid::reset() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  clearAllLocked();
  initialized_ = false;
  origin_gx_ = 0;
  origin_gy_ = 0;
  ring_x_ = 0;
  ring_y_ = 0;
}

void RollingElevationGrid::clearAllLocked() {
  std::fill(cells_.begin(), cells_.end(), Cell{});
  std::fill(filled_z_.begin(), filled_z_.end(),
            std::numeric_limits<float>::quiet_NaN());
  std::fill(filled_valid_.begin(), filled_valid_.end(), 0);
}

void RollingElevationGrid::clearCellAtPhysical(int px, int py) {
  const std::size_t flat = static_cast<std::size_t>(py) * nx_ + px;
  cells_[flat] = Cell{};
  filled_z_[flat] = std::numeric_limits<float>::quiet_NaN();
  filled_valid_[flat] = 0;
}

void RollingElevationGrid::recenter(double center_x, double center_y) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  recenterLocked(center_x, center_y);
}

void RollingElevationGrid::seedFootprintPrior(double cx, double cy,
                                                double half_x, double half_y,
                                                float z_floor, float var,
                                                double stamp_sec) {
  if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(z_floor) ||
      !std::isfinite(var) || half_x < 0.0 || half_y < 0.0) {
    return;
  }
  std::unique_lock<std::shared_mutex> lock(mutex_);
  if (!initialized_) {
    recenterLocked(cx, cy);
  }
  int gx_min = 0, gy_min = 0, gx_max = 0, gy_max = 0;
  if (!worldToGlobalCell(cx - half_x, cy - half_y, gx_min, gy_min) ||
      !worldToGlobalCell(cx + half_x, cy + half_y, gx_max, gy_max)) {
    return;
  }
  const float clamped_var = clampFloat(var, cfg_.min_variance, cfg_.max_variance);
  for (int gy = gy_min; gy <= gy_max; ++gy) {
    for (int gx = gx_min; gx <= gx_max; ++gx) {
      int lx = 0, ly = 0;
      if (!globalCellToLogical(gx, gy, lx, ly)) {
        continue;
      }
      Cell& c = cells_[logicalToFlat(lx, ly)];
      if (!c.valid) {
        c.z = z_floor;
        c.var = clamped_var;
        c.valid = 1;
        c.cand_hits = 0;
        c.clear_score = 0.0f;
        c.last_stamp = stamp_sec;
        c.source_flags = 0;
      }
    }
  }
  runPostProcessLocked();
}

void RollingElevationGrid::recenterLocked(double center_x, double center_y) {
  if (!std::isfinite(center_x) || !std::isfinite(center_y)) {
    return;
  }
  const int new_origin_gx =
      static_cast<int>(std::floor(center_x * inv_res_)) - nx_ / 2;
  const int new_origin_gy =
      static_cast<int>(std::floor(center_y * inv_res_)) - ny_ / 2;

  if (!initialized_) {
    origin_gx_ = new_origin_gx;
    origin_gy_ = new_origin_gy;
    ring_x_ = 0;
    ring_y_ = 0;
    initialized_ = true;
    return;
  }

  const int dx = new_origin_gx - origin_gx_;
  const int dy = new_origin_gy - origin_gy_;
  if (dx == 0 && dy == 0) {
    return;
  }

  if (std::abs(dx) >= nx_ || std::abs(dy) >= ny_) {
    clearAllLocked();
    origin_gx_ = new_origin_gx;
    origin_gy_ = new_origin_gy;
    ring_x_ = 0;
    ring_y_ = 0;
    return;
  }

  const int new_ring_x = wrapMod(ring_x_ + dx, nx_);
  const int new_ring_y = wrapMod(ring_y_ + dy, ny_);

  // Clear newly exposed logical columns under new_ring_x.
  if (dx > 0) {
    for (int lx = nx_ - dx; lx < nx_; ++lx) {
      const int px = wrapMod(new_ring_x + lx, nx_);
      for (int py = 0; py < ny_; ++py) {
        clearCellAtPhysical(px, py);
      }
    }
  } else if (dx < 0) {
    for (int lx = 0; lx < -dx; ++lx) {
      const int px = wrapMod(new_ring_x + lx, nx_);
      for (int py = 0; py < ny_; ++py) {
        clearCellAtPhysical(px, py);
      }
    }
  }

  // Clear newly exposed logical rows under new_ring_y.
  if (dy > 0) {
    for (int ly = ny_ - dy; ly < ny_; ++ly) {
      const int py = wrapMod(new_ring_y + ly, ny_);
      for (int px = 0; px < nx_; ++px) {
        clearCellAtPhysical(px, py);
      }
    }
  } else if (dy < 0) {
    for (int ly = 0; ly < -dy; ++ly) {
      const int py = wrapMod(new_ring_y + ly, ny_);
      for (int px = 0; px < nx_; ++px) {
        clearCellAtPhysical(px, py);
      }
    }
  }

  ring_x_ = new_ring_x;
  ring_y_ = new_ring_y;
  origin_gx_ = new_origin_gx;
  origin_gy_ = new_origin_gy;
}

double RollingElevationGrid::centerX() const {
  return (static_cast<double>(origin_gx_) + 0.5 * nx_) * cfg_.resolution;
}

double RollingElevationGrid::centerY() const {
  return (static_cast<double>(origin_gy_) + 0.5 * ny_) * cfg_.resolution;
}

bool RollingElevationGrid::worldToGlobalCell(double wx, double wy, int& gx,
                                             int& gy) const {
  if (!std::isfinite(wx) || !std::isfinite(wy)) {
    return false;
  }
  gx = static_cast<int>(std::floor(wx * inv_res_));
  gy = static_cast<int>(std::floor(wy * inv_res_));
  return true;
}

bool RollingElevationGrid::globalCellToLogical(int gx, int gy, int& lx,
                                               int& ly) const {
  lx = gx - origin_gx_;
  ly = gy - origin_gy_;
  return lx >= 0 && lx < nx_ && ly >= 0 && ly < ny_;
}

std::size_t RollingElevationGrid::logicalToFlat(int lx, int ly) const {
  const int px = wrapMod(ring_x_ + lx, nx_);
  const int py = wrapMod(ring_y_ + ly, ny_);
  return static_cast<std::size_t>(py) * nx_ + px;
}

bool RollingElevationGrid::queryRawOrFilledLogical(int lx, int ly, float& z_out,
                                                   float& var_out,
                                                   bool& is_raw) const {
  if (lx < 0 || lx >= nx_ || ly < 0 || ly >= ny_) {
    return false;
  }
  const std::size_t flat = logicalToFlat(lx, ly);
  const Cell& c = cells_[flat];
  if (c.valid) {
    z_out = c.z;
    var_out = c.var;
    is_raw = true;
    return true;
  }
  if (filled_valid_[flat] == 1) {
    z_out = filled_z_[flat];
    var_out = cfg_.max_variance;
    is_raw = false;
    return true;
  }
  return false;
}

bool RollingElevationGrid::queryRawOrFilledWorld(double wx, double wy,
                                                 float& z_out, float& var_out,
                                                 bool& is_raw) const {
  int gx = 0, gy = 0, lx = 0, ly = 0;
  if (!initialized_ || !worldToGlobalCell(wx, wy, gx, gy) ||
      !globalCellToLogical(gx, gy, lx, ly)) {
    return false;
  }
  return queryRawOrFilledLogical(lx, ly, z_out, var_out, is_raw);
}

bool RollingElevationGrid::queryOverhangLogical(int lx, int ly,
                                                float& clearance_out) const {
  if (lx < 0 || lx >= nx_ || ly < 0 || ly >= ny_) {
    return false;
  }
  const Cell& c = cells_[logicalToFlat(lx, ly)];
  if (c.valid && c.overhang_valid && std::isfinite(c.overhang_z)) {
    const float clearance = c.overhang_z - c.z;
    if (clearance >= cfg_.overhang_min_clearance) {
      clearance_out = clearance;
      return true;
    }
  }
  return false;
}

void RollingElevationGrid::integrateFrame(
    const std::vector<PointObservation>& obs,
    const Eigen::Vector3f& sensor_origin, double base_z, double stamp_sec) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  if (!initialized_) {
    recenterLocked(sensor_origin.x(), sensor_origin.y());
  }

  frame_buckets_.clear();
  for (const auto& p : obs) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(p.var)) {
      continue;
    }
    const double rel_z = static_cast<double>(p.z) - base_z;
    const float r_xy =
        std::hypot(p.x - sensor_origin.x(), p.y - sensor_origin.y());
    const float max_z_allowed = std::min(
        cfg_.max_rel_z_far,
        cfg_.max_rel_z + cfg_.max_rel_z_slope * std::max(0.0f, r_xy - 0.80f));
    if (rel_z < cfg_.min_rel_z || rel_z > max_z_allowed) {
      continue;
    }
    const int gx = static_cast<int>(std::floor(p.x * inv_res_));
    const int gy = static_cast<int>(std::floor(p.y * inv_res_));
    const int lx = gx - origin_gx_;
    const int ly = gy - origin_gy_;
    if (lx < 0 || lx >= nx_ || ly < 0 || ly >= ny_) {
      continue;
    }
    const uint32_t flat = static_cast<uint32_t>(logicalToFlat(lx, ly));
    const float clamped_var =
        clampFloat(p.var, cfg_.min_variance, cfg_.max_variance);
    frame_buckets_.push_back(BucketEntry{flat, p.z, clamped_var, p.source_flag});
  }

  if (frame_buckets_.empty()) {
    return;
  }

  std::sort(frame_buckets_.begin(), frame_buckets_.end(),
            [](const BucketEntry& a, const BucketEntry& b) {
              return a.flat_idx < b.flat_idx;
            });

  const int sensor_gx =
      static_cast<int>(std::floor(sensor_origin.x() * inv_res_));
  const int sensor_gy =
      static_cast<int>(std::floor(sensor_origin.y() * inv_res_));

  std::size_t i = 0;
  std::size_t cell_counter = 0;
  while (i < frame_buckets_.size()) {
    const uint32_t flat = frame_buckets_[i].flat_idx;
    std::size_t j = i + 1;
    while (j < frame_buckets_.size() && frame_buckets_[j].flat_idx == flat) {
      ++j;
    }
    const std::size_t count = j - i;

    float obs_z = 0.0f;
    float obs_var = cfg_.max_variance;
    uint8_t obs_sources = 0;
    scratch_z_.clear();
    float z_min_g = std::numeric_limits<float>::infinity();
    float z_max_g = -std::numeric_limits<float>::infinity();
    for (std::size_t k = i; k < j; ++k) {
      const float pz = frame_buckets_[k].z;
      scratch_z_.push_back(pz);
      z_min_g = std::min(z_min_g, pz);
      z_max_g = std::max(z_max_g, pz);
      obs_var = std::min(obs_var, frame_buckets_[k].var);
      obs_sources |= frame_buckets_[k].source_flag;
    }

    Cell& c = cells_[flat];

    // Check dual-layer overhang condition (e.g. 29cm RC height-limit crossbar).
    bool same_frame_overhang = false;
    float detected_overhang_z = std::numeric_limits<float>::quiet_NaN();
    bool upper_only_overhang = false;
    bool mid_band_solid_hit = false;

    if (cfg_.enable_overhang_detection) {
      const float gap = z_max_g - z_min_g;
      if (count >= 2 && gap >= cfg_.overhang_min_clearance &&
          gap <= cfg_.overhang_max_clearance) {
        bool has_mid_band = false;
        const float lo_band = z_min_g + cfg_.overhang_mid_band_margin;
        const float hi_band = z_max_g - cfg_.overhang_mid_band_margin;
        for (float pz : scratch_z_) {
          if (pz > lo_band && pz < hi_band) {
            has_mid_band = true;
            break;
          }
        }
        if (!has_mid_band) {
          same_frame_overhang = true;
          // Split lower ground cluster & upper overhang cluster.
          const float split_z = 0.5f * (z_min_g + z_max_g);
          float min_upper = std::numeric_limits<float>::infinity();
          std::vector<float> lower_vals;
          lower_vals.reserve(scratch_z_.size());
          for (float pz : scratch_z_) {
            if (pz < split_z) {
              lower_vals.push_back(pz);
            } else {
              min_upper = std::min(min_upper, pz);
            }
          }
          if (!lower_vals.empty() && std::isfinite(min_upper)) {
            scratch_z_.swap(lower_vals);
            detected_overhang_z = min_upper;
          } else {
            same_frame_overhang = false;
          }
        } else {
          mid_band_solid_hit = true;
        }
      } else if (c.valid && !same_frame_overhang) {
        bool all_above_clearance = true;
        bool any_mid_band = false;
        const float lo_band = c.z + cfg_.overhang_mid_band_margin;
        const float hi_clear = c.z + cfg_.overhang_min_clearance;
        const float max_clear = c.z + cfg_.overhang_max_clearance;
        for (float pz : scratch_z_) {
          if (pz < hi_clear || pz > max_clear) {
            all_above_clearance = false;
          }
          if (pz > lo_band && pz < hi_clear) {
            any_mid_band = true;
          }
        }
        if (all_above_clearance) {
          upper_only_overhang = true;
          detected_overhang_z = z_min_g;
        } else if (any_mid_band) {
          mid_band_solid_hit = true;
        }
      }
    }

    if (upper_only_overhang) {
      if (!c.overhang_valid || detected_overhang_z < c.overhang_z) {
        c.overhang_z = detected_overhang_z;
      } else {
        c.overhang_z = 0.5f * (c.overhang_z + detected_overhang_z);
      }
      c.overhang_valid = 1;
      c.last_stamp = stamp_sec;
      ++cell_counter;
      i = j;
      continue;
    }

    const std::size_t agg_count = scratch_z_.size();
    if (agg_count == 1) {
      obs_z = scratch_z_[0];
    } else if (agg_count == 2) {
      if (std::abs(scratch_z_[0] - scratch_z_[1]) <= 0.05f) {
        obs_z = 0.5f * (scratch_z_[0] + scratch_z_[1]);
        obs_var = std::max(cfg_.min_variance, obs_var * 0.7f);
      } else {
        obs_z = mid_band_solid_hit
                    ? std::max(scratch_z_[0], scratch_z_[1])
                    : std::min(scratch_z_[0], scratch_z_[1]);
      }
    } else {
      std::sort(scratch_z_.begin(), scratch_z_.end());
      const float pct = mid_band_solid_hit
                            ? std::max(cfg_.intra_cell_percentile, 0.92f)
                            : cfg_.intra_cell_percentile;
      const std::size_t q_idx = static_cast<std::size_t>(
          std::floor(clampFloat(pct, 0.0f, 1.0f) *
                     static_cast<float>(agg_count - 1)));
      obs_z = scratch_z_[q_idx];
      obs_var = std::max(
          cfg_.min_variance,
          obs_var / std::sqrt(static_cast<float>(std::min<std::size_t>(agg_count, 9))));
    }
    if (mid_band_solid_hit) {
      obs_sources |= 4;  // solid vertical face support (never reclassify as overhang)
    }

    const bool from_lidar = (obs_sources & 1) != 0;
    if (!c.valid) {
      if (cfg_.depth_init_confirm_hits > 1 && !from_lidar) {
        if (c.cand_hits > 0 &&
            std::abs(obs_z - c.cand_z) <= cfg_.candidate_merge_tol) {
          const float ck = c.cand_var / (c.cand_var + obs_var);
          c.cand_z += ck * (obs_z - c.cand_z);
          c.cand_var = clampFloat((1.0f - ck) * c.cand_var, cfg_.min_variance,
                                  cfg_.max_variance);
          ++c.cand_hits;
        } else {
          c.cand_z = obs_z;
          c.cand_var = clampFloat(obs_var, cfg_.min_variance, cfg_.max_variance);
          c.cand_hits = 1;
        }
        if (static_cast<int>(c.cand_hits) >= cfg_.depth_init_confirm_hits) {
          c.z = c.cand_z;
          c.var = c.cand_var;
          c.valid = 1;
          c.cand_hits = 0;
          c.clear_score = 0.0f;
          c.last_stamp = stamp_sec;
          c.source_flags |= obs_sources;
        }
      } else {
        c.z = obs_z;
        c.var = clampFloat(obs_var, cfg_.min_variance, cfg_.max_variance);
        c.valid = 1;
        c.cand_hits = 0;
        c.clear_score = 0.0f;
        c.last_stamp = stamp_sec;
        c.source_flags |= obs_sources;
      }
    } else {
      const float dt_cell =
          (c.last_stamp > 0.0 && stamp_sec > c.last_stamp)
              ? static_cast<float>(std::min(5.0, stamp_sec - c.last_stamp))
              : 0.0f;
      const float pred_var =
          std::min(cfg_.max_variance, c.var + cfg_.process_noise_per_sec * dt_cell);
      const float maha =
          std::abs(obs_z - c.z) / std::sqrt(std::max(1e-6f, pred_var + obs_var));
      const bool allow_single_frame =
          !cfg_.single_frame_lidar_only || from_lidar;
      if (maha <= cfg_.mahalanobis_thresh) {
        const float k_gain = pred_var / (pred_var + obs_var);
        c.z += k_gain * (obs_z - c.z);
        c.var = clampFloat((1.0f - k_gain) * pred_var, cfg_.min_variance,
                           cfg_.max_variance);
        c.cand_hits = 0;
        c.clear_score = std::max(0.0f, c.clear_score - 0.5f);
        c.last_stamp = stamp_sec;
        c.source_flags |= obs_sources;
      } else if (allow_single_frame &&
                 static_cast<int>(agg_count) >= cfg_.single_frame_confirm_points) {
        // Dense multi-point support in same 2cm cell.
        c.z = obs_z;
        c.var = clampFloat(obs_var, cfg_.min_variance, cfg_.max_variance);
        c.cand_hits = 0;
        c.clear_score = 0.0f;
        c.last_stamp = stamp_sec;
        c.source_flags = obs_sources;
      } else {
        if (c.cand_hits > 0 &&
            std::abs(obs_z - c.cand_z) <= cfg_.candidate_merge_tol) {
          const float ck = c.cand_var / (c.cand_var + obs_var);
          c.cand_z += ck * (obs_z - c.cand_z);
          c.cand_var = clampFloat((1.0f - ck) * c.cand_var, cfg_.min_variance,
                                  cfg_.max_variance);
          ++c.cand_hits;
        } else {
          c.cand_z = obs_z;
          c.cand_var = clampFloat(obs_var, cfg_.min_variance, cfg_.max_variance);
          c.cand_hits = 1;
        }
        if (static_cast<int>(c.cand_hits) >= cfg_.candidate_confirm_hits) {
          c.z = c.cand_z;
          c.var = c.cand_var;
          c.cand_hits = 0;
          c.clear_score = 0.0f;
          c.last_stamp = stamp_sec;
          c.source_flags = obs_sources;
        }
      }
    }

    if (same_frame_overhang) {
      if (!c.overhang_valid || detected_overhang_z < c.overhang_z) {
        c.overhang_z = detected_overhang_z;
      }
      c.overhang_valid = 1;
    } else if (mid_band_solid_hit) {
      c.overhang_valid = 0;
      c.overhang_z = std::numeric_limits<float>::quiet_NaN();
    }
    if (c.valid && c.overhang_valid &&
        (!std::isfinite(c.overhang_z) ||
         (c.overhang_z - c.z) < cfg_.overhang_min_clearance)) {
      c.overhang_valid = 0;
      c.overhang_z = std::numeric_limits<float>::quiet_NaN();
    }

    // Lightweight 2D DDA visibility cleanup on strided target cells.
    if (cfg_.enable_ray_cleanup &&
        (cell_counter % std::max(1, cfg_.ray_stride) == 0)) {
      const int py = static_cast<int>(flat) / nx_;
      const int px = static_cast<int>(flat) % nx_;
      const int lx = wrapMod(px - ring_x_, nx_);
      const int ly = wrapMod(py - ring_y_, ny_);
      const int target_gx = origin_gx_ + lx;
      const int target_gy = origin_gy_ + ly;
      const int steps = std::max(std::abs(target_gx - sensor_gx),
                                 std::abs(target_gy - sensor_gy));
      if (steps > 3) {
        const float dz = obs_z - sensor_origin.z();
        for (int s = 1; s < steps - 2; ++s) {
          const float t = static_cast<float>(s) / static_cast<float>(steps);
          const int ray_gx = static_cast<int>(
              std::lround(sensor_gx + t * (target_gx - sensor_gx)));
          const int ray_gy = static_cast<int>(
              std::lround(sensor_gy + t * (target_gy - sensor_gy)));
          int rlx = 0, rly = 0;
          if (!globalCellToLogical(ray_gx, ray_gy, rlx, rly)) {
            continue;
          }
          Cell& rc = cells_[logicalToFlat(rlx, rly)];
          if (!rc.valid || std::abs(stamp_sec - rc.last_stamp) < 0.03) {
            continue;
          }
          const float z_ray = sensor_origin.z() + t * dz;
          if (rc.z > z_ray + cfg_.ray_clearance_margin) {
            rc.clear_score += cfg_.ray_decay_step;
            if (rc.clear_score >= cfg_.ray_clear_threshold) {
              rc.valid = 0;
              rc.z = std::numeric_limits<float>::quiet_NaN();
              rc.clear_score = 0.0f;
              rc.cand_hits = 0;
            }
          }
        }
      }
    }

    ++cell_counter;
    i = j;
  }

  runPostProcessLocked();
}

void RollingElevationGrid::runPostProcess() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  runPostProcessLocked();
}

void RollingElevationGrid::runPostProcessLocked() {
  if (!initialized_) {
    return;
  }

  static constexpr int kDx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  static constexpr int kDy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  float nbr_z[8];

  // 1. Asymmetric positive-spike filter (removes isolated flying-pixel towers).
  if (cfg_.enable_spike_filter) {
    std::fill(spike_kill_mask_.begin(), spike_kill_mask_.end(), 0);
    for (int ly = 1; ly < ny_ - 1; ++ly) {
      for (int lx = 1; lx < nx_ - 1; ++lx) {
        const std::size_t flat = logicalToFlat(lx, ly);
        const Cell& c = cells_[flat];
        if (!c.valid) {
          continue;
        }
        int n_cnt = 0;
        int support_cnt = 0;
        for (int k = 0; k < 8; ++k) {
          const Cell& nc = cells_[logicalToFlat(lx + kDx[k], ly + kDy[k])];
          if (nc.valid) {
            nbr_z[n_cnt++] = nc.z;
            if (std::abs(nc.z - c.z) <= 0.04f) {
              ++support_cnt;
            }
          }
        }
        if (n_cnt >= 4 && support_cnt <= cfg_.spike_max_support_neighbors) {
          std::sort(nbr_z, nbr_z + n_cnt);
          const float med = nbr_z[n_cnt / 2];
          if (c.z - med > cfg_.spike_height_thresh) {
            spike_kill_mask_[flat] = 1;
          }
        }
      }
    }
    for (std::size_t idx = 0; idx < cells_.size(); ++idx) {
      if (spike_kill_mask_[idx]) {
        cells_[idx].valid = 0;
        cells_[idx].z = std::numeric_limits<float>::quiet_NaN();
        cells_[idx].cand_hits = 0;
      }
    }
  }

  // 1b. Propagate overhang classification to adjacent floating-bar cells that
  //     missed a ground hit in the same frame (e.g. due to sub-cell sampling),
  //     provided they have NO solid vertical mid-band support (source_flags & 4).
  if (cfg_.enable_overhang_detection) {
    for (int iter = 0; iter < 2; ++iter) {
      for (int ly = 1; ly < ny_ - 1; ++ly) {
        for (int lx = 1; lx < nx_ - 1; ++lx) {
          const std::size_t flat = logicalToFlat(lx, ly);
          Cell& c = cells_[flat];
          if (!c.valid || c.overhang_valid || (c.source_flags & 4)) {
            continue;
          }
          bool has_ov_nbr = false;
          float best_floor = 0.0f;
          int floor_cnt = 0;
          for (int k = 0; k < 8; ++k) {
            const Cell& nc = cells_[logicalToFlat(lx + kDx[k], ly + kDy[k])];
            if (!nc.valid) {
              continue;
            }
            if (nc.overhang_valid &&
                std::abs(c.z - nc.overhang_z) <= 0.08f &&
                (c.z - nc.z) >= cfg_.overhang_min_clearance) {
              has_ov_nbr = true;
              best_floor += nc.z;
              ++floor_cnt;
            }
          }
          if (has_ov_nbr && floor_cnt > 0) {
            c.overhang_z = c.z;
            c.overhang_valid = 1;
            c.z = best_floor / static_cast<float>(floor_cnt);
          }
        }
      }
    }
  }

  // 2. Multi-pass edge-preserving hole median fill (closes wider interior holes
  //    without smearing 90-deg stair risers or expanding exterior boundaries).
  for (std::size_t idx = 0; idx < cells_.size(); ++idx) {
    if (cells_[idx].valid) {
      filled_z_[idx] = cells_[idx].z;
      filled_valid_[idx] = 2;
    } else {
      filled_z_[idx] = std::numeric_limits<float>::quiet_NaN();
      filled_valid_[idx] = 0;
    }
  }

  if (cfg_.enable_hole_fill && cfg_.hole_fill_iterations > 0) {
    for (int iter = 0; iter < cfg_.hole_fill_iterations; ++iter) {
      filled_z_next_ = filled_z_;
      filled_valid_next_ = filled_valid_;
      bool changed = false;

      for (int ly = 1; ly < ny_ - 1; ++ly) {
        for (int lx = 1; lx < nx_ - 1; ++lx) {
          const std::size_t flat = logicalToFlat(lx, ly);
          if (filled_valid_[flat] != 0) {
            continue;
          }
          int n_cnt = 0;
          for (int k = 0; k < 8; ++k) {
            const std::size_t nflat = logicalToFlat(lx + kDx[k], ly + kDy[k]);
            if (filled_valid_[nflat] >= 1) {
              nbr_z[n_cnt++] = filled_z_[nflat];
            }
          }
          bool has_opposite = !cfg_.hole_fill_require_opposite_support;
          if (!has_opposite && n_cnt >= cfg_.hole_fill_min_neighbors) {
            const auto vld = [&](int dx, int dy) {
              return filled_valid_[logicalToFlat(lx + dx, ly + dy)] >= 1;
            };
            has_opposite = (vld(-1, 0) && vld(1, 0)) ||
                           (vld(0, -1) && vld(0, 1)) ||
                           (vld(-1, -1) && vld(1, 1)) ||
                           (vld(-1, 1) && vld(1, -1));
          }
          if (has_opposite && n_cnt >= cfg_.hole_fill_min_neighbors) {
            std::sort(nbr_z, nbr_z + n_cnt);
            // If neighbors span a stair riser (>8cm), pick lower-cluster value
            // to keep step edges crisp instead of blending into a ramp.
            const float span = nbr_z[n_cnt - 1] - nbr_z[0];
            filled_z_next_[flat] =
                (span > cfg_.hole_fill_riser_span_thresh) ? nbr_z[n_cnt / 4]
                                                         : nbr_z[n_cnt / 2];
            filled_valid_next_[flat] = 1;
            changed = true;
          }
        }
      }

      filled_z_.swap(filled_z_next_);
      filled_valid_.swap(filled_valid_next_);
      if (!changed) {
        break;
      }
    }
  }
}

void RollingElevationGrid::snapshot(GridSnapshot& out) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  out.nx = nx_;
  out.ny = ny_;
  out.resolution = cfg_.resolution;
  out.center_x = centerX();
  out.center_y = centerY();
  const std::size_t total = static_cast<std::size_t>(nx_) * ny_;
  out.elevation.assign(total, std::numeric_limits<float>::quiet_NaN());
  out.variance.assign(total, std::numeric_limits<float>::quiet_NaN());
  out.overhang_clearance.assign(total, std::numeric_limits<float>::quiet_NaN());
  out.validity.assign(total, 0);

  if (!initialized_) {
    return;
  }

  for (int ly = 0; ly < ny_; ++ly) {
    for (int lx = 0; lx < nx_; ++lx) {
      const std::size_t flat = logicalToFlat(lx, ly);
      const std::size_t out_idx = static_cast<std::size_t>(ly) * nx_ + lx;
      const Cell& c = cells_[flat];
      if (c.valid) {
        out.elevation[out_idx] = c.z;
        out.variance[out_idx] = c.var;
        out.validity[out_idx] = 2;
        if (c.overhang_valid && std::isfinite(c.overhang_z)) {
          out.overhang_clearance[out_idx] = c.overhang_z - c.z;
        }
      } else if (filled_valid_[flat] == 1) {
        out.elevation[out_idx] = filled_z_[flat];
        out.variance[out_idx] = cfg_.max_variance;
        out.validity[out_idx] = 1;
      }
    }
  }
}

}  // namespace stair_elevation_mapper
