#include "my_nav/elevation_costmap.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace my_nav {

namespace {

struct Offset2D {
  int dx = 0;
  int dy = 0;
  float mx = 0.0f;
  float my = 0.0f;
};

std::vector<Offset2D> buildCircleOffsets(float radius_m, float res_m,
                                         int stride) {
  std::vector<Offset2D> offsets;
  const int step = std::max(1, stride);
  const int r_cells = std::max(1, static_cast<int>(std::ceil(radius_m / res_m)));
  const float r2 = radius_m * radius_m + 1.0e-5f;
  offsets.reserve(static_cast<std::size_t>((2 * r_cells + 1) * (2 * r_cells + 1)));

  for (int dy = -r_cells; dy <= r_cells; dy += step) {
    for (int dx = -r_cells; dx <= r_cells; dx += step) {
      const float mx = static_cast<float>(dx) * res_m;
      const float my = static_cast<float>(dy) * res_m;
      if (mx * mx + my * my <= r2) {
        offsets.push_back(Offset2D{dx, dy, mx, my});
      }
    }
  }
  return offsets;
}

bool fitLocalPlane(const std::vector<Eigen::Vector3f>& pts, float& slope_rad,
                   float& roughness) {
  const std::size_t n = pts.size();
  if (n < 3) {
    return false;
  }

  double s_xx = 0.0;
  double s_xy = 0.0;
  double s_yy = 0.0;
  double s_x = 0.0;
  double s_y = 0.0;
  double s_xz = 0.0;
  double s_yz = 0.0;
  double s_z = 0.0;

  for (const auto& p : pts) {
    const double x = p.x();
    const double y = p.y();
    const double z = p.z();
    s_xx += x * x;
    s_xy += x * y;
    s_yy += y * y;
    s_x += x;
    s_y += y;
    s_xz += x * z;
    s_yz += y * z;
    s_z += z;
  }

  Eigen::Matrix3d A;
  A << s_xx, s_xy, s_x,
       s_xy, s_yy, s_y,
       s_x,  s_y,  static_cast<double>(n);
  const Eigen::Vector3d b(s_xz, s_yz, s_z);

  const Eigen::LDLT<Eigen::Matrix3d> ldlt(A);
  if (ldlt.info() != Eigen::Success) {
    return false;
  }
  const Eigen::Vector3d coeff = ldlt.solve(b);
  if (!coeff.allFinite()) {
    return false;
  }

  const float a = static_cast<float>(coeff(0));
  const float b_slope = static_cast<float>(coeff(1));
  const float c = static_cast<float>(coeff(2));
  slope_rad = std::atan(std::hypot(a, b_slope));

  double sq_err = 0.0;
  for (const auto& p : pts) {
    const double res =
        static_cast<double>(a) * p.x() + static_cast<double>(b_slope) * p.y() +
        static_cast<double>(c) - static_cast<double>(p.z());
    sq_err += res * res;
  }
  roughness = static_cast<float>(std::sqrt(sq_err / static_cast<double>(n)));
  return std::isfinite(slope_rad) && std::isfinite(roughness);
}

int terrainPriority(TerrainType t) {
  switch (t) {
    case TerrainType::LETHAL:
      return 5;
    case TerrainType::ROUGH:
      return 4;
    case TerrainType::STAIR:
      return 3;
    case TerrainType::SLOPE:
      return 2;
    case TerrainType::FLAT:
      return 1;
    case TerrainType::UNKNOWN:
    default:
      return 0;
  }
}

void runSpikeFilter(const ElevationCostmapConfig& cfg, int w, int h,
                    std::vector<float>& z, std::vector<uint8_t>& v) {
  static constexpr int kDx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  static constexpr int kDy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  const std::size_t total = static_cast<std::size_t>(w) * h;
  std::vector<uint8_t> kill(total, 0);
  float nbr[8];

  for (int gy = 1; gy < h - 1; ++gy) {
    for (int gx = 1; gx < w - 1; ++gx) {
      const std::size_t idx = static_cast<std::size_t>(gy) * w + gx;
      if (v[idx] == 0 || !std::isfinite(z[idx])) {
        continue;
      }
      int n_cnt = 0;
      int support_cnt = 0;
      const float cz = z[idx];
      for (int k = 0; k < 8; ++k) {
        const std::size_t nidx =
            static_cast<std::size_t>(gy + kDy[k]) * w + (gx + kDx[k]);
        if (v[nidx] > 0 && std::isfinite(z[nidx])) {
          nbr[n_cnt++] = z[nidx];
          if (std::abs(z[nidx] - cz) <= cfg.spike_support_tol) {
            ++support_cnt;
          }
        }
      }
      if (n_cnt >= 4 && support_cnt <= cfg.spike_max_support_neighbors) {
        std::sort(nbr, nbr + n_cnt);
        const float med = nbr[n_cnt / 2];
        if (cz - med > cfg.spike_height_thresh) {
          kill[idx] = 1;
        }
      }
    }
  }

  for (std::size_t i = 0; i < total; ++i) {
    if (kill[i]) {
      z[i] = std::numeric_limits<float>::quiet_NaN();
      v[i] = 0;
    }
  }
}

void runHoleFill(const ElevationCostmapConfig& cfg, int w, int h,
                 std::vector<float>& z, std::vector<uint8_t>& v) {
  static constexpr int kDx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  static constexpr int kDy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  std::vector<float> z_next = z;
  std::vector<uint8_t> v_next = v;
  float nbr[8];

  for (int iter = 0; iter < cfg.hole_fill_iterations; ++iter) {
    z_next = z;
    v_next = v;
    bool changed = false;

    for (int gy = 1; gy < h - 1; ++gy) {
      for (int gx = 1; gx < w - 1; ++gx) {
        const std::size_t idx = static_cast<std::size_t>(gy) * w + gx;
        if (v[idx] != 0) {
          continue;
        }
        int n_cnt = 0;
        for (int k = 0; k < 8; ++k) {
          const std::size_t nidx =
              static_cast<std::size_t>(gy + kDy[k]) * w + (gx + kDx[k]);
          if (v[nidx] > 0 && std::isfinite(z[nidx])) {
            nbr[n_cnt++] = z[nidx];
          }
        }
        if (n_cnt < cfg.hole_fill_min_neighbors) {
          continue;
        }

        bool has_opposite = !cfg.hole_fill_require_opposite_support;
        if (!has_opposite) {
          const auto isV = [&](int dx, int dy) {
            const std::size_t nidx =
                static_cast<std::size_t>(gy + dy) * w + (gx + dx);
            return v[nidx] > 0 && std::isfinite(z[nidx]);
          };
          has_opposite = (isV(-1, 0) && isV(1, 0)) ||
                         (isV(0, -1) && isV(0, 1)) ||
                         (isV(-1, -1) && isV(1, 1)) ||
                         (isV(-1, 1) && isV(1, -1));
        }
        if (!has_opposite) {
          continue;
        }

        std::sort(nbr, nbr + n_cnt);
        const float span = nbr[n_cnt - 1] - nbr[0];
        z_next[idx] = (span > cfg.hole_fill_riser_span_thresh)
                          ? nbr[n_cnt / 4]
                          : nbr[n_cnt / 2];
        v_next[idx] = 1;
        changed = true;
      }
    }

    z.swap(z_next);
    v.swap(v_next);
    if (!changed) {
      break;
    }
  }
}

}  // namespace

ElevationAnalysisResult ElevationCostmapAnalyzer::analyze(
    const ElevationGrid& input) const {
  ElevationAnalysisResult res;
  if (input.width <= 0 || input.height <= 0 || input.resolution <= 1.0e-6) {
    return res;
  }

  const int w = input.width;
  const int h = input.height;
  const std::size_t total = static_cast<std::size_t>(w) * h;
  if (input.elevation.size() != total) {
    return res;
  }

  res.width = w;
  res.height = h;
  res.resolution = input.resolution;
  res.origin_x = input.origin_x;
  res.origin_y = input.origin_y;
  res.cleaned_elevation = input.elevation;
  res.cleaned_validity.resize(total, 0);

  if (input.validity.size() == total) {
    for (std::size_t i = 0; i < total; ++i) {
      res.cleaned_validity[i] =
          (input.validity[i] > 0 && std::isfinite(res.cleaned_elevation[i]))
              ? input.validity[i]
              : 0;
      if (res.cleaned_validity[i] == 0) {
        res.cleaned_elevation[i] = std::numeric_limits<float>::quiet_NaN();
      }
    }
  } else {
    for (std::size_t i = 0; i < total; ++i) {
      if (std::isfinite(res.cleaned_elevation[i])) {
        res.cleaned_validity[i] = 2;
      } else {
        res.cleaned_validity[i] = 0;
      }
    }
  }

  // Pass 1: 非对称正毛刺滤波
  if (cfg_.enable_spike_filter && w >= 3 && h >= 3) {
    runSpikeFilter(cfg_, w, h, res.cleaned_elevation, res.cleaned_validity);
  }

  // Pass 2: 多轮对侧支撑保边补洞
  if (cfg_.enable_hole_fill && cfg_.hole_fill_iterations > 0 && w >= 3 &&
      h >= 3) {
    runHoleFill(cfg_, w, h, res.cleaned_elevation, res.cleaned_validity);
  }

  res.occupancy.assign(total, 0);
  res.traversability.assign(total, 0.0f);
  res.terrain.assign(total, TerrainType::UNKNOWN);

  const float res_m = static_cast<float>(res.resolution);
  const auto step_offsets = buildCircleOffsets(cfg_.step_window_radius, res_m, 1);
  const auto macro_offsets = buildCircleOffsets(
      cfg_.macro_slope_radius, res_m, cfg_.macro_sample_stride);
  const int min_step_valid = std::max(
      3, static_cast<int>(std::ceil(cfg_.min_valid_ratio *
                                    static_cast<float>(step_offsets.size()))));

  std::vector<float> vals;
  vals.reserve(step_offsets.size());
  std::vector<Eigen::Vector3f> step_pts;
  step_pts.reserve(step_offsets.size());
  std::vector<Eigen::Vector3f> macro_pts;
  macro_pts.reserve(macro_offsets.size());

  auto assignRoughOrLethal = [&](int gx, int gy, float h_step, float fill_pen,
                                 std::size_t idx) {
    if (!cfg_.allow_rough_traversable || h_step > cfg_.rough_max_height) {
      res.terrain[idx] = TerrainType::LETHAL;
      res.occupancy[idx] = 100;
      res.traversability[idx] = 1.0f;
      return;
    }
    macro_pts.clear();
    for (const auto& off : macro_offsets) {
      const int nx = gx + off.dx;
      const int ny = gy + off.dy;
      if (nx < 0 || nx >= w || ny < 0 || ny >= h) {
        continue;
      }
      const std::size_t nidx = static_cast<std::size_t>(ny) * w + nx;
      if (res.cleaned_validity[nidx] > 0) {
        macro_pts.emplace_back(off.mx, off.my, res.cleaned_elevation[nidx]);
      }
    }
    float macro_slope = 0.0f;
    float macro_rough = 0.0f;
    if (fitLocalPlane(macro_pts, macro_slope, macro_rough) &&
        macro_slope <= cfg_.max_stair_macro_slope_rad) {
      res.terrain[idx] = TerrainType::ROUGH;
      res.occupancy[idx] = 0;
      res.traversability[idx] =
          std::clamp(cfg_.rough_traversable_cost + fill_pen, 0.0f, 0.99f);
    } else {
      res.terrain[idx] = TerrainType::LETHAL;
      res.occupancy[idx] = 100;
      res.traversability[idx] = 1.0f;
    }
  };

  // Pass 3: 双尺度 + 双聚类不误杀台阶分析
  for (int gy = 0; gy < h; ++gy) {
    for (int gx = 0; gx < w; ++gx) {
      const std::size_t idx = static_cast<std::size_t>(gy) * w + gx;
      if (res.cleaned_validity[idx] == 0) {
        res.terrain[idx] = TerrainType::UNKNOWN;
        res.occupancy[idx] = cfg_.unknown_is_lethal ? 100 : 0;
        res.traversability[idx] = cfg_.unknown_cost;
        continue;
      }

      vals.clear();
      step_pts.clear();
      for (const auto& off : step_offsets) {
        const int nx = gx + off.dx;
        const int ny = gy + off.dy;
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) {
          continue;
        }
        const std::size_t nidx = static_cast<std::size_t>(ny) * w + nx;
        if (res.cleaned_validity[nidx] > 0) {
          const float zv = res.cleaned_elevation[nidx];
          vals.push_back(zv);
          step_pts.emplace_back(off.mx, off.my, zv);
        }
      }

      const int n_valid = static_cast<int>(vals.size());
      if (n_valid < min_step_valid) {
        res.terrain[idx] = TerrainType::UNKNOWN;
        res.occupancy[idx] = cfg_.unknown_is_lethal ? 100 : 0;
        res.traversability[idx] = cfg_.unknown_cost;
        continue;
      }

      std::sort(vals.begin(), vals.end());
      const int k = (n_valid >= 6)
                        ? std::max(1, static_cast<int>(std::floor(
                                          cfg_.trim_ratio *
                                          static_cast<float>(n_valid))))
                        : 0;
      const int hi_idx = n_valid - 1 - k;
      const float z_low = vals[static_cast<std::size_t>(k)];
      const float z_high = vals[static_cast<std::size_t>(hi_idx)];
      const float h_step = z_high - z_low;

      const float fill_pen =
          (res.cleaned_validity[idx] == 1) ? cfg_.filled_cell_penalty : 0.0f;

      if (h_step > cfg_.h_max) {
        assignRoughOrLethal(gx, gy, h_step, fill_pen, idx);
        continue;
      }

      if (h_step <= cfg_.h_flat) {
        float slope = 0.0f;
        float roughness = 0.0f;
        if (!fitLocalPlane(step_pts, slope, roughness)) {
          assignRoughOrLethal(gx, gy, h_step, fill_pen, idx);
          continue;
        }
        if (slope > cfg_.max_slope_rad || roughness > cfg_.max_roughness) {
          assignRoughOrLethal(gx, gy, h_step, fill_pen, idx);
          continue;
        }
        const float eff_rough = std::max(0.0f, roughness - cfg_.roughness_deadband);
        const float slope_norm =
            std::clamp(slope / std::max(1e-3f, cfg_.max_slope_rad), 0.0f, 1.0f);
        const float rough_norm =
            std::clamp(eff_rough / std::max(1e-3f, cfg_.max_roughness), 0.0f, 1.0f);
        const float soft_cost =
            std::clamp(cfg_.slope_cost_weight * slope_norm +
                           cfg_.roughness_cost_weight * rough_norm + fill_pen,
                       0.0f, 0.99f);
        res.terrain[idx] =
            (slope < 0.09f && roughness < 0.02f) ? TerrainType::FLAT
                                                 : TerrainType::SLOPE;
        res.occupancy[idx] = 0;
        res.traversability[idx] = soft_cost;
        continue;
      }

      // 疑似台阶通道（h_flat < h_step <= h_max）：双聚类踏面平整度 + 宏观倾角
      const float z_mid = 0.5f * (z_low + z_high);
      const float band = cfg_.stair_mid_band_ratio * h_step;

      int cnt_l = 0;
      int cnt_u = 0;
      int cnt_m = 0;
      double sum_l = 0.0;
      double sum_u = 0.0;
      double sum_lx = 0.0;
      double sum_ly = 0.0;
      double sum_ux = 0.0;
      double sum_uy = 0.0;
      for (const auto& pt : step_pts) {
        const float zv = pt.z();
        if (zv < z_low - 1.0e-5f || zv > z_high + 1.0e-5f) {
          continue;
        }
        if (zv <= z_mid - band) {
          ++cnt_l;
          sum_l += zv;
          sum_lx += pt.x();
          sum_ly += pt.y();
        } else if (zv >= z_mid + band) {
          ++cnt_u;
          sum_u += zv;
          sum_ux += pt.x();
          sum_uy += pt.y();
        } else {
          ++cnt_m;
        }
      }

      const int n_used = cnt_l + cnt_u + cnt_m;
      const float n_used_f = static_cast<float>(std::max(1, n_used));
      const bool dual_tread =
          static_cast<float>(cnt_l) >= cfg_.stair_min_layer_ratio * n_used_f &&
          static_cast<float>(cnt_u) >= cfg_.stair_min_layer_ratio * n_used_f &&
          static_cast<float>(cnt_m) <= cfg_.stair_max_mid_ratio * n_used_f;
      const bool grazing_tread =
          cnt_l >= 1 && cnt_u >= 1 &&
          static_cast<float>(std::max(cnt_l, cnt_u)) >= 0.70f * n_used_f &&
          static_cast<float>(cnt_m) <= 0.15f * n_used_f;
      if (!dual_tread && !grazing_tread) {
        assignRoughOrLethal(gx, gy, h_step, fill_pen, idx);
        continue;
      }

      // 规整台阶上下层质心在空间上应有明显分离，乱石堆上下层混杂质心接近重合
      const double cx_l = sum_lx / static_cast<double>(cnt_l);
      const double cy_l = sum_ly / static_cast<double>(cnt_l);
      const double cx_u = sum_ux / static_cast<double>(cnt_u);
      const double cy_u = sum_uy / static_cast<double>(cnt_u);
      const double centroid_sep = std::hypot(cx_u - cx_l, cy_u - cy_l);
      if (centroid_sep < 0.35 * static_cast<double>(cfg_.step_window_radius)) {
        assignRoughOrLethal(gx, gy, h_step, fill_pen, idx);
        continue;
      }

      const double mu_l = sum_l / static_cast<double>(cnt_l);
      const double mu_u = sum_u / static_cast<double>(cnt_u);
      double var_l = 0.0;
      double var_u = 0.0;
      for (const auto& pt : step_pts) {
        const double zv = pt.z();
        if (zv < z_low - 1.0e-5f || zv > z_high + 1.0e-5f) {
          continue;
        }
        if (zv <= z_mid - band) {
          const double d = zv - mu_l;
          var_l += d * d;
        } else if (zv >= z_mid + band) {
          const double d = zv - mu_u;
          var_u += d * d;
        }
      }
      const float std_l =
          static_cast<float>(std::sqrt(var_l / static_cast<double>(cnt_l)));
      const float std_u =
          static_cast<float>(std::sqrt(var_u / static_cast<double>(cnt_u)));

      if ((mu_u - mu_l) > cfg_.h_max ||
          std::max(std_l, std_u) > cfg_.tread_std_max) {
        assignRoughOrLethal(gx, gy, h_step, fill_pen, idx);
        continue;
      }

      macro_pts.clear();
      for (const auto& off : macro_offsets) {
        const int nx = gx + off.dx;
        const int ny = gy + off.dy;
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) {
          continue;
        }
        const std::size_t nidx = static_cast<std::size_t>(ny) * w + nx;
        if (res.cleaned_validity[nidx] > 0) {
          macro_pts.emplace_back(off.mx, off.my, res.cleaned_elevation[nidx]);
        }
      }
      float macro_slope = 0.0f;
      float macro_rough = 0.0f;
      if (!fitLocalPlane(macro_pts, macro_slope, macro_rough) ||
          macro_slope > cfg_.max_stair_macro_slope_rad) {
        res.terrain[idx] = TerrainType::LETHAL;
        res.occupancy[idx] = 100;
        res.traversability[idx] = 1.0f;
        continue;
      }

      const float step_norm =
          std::clamp(h_step / std::max(1e-3f, cfg_.h_max), 0.0f, 1.0f);
      res.terrain[idx] = TerrainType::STAIR;
      res.occupancy[idx] = 0;
      res.traversability[idx] = std::clamp(
          cfg_.stair_base_cost + cfg_.stair_height_weight * step_norm + fill_pen,
          0.0f, 0.99f);
    }
  }

  // Pass 4: 膨胀前对孤立致命障碍格去噪
  if (cfg_.enable_despike_lethal && w >= 3 && h >= 3) {
    static constexpr int kDx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    static constexpr int kDy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    std::vector<uint8_t> clear_lethal(total, 0);
    std::vector<float> clear_trav(total, 0.0f);
    float nbr_trav[8];

    for (int gy = 1; gy < h - 1; ++gy) {
      for (int gx = 1; gx < w - 1; ++gx) {
        const std::size_t idx = static_cast<std::size_t>(gy) * w + gx;
        if (res.terrain[idx] != TerrainType::LETHAL) {
          continue;
        }
        int lethal_cnt = 0;
        int free_cnt = 0;
        for (int k = 0; k < 8; ++k) {
          const std::size_t nidx =
              static_cast<std::size_t>(gy + kDy[k]) * w + (gx + kDx[k]);
          if (res.terrain[nidx] == TerrainType::LETHAL) {
            ++lethal_cnt;
          } else if (res.terrain[nidx] != TerrainType::UNKNOWN) {
            nbr_trav[free_cnt++] = res.traversability[nidx];
          }
        }
        if (lethal_cnt == 0 && free_cnt >= 4) {
          std::sort(nbr_trav, nbr_trav + free_cnt);
          clear_lethal[idx] = 1;
          clear_trav[idx] = nbr_trav[free_cnt / 2];
        }
      }
    }

    for (std::size_t i = 0; i < total; ++i) {
      if (clear_lethal[i]) {
        res.occupancy[i] = 0;
        res.traversability[i] = clear_trav[i];
        res.terrain[i] =
            (clear_trav[i] < 0.08f) ? TerrainType::FLAT : TerrainType::SLOPE;
      }
    }
  }

  return res;
}

void ElevationCostmapAnalyzer::applyToGridMap(
    const ElevationAnalysisResult& analysis, GridMap& map,
    bool recompute_esdf) const {
  if (analysis.width <= 0 || analysis.height <= 0 || map.width() <= 0 ||
      map.height() <= 0) {
    return;
  }

  const std::size_t target_total =
      static_cast<std::size_t>(map.width()) * map.height();
  std::vector<int> counts(target_total, 0);
  std::vector<uint8_t> has_lethal(target_total, 0);
  std::vector<float> max_trav(target_total, 0.0f);
  std::vector<TerrainType> best_terrain(target_total, TerrainType::UNKNOWN);
  std::vector<double> sum_z(target_total, 0.0);
  std::vector<int> z_counts(target_total, 0);

  for (int sy = 0; sy < analysis.height; ++sy) {
    for (int sx = 0; sx < analysis.width; ++sx) {
      const std::size_t sidx =
          static_cast<std::size_t>(sy) * analysis.width + sx;
      const TerrainType src_terrain = analysis.terrain[sidx];
      if (src_terrain == TerrainType::UNKNOWN) {
        continue;
      }

      const double wx =
          analysis.origin_x + (static_cast<double>(sx) + 0.5) * analysis.resolution;
      const double wy =
          analysis.origin_y + (static_cast<double>(sy) + 0.5) * analysis.resolution;
      int tx = 0;
      int ty = 0;
      if (!map.worldToGrid(wx, wy, tx, ty)) {
        continue;
      }
      const std::size_t tidx =
          static_cast<std::size_t>(ty) * map.width() + tx;

      counts[tidx]++;
      if (analysis.occupancy[sidx] >= 50 || src_terrain == TerrainType::LETHAL) {
        has_lethal[tidx] = 1;
      }
      max_trav[tidx] = std::max(max_trav[tidx], analysis.traversability[sidx]);
      if (terrainPriority(src_terrain) > terrainPriority(best_terrain[tidx])) {
        best_terrain[tidx] = src_terrain;
      }
      if (std::isfinite(analysis.cleaned_elevation[sidx])) {
        sum_z[tidx] += static_cast<double>(analysis.cleaned_elevation[sidx]);
        z_counts[tidx]++;
      }
    }
  }

  for (int ty = 0; ty < map.height(); ++ty) {
    for (int tx = 0; tx < map.width(); ++tx) {
      const std::size_t tidx =
          static_cast<std::size_t>(ty) * map.width() + tx;
      if (counts[tidx] == 0) {
        continue;
      }
      if (has_lethal[tidx]) {
        map.setOccupied(tx, ty, true);
        map.setTraversabilityCost(tx, ty, 1.0f);
        map.setTerrainType(tx, ty, TerrainType::LETHAL);
      } else {
        map.setOccupied(tx, ty, false);
        map.setTraversabilityCost(tx, ty, max_trav[tidx]);
        map.setTerrainType(tx, ty, best_terrain[tidx]);
      }
      if (z_counts[tidx] > 0) {
        map.setElevation(
            tx, ty,
            static_cast<float>(sum_z[tidx] / static_cast<double>(z_counts[tidx])));
      }
    }
  }

  if (recompute_esdf) {
    map.computeESDF();
  }
}

}  // namespace my_nav
