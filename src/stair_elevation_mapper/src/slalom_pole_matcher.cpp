#include "stair_elevation_mapper/slalom_pole_matcher.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace stair_elevation_mapper {

namespace {

double wrapAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

Eigen::Isometry2d fitRigid2DKabsch(
    const std::vector<Eigen::Vector2d>& src,
    const std::vector<Eigen::Vector2d>& dst) {
  Eigen::Vector2d mu_s = Eigen::Vector2d::Zero();
  Eigen::Vector2d mu_d = Eigen::Vector2d::Zero();
  const double inv_n = 1.0 / static_cast<double>(src.size());
  for (std::size_t i = 0; i < src.size(); ++i) {
    mu_s += src[i];
    mu_d += dst[i];
  }
  mu_s *= inv_n;
  mu_d *= inv_n;

  Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
  for (std::size_t i = 0; i < src.size(); ++i) {
    H += (src[i] - mu_s) * (dst[i] - mu_d).transpose();
  }

  Eigen::JacobiSVD<Eigen::Matrix2d> svd(
      H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix2d R = svd.matrixV() * svd.matrixU().transpose();
  if (R.determinant() < 0.0) {
    Eigen::Matrix2d V = svd.matrixV();
    V.col(1) *= -1.0;
    R = V * svd.matrixU().transpose();
  }

  Eigen::Isometry2d T = Eigen::Isometry2d::Identity();
  T.linear() = R;
  T.translation() = mu_d - R * mu_s;
  return T;
}

}  // namespace

std::vector<DetectedPole> SlalomPoleMatcher::detectPoles(
    const GridSnapshot& snap, const PoleDetectorConfig& cfg,
    float* out_ground_z) {
  std::vector<DetectedPole> poles;
  if (snap.nx <= 2 || snap.ny <= 2 || snap.elevation.empty()) {
    return poles;
  }

  std::vector<float> valid_zs;
  valid_zs.reserve(snap.elevation.size());
  for (std::size_t i = 0; i < snap.elevation.size(); ++i) {
    if (snap.validity[i] > 0 && std::isfinite(snap.elevation[i])) {
      valid_zs.push_back(snap.elevation[i]);
    }
  }
  if (valid_zs.size() < 20) {
    return poles;
  }

  std::sort(valid_zs.begin(), valid_zs.end());
  const std::size_t g_idx = static_cast<std::size_t>(
      std::floor(std::clamp(cfg.ground_percentile, 0.0f, 0.9f) *
                 static_cast<float>(valid_zs.size() - 1)));
  const float ground_z = valid_zs[g_idx];
  if (out_ground_z) {
    *out_ground_z = ground_z;
  }

  const int nx = snap.nx;
  const int ny = snap.ny;
  const double res = snap.resolution;
  const double cell_area = res * res;
  const double x0 = snap.center_x - 0.5 * nx * res + 0.5 * res;
  const double y0 = snap.center_y - 0.5 * ny * res + 0.5 * res;

  std::vector<uint8_t> is_fg(snap.elevation.size(), 0);
  for (std::size_t i = 0; i < snap.elevation.size(); ++i) {
    if (snap.validity[i] > 0 && std::isfinite(snap.elevation[i])) {
      const float h = snap.elevation[i] - ground_z;
      if (h >= cfg.min_pole_height && h <= cfg.max_pole_height) {
        is_fg[i] = 1;
      }
    }
  }

  std::vector<uint8_t> visited(snap.elevation.size(), 0);
  std::queue<int> q;
  static constexpr int kDx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  static constexpr int kDy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

  for (int ly = 0; ly < ny; ++ly) {
    for (int lx = 0; lx < nx; ++lx) {
      const int start_idx = ly * nx + lx;
      if (!is_fg[start_idx] || visited[start_idx]) {
        continue;
      }

      visited[start_idx] = 1;
      q.push(start_idx);

      int count = 0;
      double sum_wx = 0.0, sum_wy = 0.0, sum_w = 0.0;
      float peak_h = 0.0f;
      double sum_h = 0.0;
      int min_lx = lx, max_lx = lx;
      int min_ly = ly, max_ly = ly;

      while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        const int cx = cur % nx;
        const int cy = cur / nx;
        const float h = snap.elevation[cur] - ground_z;
        const double wx = x0 + cx * res;
        const double wy = y0 + cy * res;
        const double w = static_cast<double>(std::max(0.01f, h));

        ++count;
        sum_wx += w * wx;
        sum_wy += w * wy;
        sum_w += w;
        sum_h += h;
        peak_h = std::max(peak_h, h);
        min_lx = std::min(min_lx, cx);
        max_lx = std::max(max_lx, cx);
        min_ly = std::min(min_ly, cy);
        max_ly = std::max(max_ly, cy);

        for (int k = 0; k < 8; ++k) {
          const int nx_i = cx + kDx[k];
          const int ny_i = cy + kDy[k];
          if (nx_i < 0 || nx_i >= nx || ny_i < 0 || ny_i >= ny) {
            continue;
          }
          const int nidx = ny_i * nx + nx_i;
          if (is_fg[nidx] && !visited[nidx]) {
            visited[nidx] = 1;
            q.push(nidx);
          }
        }
      }

      const double area = static_cast<double>(count) * cell_area;
      const double span_x = static_cast<double>(max_lx - min_lx + 1) * res;
      const double span_y = static_cast<double>(max_ly - min_ly + 1) * res;
      const double d_max = std::max(span_x, span_y);
      const double d_min = std::max(res, std::min(span_x, span_y));
      const double aspect = d_max / d_min;

      if (area >= cfg.min_area_m2 && area <= cfg.max_area_m2 &&
          d_max >= cfg.min_diameter_m && d_max <= cfg.max_diameter_m &&
          aspect <= cfg.max_aspect_ratio && sum_w > 0.0) {
        DetectedPole dp;
        dp.x = sum_wx / sum_w;
        dp.y = sum_wy / sum_w;
        dp.peak_height = peak_h;
        dp.mean_height = static_cast<float>(sum_h / count);
        dp.diameter = static_cast<float>(0.5 * (span_x + span_y));
        dp.cell_count = count;
        poles.push_back(dp);
      }
    }
  }

  return poles;
}

SlalomMatchResult SlalomPoleMatcher::matchToTemplate(
    const std::vector<DetectedPole>& detected, const PoleMatcherConfig& cfg) {
  SlalomMatchResult best;
  const int nd = static_cast<int>(detected.size());
  const int nt = static_cast<int>(cfg.template_poles.size());
  if (nd < cfg.min_matched_poles || nt < cfg.min_matched_poles) {
    return best;
  }

  double best_rmse = std::numeric_limits<double>::infinity();

  for (int i = 0; i < nd; ++i) {
    for (int j = i + 1; j < nd; ++j) {
      const Eigen::Vector2d p0(detected[i].x, detected[i].y);
      const Eigen::Vector2d p1(detected[j].x, detected[j].y);
      const Eigen::Vector2d dp = p1 - p0;
      const double d_det = dp.norm();
      if (d_det < 0.20) {
        continue;
      }

      for (int a = 0; a < nt; ++a) {
        for (int b = 0; b < nt; ++b) {
          if (a == b) {
            continue;
          }
          const Eigen::Vector2d q0 = cfg.template_poles[a];
          const Eigen::Vector2d q1 = cfg.template_poles[b];
          const Eigen::Vector2d dq = q1 - q0;
          const double d_tpl = dq.norm();
          if (std::abs(d_det - d_tpl) > cfg.pair_dist_tol) {
            continue;
          }

          const double yaw_det = std::atan2(dp.y(), dp.x());
          const double yaw_tpl = std::atan2(dq.y(), dq.x());
          const double dyaw_hyp = wrapAngle(yaw_tpl - yaw_det);
          if (std::abs(dyaw_hyp) > cfg.max_yaw_drift_rad) {
            continue;
          }

          Eigen::Isometry2d T_hyp = Eigen::Isometry2d::Identity();
          T_hyp.linear() = Eigen::Rotation2Dd(dyaw_hyp).toRotationMatrix();
          const Eigen::Vector2d p_mid = 0.5 * (p0 + p1);
          const Eigen::Vector2d q_mid = 0.5 * (q0 + q1);
          T_hyp.translation() = q_mid - T_hyp.linear() * p_mid;

          if (T_hyp.translation().norm() > cfg.max_pos_drift + 2.0 &&
              (T_hyp * p_mid - p_mid).norm() > cfg.max_pos_drift) {
            continue;
          }
          if ((T_hyp * p_mid - p_mid).norm() > cfg.max_pos_drift) {
            continue;
          }

          // Score hypothesis by counting unique 1-to-1 template matches.
          std::vector<std::pair<int, int>> corrs;
          std::vector<uint8_t> used_tpl(nt, 0);
          double sq_err = 0.0;
          for (int k = 0; k < nd; ++k) {
            const Eigen::Vector2d pk =
                T_hyp * Eigen::Vector2d(detected[k].x, detected[k].y);
            int best_t = -1;
            double best_d = cfg.inlier_dist_thresh;
            for (int t = 0; t < nt; ++t) {
              if (used_tpl[t]) {
                continue;
              }
              const double d = (pk - cfg.template_poles[t]).norm();
              if (d < best_d) {
                best_d = d;
                best_t = t;
              }
            }
            if (best_t >= 0) {
              used_tpl[best_t] = 1;
              corrs.emplace_back(k, best_t);
              sq_err += best_d * best_d;
            }
          }

          const int n_match = static_cast<int>(corrs.size());
          if (n_match < cfg.min_matched_poles) {
            continue;
          }
          const double rmse = std::sqrt(sq_err / n_match);
          if (n_match > best.matched_poles ||
              (n_match == best.matched_poles && rmse < best_rmse)) {
            best.valid = true;
            best.matched_poles = n_match;
            best_rmse = rmse;
            best.rmse_m = rmse;
            best.T_map_odom = T_hyp;
            best.correspondences = std::move(corrs);
          }
        }
      }
    }
  }

  if (best.valid && best.correspondences.size() >= 2) {
    std::vector<Eigen::Vector2d> src_pts, dst_pts;
    src_pts.reserve(best.correspondences.size());
    dst_pts.reserve(best.correspondences.size());
    for (const auto& [di, ti] : best.correspondences) {
      src_pts.emplace_back(detected[di].x, detected[di].y);
      dst_pts.push_back(cfg.template_poles[ti]);
    }
    const Eigen::Isometry2d T_refined = fitRigid2DKabsch(src_pts, dst_pts);
    const double dyaw_ref =
        std::atan2(T_refined.linear()(1, 0), T_refined.linear()(0, 0));
    if (std::abs(dyaw_ref) <= cfg.max_yaw_drift_rad) {
      double sq = 0.0;
      for (std::size_t k = 0; k < src_pts.size(); ++k) {
        const double e = (T_refined * src_pts[k] - dst_pts[k]).norm();
        sq += e * e;
      }
      best.T_map_odom = T_refined;
      best.rmse_m = std::sqrt(sq / src_pts.size());
      best.dyaw = dyaw_ref;
      best.dx = T_refined.translation().x();
      best.dy = T_refined.translation().y();
    } else {
      best.dyaw = std::atan2(best.T_map_odom.linear()(1, 0),
                             best.T_map_odom.linear()(0, 0));
      best.dx = best.T_map_odom.translation().x();
      best.dy = best.T_map_odom.translation().y();
    }
  }

  return best;
}

}  // namespace stair_elevation_mapper
