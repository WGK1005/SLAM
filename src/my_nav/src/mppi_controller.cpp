#include "my_nav/mppi_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace my_nav {
namespace {

double clampStep(double curr, double target, double min_val, double max_val,
                 double max_delta) {
  const double clamped_target = std::clamp(target, min_val, max_val);
  const double delta = std::clamp(clamped_target - curr, -max_delta, max_delta);
  return std::clamp(curr + delta, min_val, max_val);
}

std::vector<Point2D> samplePolygonEdges(const std::vector<Point2D>& vertices,
                                        double step) {
  std::vector<Point2D> out;
  if (vertices.size() < 3) {
    return out;
  }
  const double s = std::max(step, 1.0e-2);
  for (std::size_t i = 0; i < vertices.size(); ++i) {
    const auto& a = vertices[i];
    const auto& b = vertices[(i + 1) % vertices.size()];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len = std::hypot(dx, dy);
    const int n = std::max(1, static_cast<int>(std::ceil(len / s)));
    for (int k = 0; k < n; ++k) {
      const double r = static_cast<double>(k) / static_cast<double>(n);
      out.push_back(Point2D{a.x + r * dx, a.y + r * dy});
    }
  }
  out.push_back(Point2D{0.0, 0.0});
  return out;
}

}  // namespace

MPPIController::MPPIController(const MPPIConfig& cfg)
    : cfg_(cfg), rng_(cfg.random_seed) {
  setConfig(cfg);
}

void MPPIController::setConfig(const MPPIConfig& cfg) {
  cfg_ = cfg;
  cfg_.time_steps = std::max(4, cfg_.time_steps);
  cfg_.batch_size = std::max(8, cfg_.batch_size);
  cfg_.iteration_count = std::max(1, cfg_.iteration_count);
  cfg_.model_dt = std::max(0.01, cfg_.model_dt);
  cfg_.temperature = std::max(1.0e-3, cfg_.temperature);
  cfg_.min_temperature = std::max(1.0e-3, cfg_.min_temperature);
  cfg_.max_temperature = std::max(cfg_.min_temperature, cfg_.max_temperature);
  cfg_.target_ess_ratio = std::clamp(cfg_.target_ess_ratio, 0.01, 0.99);
  cfg_.trajectory_step = std::max(1, cfg_.trajectory_step);
  cfg_.projection_search_window = std::max(1, cfg_.projection_search_window);

  rng_.seed(cfg_.random_seed);
  rebuildFootprintSamples();
  resizeBuffers();
  reset();
}

void MPPIController::rebuildFootprintSamples() {
  std::vector<Point2D> poly = cfg_.footprint;
  if (poly.size() < 3) {
    const double r = std::max(0.05, cfg_.robot_radius);
    poly.reserve(8);
    for (int i = 0; i < 8; ++i) {
      const double ang = static_cast<double>(i) * (M_PI / 4.0);
      poly.push_back(Point2D{r * std::cos(ang), r * std::sin(ang)});
    }
  }
  footprint_samples_ = samplePolygonEdges(poly, cfg_.footprint_sample_step);
}

void MPPIController::resizeBuffers() {
  const std::size_t B = static_cast<std::size_t>(cfg_.batch_size);
  const std::size_t T = static_cast<std::size_t>(cfg_.time_steps);

  nom_vx_.assign(T, 0.0);
  nom_vy_.assign(T, 0.0);
  nom_wz_.assign(T, 0.0);

  noise_vx_.assign(B * T, 0.0);
  noise_vy_.assign(B * T, 0.0);
  noise_wz_.assign(B * T, 0.0);

  cand_vx_.assign(B * T, 0.0);
  cand_vy_.assign(B * T, 0.0);
  cand_wz_.assign(B * T, 0.0);

  traj_x_.assign(B * T, 0.0);
  traj_y_.assign(B * T, 0.0);
  traj_yaw_.assign(B * T, 0.0);
  traj_vx_.assign(B * T, 0.0);
  traj_vy_.assign(B * T, 0.0);
  traj_wz_.assign(B * T, 0.0);

  costs_.assign(B, 0.0);
}

void MPPIController::reset() {
  std::fill(nom_vx_.begin(), nom_vx_.end(), 0.0);
  std::fill(nom_vy_.begin(), nom_vy_.end(), 0.0);
  std::fill(nom_wz_.begin(), nom_wz_.end(), 0.0);
  predicted_trajectory_.clear();
  last_cmd_ = VelocityCmd{};
}

void MPPIController::setPath(const std::vector<Point2D>& path) {
  path_.clear();
  progress_idx_ = 0;
  if (path.size() < 2) {
    path_ = path;
    reset();
    return;
  }

  // 等距密化路径（步长 0.1m），便于线段投影和局部进度检索
  const double step_m = 0.10;
  path_.push_back(path.front());
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const double dx = path[i + 1].x - path[i].x;
    const double dy = path[i + 1].y - path[i].y;
    const double dist = std::hypot(dx, dy);
    if (dist <= 1.0e-6) {
      continue;
    }
    const int n = std::max(1, static_cast<int>(std::ceil(dist / step_m)));
    for (int k = 1; k <= n; ++k) {
      const double r = static_cast<double>(k) / static_cast<double>(n);
      path_.push_back(Point2D{path[i].x + r * dx, path[i].y + r * dy});
    }
  }
  reset();
}

void MPPIController::clearPath() {
  path_.clear();
  progress_idx_ = 0;
  reset();
}

double MPPIController::clampLinearX(double curr, double target) const {
  const double min_vx = cfg_.omni_mode ? -cfg_.max_vx : cfg_.min_vx;
  return clampStep(curr, target, min_vx, cfg_.max_vx,
                   cfg_.max_ax * cfg_.model_dt);
}

double MPPIController::clampLinearY(double curr, double target) const {
  if (!cfg_.omni_mode) {
    return 0.0;
  }
  return clampStep(curr, target, -cfg_.max_vy, cfg_.max_vy,
                   cfg_.max_ay * cfg_.model_dt);
}

double MPPIController::clampAngularZ(double curr, double target) const {
  return clampStep(curr, target, -cfg_.max_wz, cfg_.max_wz,
                   cfg_.max_az * cfg_.model_dt);
}

std::size_t MPPIController::updateProgressIndex(const Pose2D& pose) {
  if (path_.empty()) {
    return 0;
  }
  const std::size_t search_end =
      std::min(path_.size() - 1, progress_idx_ + 40);
  double best_d2 = std::numeric_limits<double>::infinity();
  std::size_t best_idx = progress_idx_;
  for (std::size_t i = progress_idx_; i <= search_end; ++i) {
    const double dx = path_[i].x - pose.x;
    const double dy = path_[i].y - pose.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = i;
    }
  }
  progress_idx_ = best_idx;
  return progress_idx_;
}

void MPPIController::generateNoise() {
  const std::size_t B = static_cast<std::size_t>(cfg_.batch_size);
  const std::size_t T = static_cast<std::size_t>(cfg_.time_steps);
  const std::size_t half_B = B / 2;

  const double ax = std::clamp(cfg_.vx_alpha, 0.0, 0.99);
  const double bx = std::sqrt(1.0 - ax * ax);
  const double ay = std::clamp(cfg_.vy_alpha, 0.0, 0.99);
  const double by = std::sqrt(1.0 - ay * ay);
  const double az = std::clamp(cfg_.wz_alpha, 0.0, 0.99);
  const double bz = std::sqrt(1.0 - az * az);

  // AR(1) 时序相关噪声 + 前后半 batch 成对反对称采样（Antithetic Sampling）
  for (std::size_t b = 0; b < half_B; ++b) {
    double ex = normal_dist_(rng_) * cfg_.vx_std;
    double ey = cfg_.omni_mode ? (normal_dist_(rng_) * cfg_.vy_std) : 0.0;
    double ez = normal_dist_(rng_) * cfg_.wz_std;

    for (std::size_t t = 0; t < T; ++t) {
      if (t > 0) {
        ex = ax * ex + bx * normal_dist_(rng_) * cfg_.vx_std;
        if (cfg_.omni_mode) {
          ey = ay * ey + by * normal_dist_(rng_) * cfg_.vy_std;
        }
        ez = az * ez + bz * normal_dist_(rng_) * cfg_.wz_std;
      }
      const std::size_t idx_pos = b * T + t;
      const std::size_t idx_neg = (b + half_B) * T + t;

      noise_vx_[idx_pos] = ex;
      noise_vx_[idx_neg] = -ex;
      noise_vy_[idx_pos] = ey;
      noise_vy_[idx_neg] = -ey;
      noise_wz_[idx_pos] = ez;
      noise_wz_[idx_neg] = -ez;
    }
  }

  // 若 batch_size 为奇数，补齐最后一条独立噪声
  if (B % 2 != 0) {
    const std::size_t b = B - 1;
    for (std::size_t t = 0; t < T; ++t) {
      noise_vx_[b * T + t] = normal_dist_(rng_) * cfg_.vx_std;
      noise_vy_[b * T + t] =
          cfg_.omni_mode ? (normal_dist_(rng_) * cfg_.vy_std) : 0.0;
      noise_wz_[b * T + t] = normal_dist_(rng_) * cfg_.wz_std;
    }
  }
}

void MPPIController::buildCandidatesAndRollout(const Pose2D& pose,
                                               const VelocityCmd& current_vel) {
  const std::size_t B = static_cast<std::size_t>(cfg_.batch_size);
  const std::size_t T = static_cast<std::size_t>(cfg_.time_steps);
  const double min_vx = cfg_.omni_mode ? -cfg_.max_vx : cfg_.min_vx;

  for (std::size_t b = 0; b < B; ++b) {
    for (std::size_t t = 0; t < T; ++t) {
      const std::size_t idx = b * T + t;
      cand_vx_[idx] = nom_vx_[t] + noise_vx_[idx];
      cand_vy_[idx] = cfg_.omni_mode ? (nom_vy_[t] + noise_vy_[idx]) : 0.0;
      cand_wz_[idx] = nom_wz_[t] + noise_wz_[idx];
    }
  }

  // 注入确定性先验候选轨迹，防止极端路口或全员高代价崩溃
  if (B >= 6) {
    const double rot_wz = 0.75 * cfg_.max_wz;
    const double fwd_vx = std::min(0.65, cfg_.max_vx);
    const double lat_vy = 0.65 * cfg_.max_vy;

    for (std::size_t t = 0; t < T; ++t) {
      // 0: 保持名义序列
      cand_vx_[0 * T + t] = nom_vx_[t];
      cand_vy_[0 * T + t] = cfg_.omni_mode ? nom_vy_[t] : 0.0;
      cand_wz_[0 * T + t] = nom_wz_[t];

      // 1: 原地左转
      cand_vx_[1 * T + t] = 0.0;
      cand_vy_[1 * T + t] = 0.0;
      cand_wz_[1 * T + t] = rot_wz;

      // 2: 原地右转
      cand_vx_[2 * T + t] = 0.0;
      cand_vy_[2 * T + t] = 0.0;
      cand_wz_[2 * T + t] = -rot_wz;

      // 3: 适度加速直行
      cand_vx_[3 * T + t] = fwd_vx;
      cand_vy_[3 * T + t] = 0.0;
      cand_wz_[3 * T + t] = 0.0;

      if (cfg_.omni_mode) {
        // 4: 纯左横移
        cand_vx_[4 * T + t] = 0.0;
        cand_vy_[4 * T + t] = lat_vy;
        cand_wz_[4 * T + t] = 0.0;

        // 5: 纯右横移
        cand_vx_[5 * T + t] = 0.0;
        cand_vy_[5 * T + t] = -lat_vy;
        cand_wz_[5 * T + t] = 0.0;
      }
    }
  }

  // 统一速度限幅并前向运动学积分
  for (std::size_t b = 0; b < B; ++b) {
    double x = pose.x;
    double y = pose.y;
    double yaw = pose.yaw;
    double vx = current_vel.vx;
    double vy = cfg_.omni_mode ? current_vel.vy : 0.0;
    double wz = current_vel.wz;

    for (std::size_t t = 0; t < T; ++t) {
      const std::size_t idx = b * T + t;
      cand_vx_[idx] = std::clamp(cand_vx_[idx], min_vx, cfg_.max_vx);
      cand_vy_[idx] =
          cfg_.omni_mode ? std::clamp(cand_vy_[idx], -cfg_.max_vy, cfg_.max_vy)
                         : 0.0;
      cand_wz_[idx] = std::clamp(cand_wz_[idx], -cfg_.max_wz, cfg_.max_wz);

      vx = clampLinearX(vx, cand_vx_[idx]);
      vy = clampLinearY(vy, cand_vy_[idx]);
      wz = clampAngularZ(wz, cand_wz_[idx]);

      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      x += (c * vx - s * vy) * cfg_.model_dt;
      y += (s * vx + c * vy) * cfg_.model_dt;
      yaw = normalizeAngle(yaw + wz * cfg_.model_dt);

      traj_vx_[idx] = vx;
      traj_vy_[idx] = vy;
      traj_wz_[idx] = wz;
      traj_x_[idx] = x;
      traj_y_[idx] = y;
      traj_yaw_[idx] = yaw;
    }
  }
}

void MPPIController::evaluateCritics(const GridMap* map,
                                     std::size_t progress_idx) {
  const std::size_t B = static_cast<std::size_t>(cfg_.batch_size);
  const std::size_t T = static_cast<std::size_t>(cfg_.time_steps);
  const std::size_t step = static_cast<std::size_t>(cfg_.trajectory_step);

  std::fill(costs_.begin(), costs_.end(), 0.0);

  // 1. ESDF 足迹碰撞与排斥代价
  if (map != nullptr && map->width() > 0 && map->height() > 0) {
    for (std::size_t b = 0; b < B; ++b) {
      double c_esdf = 0.0;
      double c_trav = 0.0;
      int trav_eval_steps = 0;
      bool collided = false;
      for (std::size_t t = 0; t < T; t += step) {
        const std::size_t idx = b * T + t;
        const double rx = traj_x_[idx];
        const double ry = traj_y_[idx];
        const double cy = std::cos(traj_yaw_[idx]);
        const double sy = std::sin(traj_yaw_[idx]);

        float min_d = std::numeric_limits<float>::infinity();
        for (const auto& fp : footprint_samples_) {
          const double wx = rx + cy * fp.x - sy * fp.y;
          const double wy = ry + sy * fp.x + cy * fp.y;
          float d = 0.0f;
          if (!map->getSignedESDFBilinear(wx, wy, d) || !std::isfinite(d)) {
            collided = true;
            break;
          }
          min_d = std::min(min_d, d);
        }

        if (collided ||
            static_cast<double>(min_d) <= cfg_.esdf_collision_distance) {
          collided = true;
          break;
        }
        if (static_cast<double>(min_d) < cfg_.esdf_safe_distance) {
          const double err =
              cfg_.esdf_safe_distance - static_cast<double>(min_d);
          c_esdf += cfg_.esdf_repulsion_weight * err * err;
        }
        if (cfg_.traversability_weight > 0.0) {
          int gx = 0;
          int gy = 0;
          if (map->worldToGrid(rx, ry, gx, gy)) {
            c_trav += cfg_.traversability_weight *
                      static_cast<double>(map->getTraversability(gx, gy));
            ++trav_eval_steps;
          }
        }
      }
      const double avg_trav =
          (trav_eval_steps > 0) ? (c_trav / static_cast<double>(trav_eval_steps))
                                : 0.0;
      costs_[b] += collided ? cfg_.esdf_collision_cost : (c_esdf + avg_trav);
    }
  }

  if (path_.size() < 2) {
    return;
  }

  // 2. PathFollowCritic：推动末端朝符合预测时域长度的前瞻点推进
  const double horizon_dist =
      std::max(0.6, cfg_.max_vx * cfg_.time_steps * cfg_.model_dt);
  const std::size_t horizon_pts = static_cast<std::size_t>(
      std::round(horizon_dist / 0.10));
  const std::size_t lookahead_pts = std::max<std::size_t>(
      horizon_pts,
      static_cast<std::size_t>(cfg_.path_follow_lookahead_steps) * 3U);
  const std::size_t lookahead_idx =
      std::min(path_.size() - 1, progress_idx + lookahead_pts);
  const Point2D follow_target = path_[lookahead_idx];
  const double dist_to_goal =
      std::hypot(path_.back().x - traj_x_[0], path_.back().y - traj_y_[0]);
  for (std::size_t b = 0; b < B; ++b) {
    const std::size_t end_idx = b * T + (T - 1);
    const double dx = traj_x_[end_idx] - follow_target.x;
    const double dy = traj_y_[end_idx] - follow_target.y;
    costs_[b] += cfg_.path_follow_weight * (dx * dx + dy * dy);
  }

  // 3. PathTrackingCritic：折线投影 + 曲率降速 + 收敛航向/全向侧移 + 阻尼
  if (cfg_.path_tracking_weight > 0.0) {
    const std::size_t last_seg = path_.size() - 2;
    const std::size_t win =
        static_cast<std::size_t>(cfg_.projection_search_window);

    // 预计算时间折扣归一化分母
    double discount_sum = 0.0;
    for (std::size_t t = 0; t < T; t += step) {
      discount_sum += std::pow(cfg_.time_discount, static_cast<double>(t));
    }
    discount_sum = std::max(discount_sum, 1.0e-6);

    for (std::size_t b = 0; b < B; ++b) {
      std::size_t seg_cursor = std::min(progress_idx, last_seg);
      double weighted_sum = 0.0;

      for (std::size_t t = 0; t < T; t += step) {
        const std::size_t idx = b * T + t;
        const double px = traj_x_[idx];
        const double py = traj_y_[idx];
        const double pyaw = traj_yaw_[idx];
        const double vx = traj_vx_[idx];
        const double vy = traj_vy_[idx];
        const double wz = traj_wz_[idx];

        const std::size_t search_end =
            std::min(last_seg, seg_cursor + win);
        double best_d2 = std::numeric_limits<double>::infinity();
        std::size_t best_seg = seg_cursor;
        double tangent_yaw = 0.0;
        double signed_lat = 0.0;

        for (std::size_t s = seg_cursor; s <= search_end; ++s) {
          const double ax = path_[s].x;
          const double ay = path_[s].y;
          const double dx = path_[s + 1].x - ax;
          const double dy = path_[s + 1].y - ay;
          const double l2 = dx * dx + dy * dy;
          if (l2 <= 1.0e-12) {
            continue;
          }
          const double r =
              std::clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0.0, 1.0);
          const double ex = px - (ax + r * dx);
          const double ey = py - (ay + r * dy);
          const double d2 = ex * ex + ey * ey;
          if (d2 < best_d2) {
            best_d2 = d2;
            best_seg = s;
            const double inv_l = 1.0 / std::sqrt(l2);
            const double tx = dx * inv_l;
            const double ty = dy * inv_l;
            tangent_yaw = std::atan2(dy, dx);
            signed_lat = -ex * ty + ey * tx;
          }
        }
        seg_cursor = best_seg;

        // 局部曲率估计
        const std::size_t next_seg = std::min(last_seg, best_seg + 4);
        double arc_len = 0.0;
        for (std::size_t s = best_seg; s <= next_seg; ++s) {
          arc_len += std::hypot(path_[s + 1].x - path_[s].x,
                                path_[s + 1].y - path_[s].y);
        }
        const double yaw0 = tangent_yaw;
        const double yaw1 = std::atan2(
            path_[next_seg + 1].y - path_[next_seg].y,
            path_[next_seg + 1].x - path_[next_seg].x);
        const double kappa =
            (arc_len > 1.0e-4) ? normalizeAngle(yaw1 - yaw0) / arc_len : 0.0;

        const double e_psi = normalizeAngle(pyaw - tangent_yaw);
        double e_psi_track = e_psi;
        double e_lat_vel = 0.0;

        if (!cfg_.omni_mode) {
          // 差速底盘：利用收敛角引导车头自然切回路径
          const double theta_c = std::clamp(
              std::atan2(cfg_.convergence_gain * signed_lat,
                         std::abs(vx) + cfg_.softening_speed),
              -cfg_.max_convergence_angle, cfg_.max_convergence_angle);
          const double desired_e_psi = -theta_c;
          e_psi_track = normalizeAngle(e_psi - desired_e_psi);

          const double v_lat = vx * std::sin(e_psi);
          const double v_lat_des = vx * std::sin(desired_e_psi);
          e_lat_vel = v_lat - v_lat_des;
        } else {
          // 全向底盘：航向对准路径切线（或当前期望朝向），由横/纵向速度共同消去横向误差
          const double v_lat_path =
              vx * std::sin(e_psi) + vy * std::cos(e_psi);
          const double v_lat_des =
              std::clamp(-cfg_.convergence_gain * signed_lat, -cfg_.max_vy,
                         cfg_.max_vy);
          e_lat_vel = v_lat_path - v_lat_des;
        }

        const double v_curve =
            cfg_.max_vx / (1.0 + cfg_.curvature_gain * std::abs(kappa));
        const double v_err =
            cfg_.max_vx /
            (1.0 + 1.5 * std::abs(signed_lat) + 0.8 * std::abs(e_psi_track));
        double v_ref =
            std::clamp(std::min(v_curve, v_err), cfg_.min_curve_speed,
                       cfg_.max_vx);
        if (dist_to_goal < 0.8) {
          v_ref = std::min(v_ref, std::max(cfg_.min_curve_speed, dist_to_goal));
        }

        const double speed_mag = cfg_.omni_mode ? std::hypot(vx, vy) : vx;
        const double speed_diff = speed_mag - v_ref;
        const double speed_cost =
            (speed_diff >= 0.0)
                ? (cfg_.speed_error_weight * speed_diff * speed_diff)
                : (0.25 * cfg_.speed_error_weight * speed_diff * speed_diff);

        const double wz_ref = speed_mag * kappa - 1.5 * e_psi_track;
        const double e_wz = wz - wz_ref;
        const double gate = std::exp(
            -std::pow(std::abs(signed_lat) / cfg_.yaw_rate_gate_distance, 2));

        const double step_cost =
            cfg_.lateral_error_weight * signed_lat * signed_lat +
            cfg_.heading_error_weight * (1.0 - std::cos(e_psi_track)) +
            speed_cost +
            cfg_.lateral_velocity_weight * e_lat_vel * e_lat_vel +
            gate * cfg_.yaw_rate_error_weight * e_wz * e_wz;

        const double q_t =
            std::pow(cfg_.time_discount, static_cast<double>(t));
        weighted_sum += q_t * step_cost;
      }

      costs_[b] += cfg_.path_tracking_weight * (weighted_sum / discount_sum);
    }
  }
}

double MPPIController::effectiveSampleSize(double min_cost,
                                           double temperature) const {
  double w_sum = 0.0;
  double w2_sum = 0.0;
  for (double c : costs_) {
    if (!std::isfinite(c)) {
      continue;
    }
    const double w = std::exp(-(c - min_cost) / temperature);
    w_sum += w;
    w2_sum += w * w;
  }
  return (w2_sum > 1.0e-20) ? (w_sum * w_sum / w2_sum) : 0.0;
}

double MPPIController::selectTemperature(double min_cost) const {
  if (!cfg_.adaptive_temperature) {
    return cfg_.temperature;
  }
  std::size_t valid_count = 0;
  for (double c : costs_) {
    if (std::isfinite(c)) {
      ++valid_count;
    }
  }
  if (valid_count == 0) {
    return cfg_.temperature;
  }

  const double target_ess = std::clamp(
      cfg_.target_ess_ratio * static_cast<double>(valid_count), 1.0,
      static_cast<double>(valid_count));
  double lo = cfg_.min_temperature;
  double hi = cfg_.max_temperature;

  if (effectiveSampleSize(min_cost, lo) >= target_ess) {
    return lo;
  }
  if (effectiveSampleSize(min_cost, hi) <= target_ess) {
    return hi;
  }

  for (int iter = 0; iter < 24; ++iter) {
    const double mid = 0.5 * (lo + hi);
    if (effectiveSampleSize(min_cost, mid) < target_ess) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return hi;
}

bool MPPIController::updateControlSequence() {
  const std::size_t B = static_cast<std::size_t>(cfg_.batch_size);
  const std::size_t T = static_cast<std::size_t>(cfg_.time_steps);

  const double var_vx = std::max(1.0e-6, cfg_.vx_std * cfg_.vx_std);
  const double var_vy = std::max(1.0e-6, cfg_.vy_std * cfg_.vy_std);
  const double var_wz = std::max(1.0e-6, cfg_.wz_std * cfg_.wz_std);

  for (std::size_t b = 0; b < B; ++b) {
    double ctrl_cost = 0.0;
    for (std::size_t t = 0; t < T; ++t) {
      const std::size_t idx = b * T + t;
      const double dvx = cand_vx_[idx] - nom_vx_[t];
      const double dwz = cand_wz_[idx] - nom_wz_[t];
      double term = nom_vx_[t] * dvx / var_vx + nom_wz_[t] * dwz / var_wz;
      if (cfg_.omni_mode) {
        const double dvy = cand_vy_[idx] - nom_vy_[t];
        term += nom_vy_[t] * dvy / var_vy;
      }
      ctrl_cost += cfg_.gamma * term;
    }
    costs_[b] += ctrl_cost;
  }

  double min_cost = std::numeric_limits<double>::infinity();
  for (double c : costs_) {
    if (std::isfinite(c)) {
      min_cost = std::min(min_cost, c);
    }
  }
  if (!std::isfinite(min_cost)) {
    return false;
  }

  const double temp = selectTemperature(min_cost);
  std::vector<double> weights(B, 0.0);
  double weight_sum = 0.0;
  for (std::size_t b = 0; b < B; ++b) {
    if (!std::isfinite(costs_[b])) {
      continue;
    }
    weights[b] = std::exp(-(costs_[b] - min_cost) / temp);
    weight_sum += weights[b];
  }
  if (!std::isfinite(weight_sum) || weight_sum <= 1.0e-12) {
    return false;
  }

  const double min_vx = cfg_.omni_mode ? -cfg_.max_vx : cfg_.min_vx;
  for (std::size_t t = 0; t < T; ++t) {
    double wx = 0.0;
    double wy = 0.0;
    double wz = 0.0;
    for (std::size_t b = 0; b < B; ++b) {
      const double nw = weights[b] / weight_sum;
      const std::size_t idx = b * T + t;
      wx += nw * cand_vx_[idx];
      if (cfg_.omni_mode) {
        wy += nw * cand_vy_[idx];
      }
      wz += nw * cand_wz_[idx];
    }
    nom_vx_[t] = std::clamp(wx, min_vx, cfg_.max_vx);
    nom_vy_[t] =
        cfg_.omni_mode ? std::clamp(wy, -cfg_.max_vy, cfg_.max_vy) : 0.0;
    nom_wz_[t] = std::clamp(wz, -cfg_.max_wz, cfg_.max_wz);
  }
  return true;
}

void MPPIController::buildPredictedTrajectory(const Pose2D& pose,
                                              const VelocityCmd& current_vel) {
  const std::size_t T = static_cast<std::size_t>(cfg_.time_steps);
  predicted_trajectory_.resize(T);

  double x = pose.x;
  double y = pose.y;
  double yaw = pose.yaw;
  double vx = current_vel.vx;
  double vy = cfg_.omni_mode ? current_vel.vy : 0.0;
  double wz = current_vel.wz;

  for (std::size_t t = 0; t < T; ++t) {
    vx = clampLinearX(vx, nom_vx_[t]);
    vy = clampLinearY(vy, nom_vy_[t]);
    wz = clampAngularZ(wz, nom_wz_[t]);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    x += (c * vx - s * vy) * cfg_.model_dt;
    y += (s * vx + c * vy) * cfg_.model_dt;
    yaw = normalizeAngle(yaw + wz * cfg_.model_dt);
    predicted_trajectory_[t] = Pose2D{x, y, yaw};
  }
}

bool MPPIController::validatePredictedTrajectory(const GridMap* map) const {
  if (map == nullptr || map->width() <= 0 || map->height() <= 0) {
    return true;
  }
  for (std::size_t t = 0; t < predicted_trajectory_.size();
       t += static_cast<std::size_t>(cfg_.trajectory_step)) {
    const auto& p = predicted_trajectory_[t];
    const double cy = std::cos(p.yaw);
    const double sy = std::sin(p.yaw);
    for (const auto& fp : footprint_samples_) {
      const double wx = p.x + cy * fp.x - sy * fp.y;
      const double wy = p.y + sy * fp.x + cy * fp.y;
      float d = 0.0f;
      if (!map->getSignedESDFBilinear(wx, wy, d) || !std::isfinite(d) ||
          static_cast<double>(d) <= cfg_.esdf_collision_distance) {
        return false;
      }
    }
  }
  return true;
}

void MPPIController::shiftControlSequence() {
  const std::size_t T = nom_vx_.size();
  for (std::size_t t = 0; t + 1 < T; ++t) {
    nom_vx_[t] = nom_vx_[t + 1];
    nom_vy_[t] = nom_vy_[t + 1];
    nom_wz_[t] = nom_wz_[t + 1];
  }
}

bool MPPIController::computeVelocity(const GridMap* map, const Pose2D& pose,
                                     VelocityCmd& cmd, bool& reached) {
  return computeVelocity(map, pose, last_cmd_, cmd, reached);
}

bool MPPIController::computeVelocity(const GridMap* map, const Pose2D& pose,
                                     const VelocityCmd& current_vel,
                                     VelocityCmd& cmd, bool& reached) {
  const VelocityCmd cur_vel = current_vel;
  reached = false;
  cmd = VelocityCmd{};

  if (path_.size() < 2) {
    return false;
  }

  const Point2D& goal = path_.back();
  if (std::hypot(goal.x - pose.x, goal.y - pose.y) <= cfg_.goal_tolerance) {
    reached = true;
    reset();
    return true;
  }

  const std::size_t prog = updateProgressIndex(pose);

  for (int iter = 0; iter < cfg_.iteration_count; ++iter) {
    generateNoise();
    buildCandidatesAndRollout(pose, cur_vel);
    evaluateCritics(map, prog);
    if (!updateControlSequence()) {
      reset();
      return false;
    }
  }

  buildPredictedTrajectory(pose, cur_vel);
  if (!validatePredictedTrajectory(map)) {
    // 若加权平均后的轨迹发生碰撞，尝试直接选择代价最低且安全的候选序列
    std::size_t best_b = 0;
    double best_c = std::numeric_limits<double>::infinity();
    for (std::size_t b = 0; b < costs_.size(); ++b) {
      if (costs_[b] < best_c) {
        best_c = costs_[b];
        best_b = b;
      }
    }
    const std::size_t T = static_cast<std::size_t>(cfg_.time_steps);
    if (best_c >= cfg_.esdf_collision_cost) {
      reset();
      return false;
    }
    for (std::size_t t = 0; t < T; ++t) {
      nom_vx_[t] = cand_vx_[best_b * T + t];
      nom_vy_[t] = cand_vy_[best_b * T + t];
      nom_wz_[t] = cand_wz_[best_b * T + t];
    }
    buildPredictedTrajectory(pose, cur_vel);
    if (!validatePredictedTrajectory(map)) {
      reset();
      return false;
    }
  }

  double vx_target = nom_vx_[0];
  double vy_target = nom_vy_[0];
  if (cfg_.enable_terrain_speed_limit && map != nullptr && map->width() > 0 &&
      map->height() > 0) {
    auto isStairZone = [map, this](double wx, double wy) {
      int gx = 0;
      int gy = 0;
      if (!map->worldToGrid(wx, wy, gx, gy)) {
        return false;
      }
      return map->getTerrainType(gx, gy) == TerrainType::STAIR ||
             map->getTerrainType(gx, gy) == TerrainType::ROUGH ||
             static_cast<double>(map->getTraversability(gx, gy)) >=
                 cfg_.stair_trav_threshold;
    };
    const double cy = std::cos(pose.yaw);
    const double sy = std::sin(pose.yaw);
    const bool near_stair =
        isStairZone(pose.x, pose.y) ||
        isStairZone(pose.x + 0.20 * cy, pose.y + 0.20 * sy) ||
        isStairZone(pose.x + cfg_.terrain_lookahead_dist * cy,
                    pose.y + cfg_.terrain_lookahead_dist * sy);
    if (near_stair) {
      vx_target =
          std::clamp(vx_target, -cfg_.stair_max_vx, cfg_.stair_max_vx);
      vy_target =
          std::clamp(vy_target, -cfg_.stair_max_vy, cfg_.stair_max_vy);
    }
  }

  cmd.vx = clampLinearX(cur_vel.vx, vx_target);
  cmd.vy = clampLinearY(cur_vel.vy, vy_target);
  cmd.wz = clampAngularZ(cur_vel.wz, nom_wz_[0]);
  last_cmd_ = cmd;

  if (cfg_.shift_control_sequence) {
    shiftControlSequence();
  }
  return true;
}

}  // namespace my_nav
