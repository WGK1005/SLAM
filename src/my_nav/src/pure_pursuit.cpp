#include "my_nav/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>

namespace my_nav {

void PurePursuit::setPath(const std::vector<Point2D>& path) {
  closest_idx_ = 0;
  densifyPath(path, 0.05);
}

void PurePursuit::clearPath() {
  path_.clear();
  closest_idx_ = 0;
}

void PurePursuit::densifyPath(const std::vector<Point2D>& raw_path,
                              double step_m) {
  path_.clear();
  if (raw_path.empty()) {
    return;
  }
  path_.push_back(raw_path.front());
  for (std::size_t i = 1; i < raw_path.size(); ++i) {
    const Point2D& p0 = raw_path[i - 1];
    const Point2D& p1 = raw_path[i];
    const double seg_len = std::hypot(p1.x - p0.x, p1.y - p0.y);
    if (seg_len < 1.0e-6) {
      continue;
    }
    const int n_steps = std::max(1, static_cast<int>(std::ceil(seg_len / step_m)));
    for (int k = 1; k <= n_steps; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(n_steps);
      path_.push_back(Point2D{
          p0.x + t * (p1.x - p0.x),
          p0.y + t * (p1.y - p0.y),
      });
    }
  }
}

bool PurePursuit::computeVelocity(const Pose2D& pose, VelocityCmd& cmd,
                                  bool& reached) {
  cmd = VelocityCmd{};
  reached = false;
  if (path_.empty()) {
    return false;
  }

  const Point2D& goal = path_.back();
  const double dist_to_goal = std::hypot(goal.x - pose.x, goal.y - pose.y);
  if (dist_to_goal <= cfg_.goal_tolerance) {
    reached = true;
    return true;
  }

  // 1. 从上一帧游标向前搜索局部窗口内的最近路径点（单调前进，避免回跳）
  const std::size_t search_end =
      std::min(path_.size(), closest_idx_ + static_cast<std::size_t>(80));
  double best_dist_sq = std::numeric_limits<double>::infinity();
  std::size_t best_idx = closest_idx_;
  for (std::size_t i = closest_idx_; i < search_end; ++i) {
    const double dx = path_[i].x - pose.x;
    const double dy = path_[i].y - pose.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_dist_sq) {
      best_dist_sq = d2;
      best_idx = i;
    }
  }
  closest_idx_ = best_idx;

  // 2. 沿路径向前寻找第一个距离 >= lookahead_dist 的前瞻点
  std::size_t target_idx = path_.size() - 1;
  for (std::size_t i = closest_idx_; i < path_.size(); ++i) {
    const double d = std::hypot(path_[i].x - pose.x, path_[i].y - pose.y);
    if (d >= cfg_.lookahead_dist) {
      target_idx = i;
      break;
    }
  }
  const Point2D& target = path_[target_idx];

  // 3. 将前瞻点从世界系变换到机器人本体系 (lx: 前向, ly: 左向)
  const double dx = target.x - pose.x;
  const double dy = target.y - pose.y;
  const double cos_y = std::cos(pose.yaw);
  const double sin_y = std::sin(pose.yaw);
  const double lx = cos_y * dx + sin_y * dy;
  const double ly = -sin_y * dx + cos_y * dy;
  const double L = std::hypot(lx, ly);

  if (L < 1.0e-5) {
    return true;
  }

  // 临近终点时平滑减速，防止冲过头
  const double speed_scale =
      std::clamp(dist_to_goal / std::max(0.25, cfg_.lookahead_dist), 0.25, 1.0);

  if (cfg_.omni_mode) {
    // 全向底盘：沿前瞻点方向直接分配 vx, vy，并温和把车头转向运动方向
    const double v_mag = cfg_.max_vx * speed_scale;
    cmd.vx = std::clamp(v_mag * (lx / L), -cfg_.max_vx, cfg_.max_vx);
    cmd.vy = std::clamp(v_mag * (ly / L), -cfg_.max_vy, cfg_.max_vy);
    const double heading_err = std::atan2(ly, lx);
    cmd.wz =
        std::clamp(0.5 * cfg_.k_yaw * heading_err, -cfg_.max_wz, cfg_.max_wz);
  } else {
    // 差速底盘：航向偏差过大时先原地转向；否则使用经典 Pure Pursuit 曲率公式 kappa = 2*ly / L^2
    const double heading_err = std::atan2(ly, lx);
    if (std::abs(heading_err) > cfg_.rotate_in_place_angle) {
      cmd.vx = 0.0;
      cmd.wz = std::clamp(cfg_.k_yaw * heading_err, -cfg_.max_wz, cfg_.max_wz);
    } else {
      const double v_cmd = cfg_.max_vx * speed_scale *
                           std::max(0.25, std::cos(heading_err));
      const double curvature = (2.0 * ly) / (L * L);
      cmd.vx = v_cmd;
      cmd.wz = std::clamp(v_cmd * curvature, -cfg_.max_wz, cfg_.max_wz);
    }
  }

  return true;
}

}  // namespace my_nav
