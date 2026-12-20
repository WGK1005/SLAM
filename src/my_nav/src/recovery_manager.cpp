#include "my_nav/recovery_manager.hpp"

#include <algorithm>
#include <cmath>

namespace my_nav {

void RecoveryManager::reset(bool clear_breadcrumbs) {
  level_ = RecoveryLevel::NONE;
  retry_count_ = 0;
  level_elapsed_s_ = 0.0;
  clear_sent_ = false;
  physical_stuck_ = false;
  has_progress_anchor_ = false;
  stuck_timer_s_ = 0.0;
  if (clear_breadcrumbs) {
    breadcrumbs_.clear();
  }
}

void RecoveryManager::recordSafePose(const Pose2D& pose, const GridMap& map,
                                     double robot_radius) {
  // 仅当当前位置绝对在自由安全区内才记录为面包屑，确保日后原路退回绝对安全
  int gx = 0, gy = 0;
  if (!map.worldToGrid(pose.x, pose.y, gx, gy) ||
      !map.isFreeForRobot(gx, gy, static_cast<float>(robot_radius))) {
    return;
  }
  if (!breadcrumbs_.empty()) {
    const auto& last = breadcrumbs_.back();
    if (std::hypot(pose.x - last.x, pose.y - last.y) < cfg_.breadcrumb_step) {
      return;
    }
  }
  breadcrumbs_.push_back(pose);
  while (breadcrumbs_.size() > cfg_.max_breadcrumbs) {
    breadcrumbs_.pop_front();
  }
}

bool RecoveryManager::checkProgressStuck(const Pose2D& pose,
                                         const VelocityCmd& cmd, double dt) {
  if (!cfg_.enabled || !cfg_.enable_stuck_detector || dt <= 0.0) {
    stuck_timer_s_ = 0.0;
    return false;
  }

  // 指令本身几乎为零（例如正常等待或减速停稳）时不计为卡腿
  const double cmd_speed = std::hypot(cmd.vx, cmd.vy);
  if (cmd_speed < cfg_.stuck_min_cmd_speed &&
      std::abs(cmd.wz) < cfg_.stuck_min_cmd_speed) {
    has_progress_anchor_ = false;
    stuck_timer_s_ = 0.0;
    return false;
  }

  if (!has_progress_anchor_) {
    progress_anchor_ = pose;
    has_progress_anchor_ = true;
    stuck_timer_s_ = 0.0;
    return false;
  }

  // 只要位姿有明显前进或转向，就刷新锚点并清零停滞计时器
  const double moved =
      std::hypot(pose.x - progress_anchor_.x, pose.y - progress_anchor_.y);
  const double turned = std::abs(normalizeAngle(pose.yaw - progress_anchor_.yaw));
  if (moved >= cfg_.stuck_min_progress_m || turned >= cfg_.stuck_min_yaw_rad) {
    progress_anchor_ = pose;
    stuck_timer_s_ = 0.0;
    return false;
  }

  stuck_timer_s_ += dt;
  return stuck_timer_s_ >= cfg_.stuck_timeout_s;
}

void RecoveryManager::start(const Pose2D& pose, const GridMap& map,
                            double robot_radius, bool physical_stuck) {
  if (!cfg_.enabled) {
    level_ = RecoveryLevel::NONE;
    return;
  }
  if (active()) {
    return;  // 已在自救流程中，不重复重置级别
  }
  physical_stuck_ = physical_stuck;
  retry_count_ = 0;
  level_ = RecoveryLevel::NONE;
  advanceLevel(pose, map, robot_radius);
}

VelocityCmd RecoveryManager::worldVelToBodyCmd(double vx_w, double vy_w,
                                               double yaw, double speed,
                                               bool omni_mode) {
  const double norm = std::hypot(vx_w, vy_w);
  if (norm <= 1.0e-6) {
    return VelocityCmd{};
  }
  const double ux = vx_w / norm;
  const double uy = vy_w / norm;

  // 世界方向矢量投影到机器人本体坐标系 (base_link: X前、Y左)
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  const double bx = cy * ux + sy * uy;
  const double by = -sy * ux + cy * uy;

  VelocityCmd cmd;
  if (omni_mode) {
    // 全向底盘/四足：直接沿最短逃逸方向平移，无需大幅扭转机身
    cmd.vx = speed * bx;
    cmd.vy = speed * by;
    cmd.wz = 0.0;
  } else {
    // 差速底盘：安全区在后方则直接倒车脱困，同时小幅转向对准逃逸方向
    cmd.vx = (bx >= 0.0) ? speed : -speed;
    cmd.vy = 0.0;
    const double heading_err = (bx >= 0.0) ? std::atan2(by, bx)
                                           : std::atan2(-by, -bx);
    cmd.wz = std::clamp(1.2 * heading_err, -0.6, 0.6);
  }
  return cmd;
}

bool RecoveryManager::pickBacktrackTarget(const Pose2D& pose,
                                          Pose2D& target_out) const {
  if (breadcrumbs_.empty()) {
    return false;
  }
  // 从最近的安全面包屑往回找，挑选约 backtrack_dist 处的安全退点
  target_out = breadcrumbs_.front();
  for (auto it = breadcrumbs_.rbegin(); it != breadcrumbs_.rend(); ++it) {
    const double d = std::hypot(it->x - pose.x, it->y - pose.y);
    target_out = *it;
    if (d >= cfg_.backtrack_dist) {
      return true;
    }
  }
  return std::hypot(target_out.x - pose.x, target_out.y - pose.y) > 0.05;
}

bool RecoveryManager::advanceLevel(const Pose2D& pose, const GridMap& map,
                                   double robot_radius) {
  level_elapsed_s_ = 0.0;
  clear_sent_ = false;
  bool skip_wait_once = (level_ == RecoveryLevel::NONE && physical_stuck_);

  // 按顺序循环尝试各级白名单动作：CLEAR_AND_WAIT -> ESDF_ESCAPE -> BACKTRACK -> SPIN_RESCAN
  for (int guard = 0; guard < 8; ++guard) {
    switch (level_) {
      case RecoveryLevel::NONE:
        level_ = RecoveryLevel::CLEAR_AND_WAIT;
        break;
      case RecoveryLevel::CLEAR_AND_WAIT:
        level_ = RecoveryLevel::ESDF_ESCAPE;
        break;
      case RecoveryLevel::ESDF_ESCAPE:
        level_ = RecoveryLevel::BACKTRACK;
        break;
      case RecoveryLevel::BACKTRACK:
        level_ = RecoveryLevel::SPIN_RESCAN;
        break;
      case RecoveryLevel::SPIN_RESCAN:
        if (++retry_count_ >= cfg_.max_retries) {
          level_ = RecoveryLevel::NONE;
          return false;
        }
        level_ = RecoveryLevel::CLEAR_AND_WAIT;
        break;
    }

    // 校验当前候选级别是否满足执行条件与关卡白名单
    if (level_ == RecoveryLevel::CLEAR_AND_WAIT) {
      if (skip_wait_once) {
        skip_wait_once = false;  // 物理卡腿首次跳过干等，直接尝试挪动脱钩
        continue;
      }
      return true;
    }
    if (level_ == RecoveryLevel::ESDF_ESCAPE) {
      float dist = 0.0f, gx = 0.0f, gy = 0.0f;
      if (cfg_.allow_esdf_escape &&
          map.getESDFWithGrad(pose.x, pose.y, dist, gx, gy) &&
          static_cast<double>(dist) <
              robot_radius + cfg_.escape_clearance_margin &&
          std::hypot(gx, gy) > 1.0e-3f) {
        return true;
      }
      continue;
    }
    if (level_ == RecoveryLevel::BACKTRACK) {
      if (cfg_.allow_backtrack &&
          pickBacktrackTarget(pose, backtrack_target_)) {
        return true;
      }
      continue;
    }
    if (level_ == RecoveryLevel::SPIN_RESCAN) {
      if (cfg_.allow_spin) {
        return true;
      }
      continue;
    }
  }

  level_ = RecoveryLevel::NONE;
  return false;
}

RecoveryAction RecoveryManager::step(const Pose2D& pose, const GridMap& map,
                                     double robot_radius, double dt,
                                     bool omni_mode) {
  RecoveryAction act;
  act.request_high_step_gait = physical_stuck_;

  if (!cfg_.enabled || level_ == RecoveryLevel::NONE) {
    act.exhausted = true;
    return act;
  }

  level_elapsed_s_ += std::max(0.0, dt);

  switch (level_) {
    case RecoveryLevel::CLEAR_AND_WAIT:
      // 首次进入立刻清掉局部鬼影噪点，原地静止积帧后触发重规划
      if (!clear_sent_) {
        act.request_clear_prior = true;
        clear_sent_ = true;
      }
      if (level_elapsed_s_ >= cfg_.wait_rescan_s) {
        act.request_replan = true;
        if (!advanceLevel(pose, map, robot_radius)) {
          act.exhausted = true;
        }
      }
      return act;

    case RecoveryLevel::ESDF_ESCAPE: {
      // 沿 Signed ESDF 正梯度（距离障碍最快增大的方向）低速挪回自由空间
      float dist = 0.0f, gx = 0.0f, gy = 0.0f;
      const bool valid = map.getESDFWithGrad(pose.x, pose.y, dist, gx, gy);
      const double target_clear = robot_radius + cfg_.escape_clearance_margin;

      if (!valid || static_cast<double>(dist) >= target_clear ||
          std::hypot(gx, gy) <= 1.0e-3f ||
          level_elapsed_s_ >= cfg_.escape_timeout_s) {
        act.request_replan = true;
        if (!advanceLevel(pose, map, robot_radius)) {
          act.exhausted = true;
        }
        return act;
      }
      act.cmd = worldVelToBodyCmd(gx, gy, pose.yaw, cfg_.escape_speed, omni_mode);
      return act;
    }

    case RecoveryLevel::BACKTRACK: {
      // 朝历史安全面包屑点低速直线退回，保证不掉下窄桥、不撞盲区障碍
      const double dx = backtrack_target_.x - pose.x;
      const double dy = backtrack_target_.y - pose.y;
      const double dist = std::hypot(dx, dy);
      if (dist <= 0.06 || level_elapsed_s_ >= cfg_.escape_timeout_s) {
        act.request_replan = true;
        if (!advanceLevel(pose, map, robot_radius)) {
          act.exhausted = true;
        }
        return act;
      }
      act.cmd = worldVelToBodyCmd(dx, dy, pose.yaw, cfg_.escape_speed, omni_mode);
      return act;
    }

    case RecoveryLevel::SPIN_RESCAN:
      // 小幅原地旋转重扫周围盲区，结束后尝试重新规划
      if (level_elapsed_s_ >= cfg_.spin_duration_s) {
        act.request_replan = true;
        if (!advanceLevel(pose, map, robot_radius)) {
          act.exhausted = true;
        }
        return act;
      }
      act.cmd.wz = cfg_.spin_speed;
      return act;

    case RecoveryLevel::NONE:
    default:
      act.exhausted = true;
      return act;
  }
}

}  // namespace my_nav
