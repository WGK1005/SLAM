#include "my_nav/nav_engine.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace my_nav {

namespace {

std::size_t findClosestPathIndex(const std::vector<Point2D>& path,
                                 const Pose2D& pose) {
  std::size_t best_i = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < path.size(); ++i) {
    const double dx = path[i].x - pose.x;
    const double dy = path[i].y - pose.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_i = i;
    }
  }
  return best_i;
}

std::vector<Point2D> resamplePathHorizon(const std::vector<Point2D>& src,
                                         double step, double horizon) {
  std::vector<Point2D> out;
  if (src.size() < 2 || step <= 1.0e-6 || horizon <= 1.0e-6) {
    return out;
  }

  out.push_back(src.front());
  double total_len = 0.0;
  double accum = 0.0;
  Point2D prev = src.front();

  for (std::size_t i = 1; i < src.size(); ++i) {
    const Point2D curr = src[i];
    double dx = curr.x - prev.x;
    double dy = curr.y - prev.y;
    double seg_len = std::hypot(dx, dy);
    if (seg_len <= 1.0e-9) {
      continue;
    }
    while (accum + seg_len >= step) {
      const double ratio = (step - accum) / seg_len;
      const Point2D p_new{prev.x + ratio * dx, prev.y + ratio * dy};
      total_len += step;
      if (total_len > horizon + 1.0e-6) {
        return out;
      }
      out.push_back(p_new);
      prev = p_new;
      dx = curr.x - prev.x;
      dy = curr.y - prev.y;
      seg_len = std::hypot(dx, dy);
      accum = 0.0;
    }
    accum += seg_len;
    prev = curr;
  }

  if (total_len + accum <= horizon &&
      std::hypot(src.back().x - out.back().x, src.back().y - out.back().y) >
          1.0e-4) {
    out.push_back(src.back());
  }
  return out;
}

}  // namespace

NavEngine::NavEngine(const NavConfig& cfg)
    : cfg_(cfg),
      planner_(cfg.planner),
      optimizer_(cfg.optimizer),
      tracker_(cfg.tracker),
      mppi_(cfg.mppi),
      cloud_window_(cfg.cloud_preprocess),
      ground_segmentor_(cfg.ground_segmentor),
      elevation_analyzer_(cfg.elevation_costmap),
      recovery_(cfg.recovery) {}

void NavEngine::setConfig(const NavConfig& cfg) {
  cfg_ = cfg;
  planner_.setConfig(cfg_.planner);
  optimizer_.setConfig(cfg_.optimizer);
  tracker_.setConfig(cfg_.tracker);
  mppi_.setConfig(cfg_.mppi);
  cloud_window_.setConfig(cfg_.cloud_preprocess);
  ground_segmentor_.setConfig(cfg_.ground_segmentor);
  elevation_analyzer_.setConfig(cfg_.elevation_costmap);
  recovery_.setConfig(cfg_.recovery);
}

const GroundSegmentationResult& NavEngine::ingestPointCloud(
    const std::vector<Point3D>& world_points, const Pose3D& robot_pose) {
  const auto fused = cloud_window_.pushAndFuse(world_points, robot_pose);
  last_seg_ = ground_segmentor_.segment(fused, robot_pose);
  const double ground_ref_z = last_seg_.has_estimated_ground_z
                                  ? last_seg_.estimated_ground_z
                                  : robot_pose.z;
  map_.updateFromSegmentedPoints(
      last_seg_.ground_points, last_seg_.non_ground_points, ground_ref_z,
      cfg_.min_obstacle_height, cfg_.max_obstacle_height,
      cfg_.min_obstacle_points_per_cell);
  map_.computeESDF();
  return last_seg_;
}

ElevationAnalysisResult NavEngine::loadGlobalElevationMap(
    const ElevationGrid& global_elev, double map_resolution) {
  const double res = map_resolution > 1.0e-4 ? map_resolution : 0.05;
  const int w = std::max(
      1, static_cast<int>(std::ceil(
             (static_cast<double>(global_elev.width) * global_elev.resolution) /
             res)));
  const int h = std::max(
      1, static_cast<int>(std::ceil(
             (static_cast<double>(global_elev.height) * global_elev.resolution) /
             res)));
  map_.init(w, h, res, global_elev.origin_x, global_elev.origin_y);
  const ElevationAnalysisResult analysis = elevation_analyzer_.analyze(global_elev);
  elevation_analyzer_.applyToGridMap(analysis, map_, true);
  map_.saveStaticPrior();
  return analysis;
}

bool NavEngine::ingestLocalElevationMap(const ElevationGrid& local_elev,
                                        const Pose2D& current_pose) {
  if (map_.hasStaticPrior()) {
    map_.restoreStaticPrior();
  }
  const ElevationAnalysisResult analysis = elevation_analyzer_.analyze(local_elev);
  elevation_analyzer_.applyToGridMap(analysis, map_, true);

  if (state_ == NavState::RUNNING && cfg_.enable_dynamic_replan &&
      isActivePathBlocked(current_pose)) {
    if (!setGoal(current_pose, goal_) && cfg_.recovery.enabled) {
      recovery_.start(current_pose, map_, cfg_.planner.robot_radius, false);
      if (recovery_.active()) {
        state_ = NavState::RECOVERING;
      }
    }
    return true;
  }
  return false;
}

bool NavEngine::isActivePathBlocked(const Pose2D& current_pose) const {
  if (active_path_.empty() || map_.width() <= 0 || map_.height() <= 0) {
    return false;
  }

  const std::size_t start_i = findClosestPathIndex(active_path_, current_pose);
  const double check_step = std::max(0.02, 0.5 * map_.resolution());
  const float req_r = cfg_.planner.robot_radius;

  auto checkPoint = [this, req_r](const Point2D& p) {
    int gx = 0;
    int gy = 0;
    if (!map_.worldToGrid(p.x, p.y, gx, gy)) {
      return true;
    }
    return !map_.isFreeForRobot(gx, gy, req_r);
  };

  if (checkPoint(active_path_[start_i])) {
    return true;
  }

  double arc = 0.0;
  for (std::size_t i = start_i; i + 1 < active_path_.size(); ++i) {
    const Point2D& a = active_path_[i];
    const Point2D& b = active_path_[i + 1];
    const double seg_len = std::hypot(b.x - a.x, b.y - a.y);
    const int n_sub = std::max(1, static_cast<int>(std::ceil(seg_len / check_step)));
    for (int s = 1; s <= n_sub; ++s) {
      const double ratio = static_cast<double>(s) / static_cast<double>(n_sub);
      const Point2D pt{a.x + ratio * (b.x - a.x), a.y + ratio * (b.y - a.y)};
      if (checkPoint(pt)) {
        return true;
      }
      if (arc + ratio * seg_len >= cfg_.replan_check_horizon) {
        return false;
      }
    }
    arc += seg_len;
  }
  return false;
}

LocomotionCommand NavEngine::buildLocomotionCommand(
    const Pose2D& current_pose, const VelocityCmd& cmd_vel) const {
  LocomotionCommand out;
  out.cmd_vel = cmd_vel;
  out.state = state_;
  out.current_terrain = map_.getTerrainTypeWorld(current_pose.x, current_pose.y);

  std::vector<Point2D> src_pts;
  if (cfg_.tracker_type == TrackerType::MPPI &&
      mppi_.predictedTrajectory().size() >= 2) {
    src_pts.reserve(mppi_.predictedTrajectory().size() + active_path_.size() +
                    1);
    src_pts.push_back(Point2D{current_pose.x, current_pose.y});
    for (const auto& p : mppi_.predictedTrajectory()) {
      src_pts.push_back(Point2D{p.x, p.y});
    }
    if (active_path_.size() >= 2) {
      const Pose2D tail_pose{src_pts.back().x, src_pts.back().y, 0.0};
      const std::size_t tail_i = findClosestPathIndex(active_path_, tail_pose);
      for (std::size_t i = tail_i + 1; i < active_path_.size(); ++i) {
        src_pts.push_back(active_path_[i]);
      }
    }
  } else if (active_path_.size() >= 2) {
    const std::size_t start_i = findClosestPathIndex(active_path_, current_pose);
    src_pts.reserve(active_path_.size() - start_i + 1);
    src_pts.push_back(Point2D{current_pose.x, current_pose.y});
    for (std::size_t i = start_i; i < active_path_.size(); ++i) {
      src_pts.push_back(active_path_[i]);
    }
  }

  const auto resampled = resamplePathHorizon(src_pts, cfg_.local_path_step,
                                             cfg_.local_path_horizon);
  if (resampled.size() < 2) {
    return out;
  }

  const double robot_z =
      static_cast<double>(map_.getElevationWorld(current_pose.x, current_pose.y));
  const double cy = std::cos(current_pose.yaw);
  const double sy = std::sin(current_pose.yaw);

  out.local_path_map.resize(resampled.size());
  out.local_path_base.resize(resampled.size());

  for (std::size_t i = 0; i < resampled.size(); ++i) {
    double yaw = current_pose.yaw;
    if (i + 1 < resampled.size()) {
      const double dx = resampled[i + 1].x - resampled[i].x;
      const double dy = resampled[i + 1].y - resampled[i].y;
      if (std::hypot(dx, dy) > 1.0e-6) {
        yaw = std::atan2(dy, dx);
      }
    } else if (i > 0) {
      yaw = out.local_path_map[i - 1].yaw;
    }

    const double wz =
        static_cast<double>(map_.getElevationWorld(resampled[i].x, resampled[i].y));
    const TerrainType tt =
        map_.getTerrainTypeWorld(resampled[i].x, resampled[i].y);

    out.local_path_map[i] = LocalPathPoint{resampled[i].x, resampled[i].y, wz,
                                           yaw, tt};

    const double dx_r = resampled[i].x - current_pose.x;
    const double dy_r = resampled[i].y - current_pose.y;
    out.local_path_base[i] = LocalPathPoint{
        cy * dx_r + sy * dy_r,
        -sy * dx_r + cy * dy_r,
        wz - robot_z,
        normalizeAngle(yaw - current_pose.yaw),
        tt,
    };
  }

  // 从 base_link 路径选取最接近 lookahead_goal_dist 的前瞻点
  double accum_arc = 0.0;
  std::size_t la_idx = out.local_path_base.size() - 1;
  for (std::size_t i = 1; i < out.local_path_base.size(); ++i) {
    accum_arc += std::hypot(
        out.local_path_base[i].x - out.local_path_base[i - 1].x,
        out.local_path_base[i].y - out.local_path_base[i - 1].y);
    if (accum_arc >= cfg_.lookahead_goal_dist) {
      la_idx = i;
      break;
    }
  }
  out.lookahead_goal_base = Pose2D{out.local_path_base[la_idx].x,
                                   out.local_path_base[la_idx].y,
                                   out.local_path_base[la_idx].yaw};
  out.valid = true;
  return out;
}

bool NavEngine::setGoal(const Pose2D& current_pose, const Point2D& goal) {
  goal_ = goal;
  const Point2D start{current_pose.x, current_pose.y};
  last_plan_ = planner_.plan(map_, start, goal);

  if (!last_plan_.success) {
    active_path_.clear();
    tracker_.clearPath();
    mppi_.clearPath();
    // 若仅因起点蹭进膨胀区而规划失败且开启自救，自动切入 RECOVERING 挪出再重规划
    int sx = 0, sy = 0;
    const bool start_in_inflation =
        map_.worldToGrid(start.x, start.y, sx, sy) &&
        !map_.isFreeForRobot(sx, sy, cfg_.planner.robot_radius);
    if (cfg_.recovery.enabled && start_in_inflation) {
      recovery_.start(current_pose, map_, cfg_.planner.robot_radius, false);
      state_ = recovery_.active() ? NavState::RECOVERING : NavState::FAILED;
    } else {
      state_ = NavState::FAILED;
    }
    return false;
  }

  std::vector<Point2D> active_path =
      !last_plan_.simplified_path.empty() ? last_plan_.simplified_path
                                          : last_plan_.raw_path;

  if (cfg_.enable_path_optimizer && last_plan_.raw_path.size() >= 2) {
    const auto t0 = std::chrono::steady_clock::now();
    const OptimizePathResult opt =
        optimizer_.optimize(map_, last_plan_.raw_path);
    const auto t1 = std::chrono::steady_clock::now();
    last_plan_.optimize_time_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    if (opt.success && opt.path.size() >= 2) {
      last_plan_.optimized_path = opt.path;
      active_path = last_plan_.optimized_path;
    }
  }

  active_path_ = active_path;
  tracker_.setPath(active_path_);
  mppi_.setPath(active_path_);
  recovery_.reset(false);
  state_ = NavState::RUNNING;
  return true;
}

void NavEngine::cancel() {
  state_ = NavState::IDLE;
  active_path_.clear();
  tracker_.clearPath();
  mppi_.clearPath();
  recovery_.reset(true);
}

VelocityCmd NavEngine::stepRecovery(const Pose2D& current_pose) {
  const bool omni = (cfg_.tracker_type == TrackerType::MPPI)
                        ? cfg_.mppi.omni_mode
                        : cfg_.tracker.omni_mode;
  const RecoveryAction act = recovery_.step(
      current_pose, map_, cfg_.planner.robot_radius, cfg_.mppi.model_dt, omni);

  if (act.request_clear_prior && map_.hasStaticPrior()) {
    map_.restoreStaticPrior();
    map_.computeESDF();
  }
  if (act.request_replan) {
    if (setGoal(current_pose, goal_)) {
      return VelocityCmd{};  // 重规划成功，下一周期立即恢复正常 RUNNING
    }
  }
  if (act.exhausted || !recovery_.active()) {
    state_ = NavState::FAILED;
    return VelocityCmd{};
  }
  return act.cmd;
}

VelocityCmd NavEngine::step(const Pose2D& current_pose) {
  if (state_ == NavState::RECOVERING) {
    return stepRecovery(current_pose);
  }
  VelocityCmd cmd{};
  if (state_ != NavState::RUNNING) {
    return cmd;
  }

  recovery_.recordSafePose(current_pose, map_, cfg_.planner.robot_radius);

  bool reached = false;
  bool ok = false;
  if (cfg_.tracker_type == TrackerType::MPPI) {
    ok = mppi_.computeVelocity(&map_, current_pose, cmd, reached);
  } else {
    ok = tracker_.computeVelocity(current_pose, cmd, reached);
  }

  if (reached) {
    state_ = NavState::REACHED;
    recovery_.reset(false);
    return VelocityCmd{};
  }
  const bool phys_stuck =
      ok && recovery_.checkProgressStuck(current_pose, cmd, cfg_.mppi.model_dt);
  if (!ok || phys_stuck) {
    if (cfg_.recovery.enabled) {
      recovery_.start(current_pose, map_, cfg_.planner.robot_radius, phys_stuck);
      if (recovery_.active()) {
        state_ = NavState::RECOVERING;
        return stepRecovery(current_pose);
      }
    }
    state_ = NavState::FAILED;
    return VelocityCmd{};
  }
  return cmd;
}

VelocityCmd NavEngine::step(const Pose2D& current_pose,
                            const VelocityCmd& current_vel) {
  if (state_ == NavState::RECOVERING) {
    return stepRecovery(current_pose);
  }
  VelocityCmd cmd{};
  if (state_ != NavState::RUNNING) {
    return cmd;
  }

  recovery_.recordSafePose(current_pose, map_, cfg_.planner.robot_radius);

  bool reached = false;
  bool ok = false;
  if (cfg_.tracker_type == TrackerType::MPPI) {
    ok = mppi_.computeVelocity(&map_, current_pose, current_vel, cmd, reached);
  } else {
    ok = tracker_.computeVelocity(current_pose, cmd, reached);
  }

  if (reached) {
    state_ = NavState::REACHED;
    recovery_.reset(false);
    return VelocityCmd{};
  }
  const bool phys_stuck =
      ok && recovery_.checkProgressStuck(current_pose, cmd, cfg_.mppi.model_dt);
  if (!ok || phys_stuck) {
    if (cfg_.recovery.enabled) {
      recovery_.start(current_pose, map_, cfg_.planner.robot_radius, phys_stuck);
      if (recovery_.active()) {
        state_ = NavState::RECOVERING;
        return stepRecovery(current_pose);
      }
    }
    state_ = NavState::FAILED;
    return VelocityCmd{};
  }
  return cmd;
}

}  // namespace my_nav
