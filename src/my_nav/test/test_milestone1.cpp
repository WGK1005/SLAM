#include <cmath>
#include <filesystem>
#include <iostream>

#include "my_nav/nav_engine.hpp"

namespace {

#define EXPECT_TRUE(cond)                                                     \
  do {                                                                        \
    if (!(cond)) {                                                            \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " -> " #cond   \
                << "\n";                                                      \
      return false;                                                           \
    }                                                                         \
  } while (0)

#define EXPECT_NEAR(a, b, eps)                                                \
  do {                                                                        \
    const double va = static_cast<double>(a);                                 \
    const double vb = static_cast<double>(b);                                 \
    if (std::abs(va - vb) > (eps)) {                                          \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " -> |" << va  \
                << " - " << vb << "| > " << (eps) << "\n";                    \
      return false;                                                           \
    }                                                                         \
  } while (0)

bool testESDF() {
  my_nav::GridMap map;
  map.init(200, 200, 0.05, 0.0, 0.0);  // 10m x 10m
  // 在 x = 5.0m 处放置一堵竖墙 (x in [4.95, 5.05], y in [0.0, 10.0])
  map.setRectOccupied(4.95, 0.0, 5.05, 10.0, true);
  map.computeESDF();

  // 墙体内部 ESDF 必须为 0
  EXPECT_NEAR(map.getESDFWorld(5.00, 5.00), 0.0, 1e-4);

  // 距离墙体 1.0m（x = 3.975 或 6.025）处 ESDF 应接近 1.0m
  // 墙体覆盖 gx = 99, 100, 101（中心 4.975, 5.025, 5.075）；gx = 79 中心 3.975，距 gx=99 正好 20 格 = 1.00m
  const my_nav::Point2D p_away = map.gridToWorld(79, 100);
  EXPECT_NEAR(map.getESDFWorld(p_away.x, p_away.y), 1.00, 0.06);

  std::cout << "[PASS] testESDF\n";
  return true;
}

bool testAStarAndLOS() {
  my_nav::GridMap map;
  map.init(200, 200, 0.05, 0.0, 0.0);  // 10m x 10m
  // 构造一道 U 形/半封闭障碍墙，迫使路径绕行
  map.setRectOccupied(4.5, 1.5, 4.8, 7.5, true);
  map.setRectOccupied(2.5, 7.2, 4.8, 7.5, true);
  map.computeESDF();

  my_nav::AStarConfig cfg;
  cfg.robot_radius = 0.25f;
  my_nav::AStarPlanner planner(cfg);

  const my_nav::Point2D start{1.0, 2.0};
  const my_nav::Point2D goal{8.5, 7.5};
  const my_nav::PlanResult res = planner.plan(map, start, goal);

  EXPECT_TRUE(res.success);
  EXPECT_TRUE(res.raw_path.size() > 10);
  EXPECT_TRUE(res.simplified_path.size() >= 2);
  EXPECT_TRUE(res.simplified_path.size() < res.raw_path.size());

  for (const auto& pt : res.raw_path) {
    EXPECT_TRUE(map.getESDFWorld(pt.x, pt.y) >= cfg.robot_radius - 1e-4f);
  }
  for (const auto& pt : res.simplified_path) {
    EXPECT_TRUE(map.getESDFWorld(pt.x, pt.y) >= cfg.robot_radius - 1e-4f);
  }

  std::cout << "[PASS] testAStarAndLOS (raw=" << res.raw_path.size()
            << ", simplified=" << res.simplified_path.size()
            << ", time=" << res.plan_time_ms << " ms)\n";
  return true;
}

bool runClosedLoopSim(bool omni_mode) {
  my_nav::NavConfig cfg;
  cfg.planner.robot_radius = 0.25f;
  cfg.tracker.lookahead_dist = 0.55;
  cfg.tracker.max_vx = 1.0;
  cfg.tracker.max_vy = 0.6;
  cfg.tracker.max_wz = 1.8;
  cfg.tracker.goal_tolerance = 0.15;
  cfg.tracker.omni_mode = omni_mode;

  my_nav::NavEngine engine(cfg);
  engine.map().init(200, 200, 0.05, 0.0, 0.0);
  // 中间放两块交错障碍，测试绕障与连续跟踪
  engine.map().setRectOccupied(3.2, 0.0, 3.6, 6.2, true);
  engine.map().setRectOccupied(6.2, 3.8, 6.6, 10.0, true);
  engine.map().computeESDF();

  my_nav::Pose2D pose{1.0, 1.5, 0.0};
  const my_nav::Point2D goal{8.5, 8.0};
  EXPECT_TRUE(engine.setGoal(pose, goal));
  EXPECT_TRUE(engine.state() == my_nav::NavState::RUNNING);

  const double dt = 0.05;  // 20Hz 控制周期
  double min_esdf = 1e9;
  for (int step = 0; step < 600; ++step) {
    const my_nav::VelocityCmd cmd = engine.step(pose);
    // 运动学前向积分（本体速度转世界速度）
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    pose.x += (c * cmd.vx - s * cmd.vy) * dt;
    pose.y += (s * cmd.vx + c * cmd.vy) * dt;
    pose.yaw = my_nav::normalizeAngle(pose.yaw + cmd.wz * dt);

    min_esdf = std::min(min_esdf,
                        static_cast<double>(engine.map().getESDFWorld(pose.x, pose.y)));
    if (engine.state() == my_nav::NavState::REACHED) {
      break;
    }
  }

  const double final_dist = std::hypot(goal.x - pose.x, goal.y - pose.y);
  EXPECT_TRUE(engine.state() == my_nav::NavState::REACHED);
  EXPECT_TRUE(final_dist <= 0.16);
  EXPECT_TRUE(min_esdf >= cfg.planner.robot_radius - 0.05);

  std::cout << "[PASS] runClosedLoopSim(omni=" << (omni_mode ? "true" : "false")
            << ") final_dist=" << final_dist << " m, min_esdf=" << min_esdf
            << " m\n";
  return true;
}

bool testRealLabPGMSmoke() {
  const std::string pgm_path =
      "/home/wgk/decision_planning/SCU-TDT-V1/maps/lab_map_1021.pgm";
  if (!std::filesystem::exists(pgm_path)) {
    std::cout << "[SKIP] lab_map_1021.pgm not found\n";
    return true;
  }

  my_nav::GridMap map;
  EXPECT_TRUE(map.loadFromPGM(pgm_path, 0.05, -10.0, -10.0));
  EXPECT_TRUE(map.width() > 0 && map.height() > 0);

  std::cout << "[PASS] testRealLabPGMSmoke (" << map.width() << "x"
            << map.height() << ")\n";
  return true;
}

bool testSignedESDFAndGradient() {
  my_nav::GridMap map;
  map.init(200, 200, 0.05, 0.0, 0.0);
  // x in [4.5, 5.5] (20格厚墙) 放置障碍，检验内部负值与向外梯度
  map.setRectOccupied(4.50, 0.0, 5.50, 10.0, true);
  map.computeESDF();

  float d_out = 0.0f, gx_out = 0.0f, gy_out = 0.0f;
  EXPECT_TRUE(map.getESDFWithGrad(3.50, 5.00, d_out, gx_out, gy_out));
  EXPECT_TRUE(d_out > 0.8f);
  EXPECT_TRUE(gx_out < -0.9f);  // 向左远离墙体，x增大则距离减小，故 grad_x < 0

  float d_in = 0.0f, gx_in = 0.0f, gy_in = 0.0f;
  EXPECT_TRUE(map.getESDFWithGrad(5.00, 5.00, d_in, gx_in, gy_in));
  EXPECT_TRUE(d_in < -0.35f);

  std::cout << "[PASS] testSignedESDFAndGradient (d_out=" << d_out
            << ", gx_out=" << gx_out << ", d_in=" << d_in << ")\n";
  return true;
}

bool testBSplineLbfgsOptimizer() {
  my_nav::GridMap map;
  map.init(200, 200, 0.05, 0.0, 0.0);
  map.setRectOccupied(4.2, 0.0, 4.6, 6.0, true);
  map.setRectOccupied(6.2, 4.0, 6.6, 10.0, true);
  map.computeESDF();

  my_nav::AStarConfig a_cfg;
  a_cfg.robot_radius = 0.25f;
  my_nav::AStarPlanner planner(a_cfg);
  const auto plan = planner.plan(map, {1.0, 1.5}, {8.5, 8.0});
  EXPECT_TRUE(plan.success);

  my_nav::BSplineOptimizerConfig opt_cfg;
  opt_cfg.obstacle_dist = 0.45;
  my_nav::BSplineOptimizer opt(opt_cfg);
  const auto opt_res = opt.optimize(map, plan.raw_path);
  EXPECT_TRUE(opt_res.success);
  EXPECT_TRUE(opt_res.path.size() >= 10);

  double min_d = 1e9;
  for (const auto& pt : opt_res.path) {
    min_d = std::min(min_d, static_cast<double>(map.getSignedESDFWorld(pt.x, pt.y)));
  }
  EXPECT_TRUE(min_d >= 0.24);
  std::cout << "[PASS] testBSplineLbfgsOptimizer (pts=" << opt_res.path.size()
            << ", min_signed_esdf=" << min_d << ")\n";
  return true;
}

bool runMPPIClosedLoopSim(bool omni_mode) {
  my_nav::NavConfig cfg;
  cfg.planner.robot_radius = 0.25f;
  cfg.tracker_type = my_nav::TrackerType::MPPI;
  cfg.enable_path_optimizer = true;
  cfg.mppi.omni_mode = omni_mode;
  cfg.mppi.max_vx = 0.9;
  cfg.mppi.max_vy = 0.6;
  cfg.mppi.max_wz = 1.6;
  cfg.mppi.robot_radius = 0.25;
  cfg.mppi.goal_tolerance = 0.18;
  cfg.mppi.batch_size = 160;
  cfg.mppi.time_steps = 25;

  my_nav::NavEngine engine(cfg);
  engine.map().init(200, 200, 0.05, 0.0, 0.0);
  engine.map().setRectOccupied(3.4, 0.0, 3.8, 5.8, true);
  engine.map().setRectOccupied(6.2, 4.2, 6.6, 10.0, true);
  engine.map().computeESDF();

  my_nav::Pose2D pose{1.0, 1.5, 0.0};
  const my_nav::Point2D goal{8.5, 8.0};
  EXPECT_TRUE(engine.setGoal(pose, goal));
  EXPECT_TRUE(!engine.lastPlan().optimized_path.empty());

  const double dt = cfg.mppi.model_dt;
  my_nav::VelocityCmd cur_vel{};
  double min_esdf = 1e9;
  for (int step = 0; step < 1200; ++step) {
    const my_nav::VelocityCmd cmd = engine.step(pose, cur_vel);
    cur_vel = cmd;
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    pose.x += (c * cmd.vx - s * cmd.vy) * dt;
    pose.y += (s * cmd.vx + c * cmd.vy) * dt;
    pose.yaw = my_nav::normalizeAngle(pose.yaw + cmd.wz * dt);

    min_esdf = std::min(
        min_esdf, static_cast<double>(engine.map().getSignedESDFWorld(pose.x, pose.y)));
    if (engine.state() == my_nav::NavState::REACHED) {
      break;
    }
  }

  const double final_dist = std::hypot(goal.x - pose.x, goal.y - pose.y);
  EXPECT_TRUE(engine.state() == my_nav::NavState::REACHED);
  EXPECT_TRUE(final_dist <= 0.20);
  EXPECT_TRUE(min_esdf >= 0.18);
  std::cout << "[PASS] runMPPIClosedLoopSim(omni=" << (omni_mode ? "true" : "false")
            << ") final_dist=" << final_dist << " m, min_esdf=" << min_esdf
            << " m\n";
  return true;
}

bool testGroundSegmentorAndGridIngest() {
  my_nav::NavConfig cfg;
  cfg.cloud_preprocess.crop_max_z = 0.8;  // 验证可裁掉上方 0.8m 以上的限高顶棚
  cfg.ground_segmentor.max_z = 0.8;
  my_nav::NavEngine engine(cfg);
  engine.map().init(200, 200, 0.05, -5.0, -5.0);

  std::vector<my_nav::Point3D> cloud;
  // 构造 [-4, 4] x [-4, 4] 地面点（含轻微坡度噪声）
  for (double x = -4.0; x <= 4.0; x += 0.15) {
    for (double y = -4.0; y <= 4.0; y += 0.15) {
      cloud.push_back(my_nav::Point3D{static_cast<float>(x),
                                      static_cast<float>(y), 0.0f});
    }
  }
  // 在 (2.0, 0.5) 处放一个立柱障碍物（z in [0.08, 0.60]）
  for (double x = 1.85; x <= 2.15; x += 0.04) {
    for (double y = 0.35; y <= 0.65; y += 0.04) {
      for (double z = 0.08; z <= 0.60; z += 0.08) {
        cloud.push_back(my_nav::Point3D{static_cast<float>(x),
                                        static_cast<float>(y),
                                        static_cast<float>(z)});
      }
    }
  }
  // 在 (1.0, 0.0) 上方 1.2m 处放置高处顶棚（应被 crop_max_z=0.8 滤除，不阻塞通行）
  for (double x = 0.8; x <= 1.2; x += 0.05) {
    for (double y = -0.3; y <= 0.3; y += 0.05) {
      cloud.push_back(my_nav::Point3D{static_cast<float>(x),
                                      static_cast<float>(y), 1.20f});
    }
  }

  my_nav::Pose3D robot_pose{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  const auto& seg = engine.ingestPointCloud(cloud, robot_pose);

  EXPECT_TRUE(seg.has_estimated_ground_z);
  EXPECT_NEAR(seg.estimated_ground_z, 0.0, 0.05);
  EXPECT_TRUE(seg.ground_points.size() > 500);
  EXPECT_TRUE(seg.non_ground_points.size() > 20);

  int gx_obs = 0, gy_obs = 0;
  EXPECT_TRUE(engine.map().worldToGrid(2.0, 0.5, gx_obs, gy_obs));
  EXPECT_TRUE(engine.map().isOccupied(gx_obs, gy_obs));

  int gx_ceil = 0, gy_ceil = 0;
  EXPECT_TRUE(engine.map().worldToGrid(1.0, 0.0, gx_ceil, gy_ceil));
  EXPECT_TRUE(!engine.map().isOccupied(gx_ceil, gy_ceil));

  std::cout << "[PASS] testGroundSegmentorAndGridIngest (ground="
            << seg.ground_points.size()
            << ", non_ground=" << seg.non_ground_points.size() << ")\n";
  return true;
}

}  // namespace

int main() {
  if (!testESDF()) return 1;
  if (!testAStarAndLOS()) return 1;
  if (!runClosedLoopSim(false)) return 1;
  if (!runClosedLoopSim(true)) return 1;
  if (!testRealLabPGMSmoke()) return 1;
  if (!testSignedESDFAndGradient()) return 1;
  if (!testBSplineLbfgsOptimizer()) return 1;
  if (!runMPPIClosedLoopSim(false)) return 1;
  if (!runMPPIClosedLoopSim(true)) return 1;
  if (!testGroundSegmentorAndGridIngest()) return 1;

  std::cout << "All Milestone 1 & 2 tests PASSED.\n";
  return 0;
}
