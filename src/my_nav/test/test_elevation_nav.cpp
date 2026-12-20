#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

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

bool testStairNotMisclassifiedWithNoiseAndHoles() {
  my_nav::ElevationGrid elev;
  elev.resolution = 0.02;
  elev.width = 300;   // 6.0m
  elev.height = 250;  // 5.0m
  elev.origin_x = 0.0;
  elev.origin_y = 0.0;
  const std::size_t total = static_cast<std::size_t>(elev.width) * elev.height;
  elev.elevation.assign(total, 0.0f);
  elev.validity.assign(total, 2);

  std::mt19937 rng(12345);
  std::normal_distribution<float> gauss(0.0f, 0.008f);
  std::uniform_real_distribution<float> rubble_u(0.0f, 0.18f);

  for (int gy = 0; gy < elev.height; ++gy) {
    for (int gx = 0; gx < elev.width; ++gx) {
      const my_nav::Point2D p = elev.gridToWorld(gx, gy);
      float z = 0.0f;

      // 5层 RC 标准台阶：16cm 阶高 × 30cm 踏面 × 1.2m 宽，接 80cm 高台
      if (p.y >= 1.90 && p.y <= 3.10 && p.x >= 1.50 && p.x <= 4.50) {
        if (p.x < 3.00) {
          const int step =
              static_cast<int>(std::floor((p.x - 1.50) / 0.30)) + 1;
          z = static_cast<float>(std::clamp(step, 1, 5)) * 0.16f;
        } else {
          z = 0.80f;
        }
      }

      // 40cm 实心矮墙
      if (p.x >= 0.80 && p.x <= 1.10 && p.y >= 0.40 && p.y <= 1.00) {
        z = 0.40f;
      }

      // 0~18cm 碎石乱坑区（低矮但极不平整）
      if (p.x >= 3.20 && p.x <= 3.80 && p.y >= 0.40 && p.y <= 1.00) {
        z = rubble_u(rng);
      } else {
        z += gauss(rng);
      }

      // 55度过陡窄阶梯（16cm 高 × 11cm 踏面）
      if (p.x >= 4.60 && p.x <= 5.40 && p.y >= 0.40 && p.y <= 1.20) {
        const int nstep =
            static_cast<int>(std::floor((p.x - 4.60) / 0.11)) + 1;
        z = static_cast<float>(std::clamp(nstep, 1, 5)) * 0.16f + gauss(rng);
      }

      elev.elevation[elev.toIndex(gx, gy)] = z;
    }
  }

  // 注入孤立 35cm 飞点
  const std::vector<std::pair<double, double>> spikes = {
      {1.0, 2.5}, {1.65, 2.5}, {2.25, 2.4}, {3.40, 2.5}, {2.0, 3.8}, {4.0, 3.8}};
  for (const auto& sp : spikes) {
    int gx = 0, gy = 0;
    if (elev.worldToGrid(sp.first, sp.second, gx, gy)) {
      elev.elevation[elev.toIndex(gx, gy)] += 0.35f;
    }
  }

  // 注入若干 2cm 小空洞
  const std::vector<std::pair<double, double>> pinholes = {
      {1.2, 2.5}, {1.95, 2.5}, {2.55, 2.5}, {3.6, 2.5}, {1.5, 3.5}, {3.0, 4.0}};
  for (const auto& ph : pinholes) {
    int gx = 0, gy = 0;
    if (elev.worldToGrid(ph.first, ph.second, gx, gy)) {
      elev.elevation[elev.toIndex(gx, gy)] =
          std::numeric_limits<float>::quiet_NaN();
      elev.validity[elev.toIndex(gx, gy)] = 0;
    }
  }

  my_nav::ElevationCostmapAnalyzer analyzer;
  const auto res = analyzer.analyze(elev);
  EXPECT_TRUE(res.width == elev.width && res.height == elev.height);

  // 验证 1：台阶立面中心必须识别为 STAIR 且不致命
  int stair_risers_ok = 0;
  for (double rx : {1.50, 1.80, 2.10, 2.40, 2.70}) {
    int gx = 0, gy = 0;
    EXPECT_TRUE(elev.worldToGrid(rx, 2.50, gx, gy));
    const std::size_t idx = static_cast<std::size_t>(gy) * res.width + gx;
    EXPECT_TRUE(res.occupancy[idx] == 0);
    if (res.terrain[idx] == my_nav::TerrainType::STAIR &&
        res.traversability[idx] > 0.25f && res.traversability[idx] < 0.85f) {
      ++stair_risers_ok;
    }
  }
  EXPECT_TRUE(stair_risers_ok == 5);

  // 验证 2：40cm 墙边缘、2~5级侧面高落差悬崖、碎石堆、55度陡窄梯均为 LETHAL
  auto checkLethalAt = [&](double wx, double wy) {
    int gx = 0, gy = 0;
    if (!elev.worldToGrid(wx, wy, gx, gy)) {
      return false;
    }
    const std::size_t idx = static_cast<std::size_t>(gy) * res.width + gx;
    return res.occupancy[idx] >= 50 &&
           res.terrain[idx] == my_nav::TerrainType::LETHAL;
  };
  EXPECT_TRUE(checkLethalAt(0.80, 0.70));  // 40cm 墙边缘
  EXPECT_TRUE(checkLethalAt(2.25, 1.90));  // 3 级台阶侧面 48cm 悬崖
  EXPECT_TRUE(checkLethalAt(3.50, 3.10));  // 高台侧面 80cm 悬崖
  EXPECT_TRUE(checkLethalAt(3.50, 0.70));  // 碎石乱石区
  EXPECT_TRUE(checkLethalAt(4.93, 0.80));  // 55度过陡窄阶梯

  // 验证 3：孤立飞点与小空洞区域均已清洗恢复为可通行
  for (const auto& sp : spikes) {
    int gx = 0, gy = 0;
    EXPECT_TRUE(elev.worldToGrid(sp.first, sp.second, gx, gy));
    const std::size_t idx = static_cast<std::size_t>(gy) * res.width + gx;
    EXPECT_TRUE(res.occupancy[idx] == 0);
  }
  for (const auto& ph : pinholes) {
    int gx = 0, gy = 0;
    EXPECT_TRUE(elev.worldToGrid(ph.first, ph.second, gx, gy));
    const std::size_t idx = static_cast<std::size_t>(gy) * res.width + gx;
    EXPECT_TRUE(res.cleaned_validity[idx] >= 1);
    EXPECT_TRUE(res.occupancy[idx] == 0);
  }

  // 验证 4：投影进 5cm GridMap 后 A* 能顺利从平地沿台阶中心爬上 80cm 高台
  my_nav::GridMap map;
  map.init(120, 100, 0.05, 0.0, 0.0);
  analyzer.applyToGridMap(res, map, true);

  my_nav::AStarConfig acfg;
  acfg.robot_radius = 0.25f;
  my_nav::AStarPlanner planner(acfg);
  const my_nav::PlanResult plan =
      planner.plan(map, my_nav::Point2D{0.8, 2.5}, my_nav::Point2D{3.8, 2.5});
  EXPECT_TRUE(plan.success);
  EXPECT_TRUE(plan.raw_path.size() >= 10);
  for (const auto& pt : plan.raw_path) {
    EXPECT_TRUE(map.getESDFWorld(pt.x, pt.y) >= acfg.robot_radius - 1e-4f);
  }

  std::cout << "[PASS] testStairNotMisclassifiedWithNoiseAndHoles\n";
  return true;
}

bool testFlatDetourPreservedByLOSAndBSpline() {
  my_nav::GridMap map;
  map.init(200, 120, 0.05, 0.0, 0.0);  // 10m x 6m

  // 在中间放置一片可通行但代价高的台阶走廊（x in [3.2, 5.2], y in [2.3, 3.7]）
  for (int gy = 0; gy < map.height(); ++gy) {
    for (int gx = 0; gx < map.width(); ++gx) {
      const auto p = map.gridToWorld(gx, gy);
      if (p.x >= 3.2 && p.x <= 5.2 && p.y >= 2.3 && p.y <= 3.7) {
        map.setTraversabilityCost(gx, gy, 0.65f);
        map.setTerrainType(gx, gy, my_nav::TerrainType::STAIR);
      }
    }
  }
  map.computeESDF();

  my_nav::AStarConfig acfg;
  acfg.robot_radius = 0.25f;
  acfg.trav_weight = 6.0f;
  acfg.los_max_trav_increase = 0.15f;
  my_nav::AStarPlanner planner(acfg);

  const my_nav::PlanResult res =
      planner.plan(map, my_nav::Point2D{1.5, 3.0}, my_nav::Point2D{7.0, 3.0});
  EXPECT_TRUE(res.success);

  // A* 与 LOS 抽稀路径都不应穿过台阶腹地
  bool detoured = false;
  for (const auto& pt : res.simplified_path) {
    if (std::abs(pt.y - 3.0) > 0.70) {
      detoured = true;
    }
    EXPECT_TRUE(map.getTraversabilityWorld(pt.x, pt.y) < 0.20f);
  }
  EXPECT_TRUE(detoured);

  // B 样条平滑后同样不能被拉回台阶内部
  my_nav::BSplineOptimizerConfig ocfg;
  ocfg.lambda_traversability = 1.5;
  my_nav::BSplineOptimizer opt(ocfg);
  const auto opt_res = opt.optimize(map, res.raw_path);
  EXPECT_TRUE(opt_res.success);
  for (const auto& pt : opt_res.path) {
    EXPECT_TRUE(map.getTraversabilityWorld(pt.x, pt.y) < 0.35f);
  }

  std::cout << "[PASS] testFlatDetourPreservedByLOSAndBSpline\n";
  return true;
}

bool testMPPISpeedLimitOnStairs() {
  my_nav::MPPIConfig cfg;
  cfg.omni_mode = false;
  cfg.max_vx = 0.85;
  cfg.stair_max_vx = 0.35;
  cfg.enable_terrain_speed_limit = true;
  cfg.stair_trav_threshold = 0.30;
  cfg.batch_size = 160;
  cfg.time_steps = 25;

  std::vector<my_nav::Point2D> path;
  for (int i = 0; i <= 70; ++i) {
    path.push_back(my_nav::Point2D{1.0 + 0.1 * i, 3.0});
  }

  // 1. 纯平地：允许加速到 > stair_max_vx
  my_nav::GridMap flat_map;
  flat_map.init(200, 120, 0.05, 0.0, 0.0);
  flat_map.computeESDF();

  my_nav::MPPIController flat_mppi(cfg);
  flat_mppi.setPath(path);
  my_nav::Pose2D pose{1.0, 3.0, 0.0};
  my_nav::VelocityCmd vel{};
  bool reached = false;
  for (int k = 0; k < 40; ++k) {
    my_nav::VelocityCmd next_vel{};
    EXPECT_TRUE(flat_mppi.computeVelocity(&flat_map, pose, vel, next_vel, reached));
    vel = next_vel;
    pose.x += vel.vx * cfg.model_dt;
  }
  EXPECT_TRUE(vel.vx > 0.45);

  // 2. 台阶区：限速到 <= stair_max_vx
  my_nav::GridMap stair_map;
  stair_map.init(200, 120, 0.05, 0.0, 0.0);
  for (int gy = 0; gy < stair_map.height(); ++gy) {
    for (int gx = 0; gx < stair_map.width(); ++gx) {
      const auto p = stair_map.gridToWorld(gx, gy);
      if (p.x >= 0.5 && p.x <= 8.5 && p.y >= 2.0 && p.y <= 4.0) {
        stair_map.setTerrainType(gx, gy, my_nav::TerrainType::STAIR);
        stair_map.setTraversabilityCost(gx, gy, 0.50f);
      }
    }
  }
  stair_map.computeESDF();

  my_nav::MPPIController stair_mppi(cfg);
  stair_mppi.setPath(path);
  pose = my_nav::Pose2D{1.0, 3.0, 0.0};
  vel = my_nav::VelocityCmd{};
  for (int k = 0; k < 40; ++k) {
    my_nav::VelocityCmd next_vel{};
    EXPECT_TRUE(stair_mppi.computeVelocity(&stair_map, pose, vel, next_vel, reached));
    vel = next_vel;
    EXPECT_TRUE(vel.vx <= cfg.stair_max_vx + 1e-6);
    pose.x += vel.vx * cfg.model_dt;
  }

  std::cout << "[PASS] testMPPISpeedLimitOnStairs\n";
  return true;
}

bool testGlobalPriorLocalOverrideAndDynamicReplan() {
  my_nav::NavConfig cfg;
  cfg.tracker_type = my_nav::TrackerType::MPPI;
  cfg.planner.robot_radius = 0.25f;
  cfg.mppi.robot_radius = 0.25;
  cfg.mppi.esdf_safe_distance = 0.35;
  cfg.enable_dynamic_replan = true;
  cfg.replan_check_horizon = 4.0;
  cfg.local_path_horizon = 2.0;
  cfg.local_path_step = 0.10;
  cfg.lookahead_goal_dist = 0.80;

  my_nav::NavEngine engine(cfg);

  // 1. 构建 10m x 6m @ 2cm 赛前全局高程图（平坦通道 + 末端台阶）
  my_nav::ElevationGrid global_elev;
  global_elev.resolution = 0.02;
  global_elev.width = 500;
  global_elev.height = 300;
  global_elev.origin_x = 0.0;
  global_elev.origin_y = 0.0;
  const std::size_t g_total =
      static_cast<std::size_t>(global_elev.width) * global_elev.height;
  global_elev.elevation.assign(g_total, 0.0f);
  global_elev.validity.assign(g_total, 2);

  for (int gy = 0; gy < global_elev.height; ++gy) {
    for (int gx = 0; gx < global_elev.width; ++gx) {
      const auto p = global_elev.gridToWorld(gx, gy);
      if (p.x >= 6.0 && p.x <= 8.5 && p.y >= 2.2 && p.y <= 3.8) {
        if (p.x < 7.5) {
          const int step =
              static_cast<int>(std::floor((p.x - 6.0) / 0.30)) + 1;
          global_elev.elevation[global_elev.toIndex(gx, gy)] =
              static_cast<float>(std::clamp(step, 1, 5)) * 0.16f;
        } else {
          global_elev.elevation[global_elev.toIndex(gx, gy)] = 0.80f;
        }
      }
    }
  }

  engine.loadGlobalElevationMap(global_elev, 0.05);
  EXPECT_TRUE(engine.map().hasStaticPrior());

  const my_nav::Pose2D start_pose{1.0, 3.0, 0.0};
  const my_nav::Point2D goal{8.0, 3.0};
  EXPECT_TRUE(engine.setGoal(start_pose, goal));
  EXPECT_TRUE(engine.state() == my_nav::NavState::RUNNING);

  // 2. 注入赛场 4m x 4m 局部实时高程图：路径正前方突然出现 45cm 高箱子障碍
  my_nav::ElevationGrid local_elev;
  local_elev.resolution = 0.02;
  local_elev.width = 200;   // 4.0m
  local_elev.height = 200;  // 4.0m
  local_elev.origin_x = 1.5;
  local_elev.origin_y = 1.0;
  const std::size_t l_total =
      static_cast<std::size_t>(local_elev.width) * local_elev.height;
  local_elev.elevation.assign(l_total, 0.0f);
  local_elev.validity.assign(l_total, 2);

  for (int gy = 0; gy < local_elev.height; ++gy) {
    for (int gx = 0; gx < local_elev.width; ++gx) {
      const auto p = local_elev.gridToWorld(gx, gy);
      if (p.x >= 3.4 && p.x <= 4.0 && p.y >= 2.6 && p.y <= 3.4) {
        local_elev.elevation[local_elev.toIndex(gx, gy)] = 0.45f;
      }
    }
  }

  const my_nav::Pose2D cur_pose{2.2, 3.0, 0.0};
  const bool replanned = engine.ingestLocalElevationMap(local_elev, cur_pose);
  EXPECT_TRUE(replanned);
  EXPECT_TRUE(engine.state() == my_nav::NavState::RUNNING);
  EXPECT_TRUE(engine.lastPlan().success);
  int bx = 0;
  int by = 0;
  EXPECT_TRUE(engine.map().worldToGrid(3.40, 3.0, bx, by));
  EXPECT_TRUE(engine.map().isOccupied(bx, by));  // (3.4, 3.0) 箱子边界必须已被局部图覆写为障碍

  const auto& replan_path = !engine.lastPlan().optimized_path.empty()
                                ? engine.lastPlan().optimized_path
                                : engine.lastPlan().simplified_path;
  bool bypassed_box = false;
  for (const auto& pt : replan_path) {
    EXPECT_TRUE(engine.map().getESDFWorld(pt.x, pt.y) >=
                cfg.planner.robot_radius - 1e-3f);
    if (pt.x >= 3.2 && pt.x <= 4.2 && std::abs(pt.y - 3.0) > 0.55) {
      bypassed_box = true;
    }
  }
  EXPECT_TRUE(bypassed_box);

  // 3. 验证步进与运控综合指令输出
  const my_nav::VelocityCmd cmd = engine.step(cur_pose, my_nav::VelocityCmd{});
  const my_nav::LocomotionCommand loco =
      engine.buildLocomotionCommand(cur_pose, cmd);
  EXPECT_TRUE(loco.valid);
  EXPECT_TRUE(loco.local_path_map.size() >= 5);
  EXPECT_TRUE(loco.local_path_base.size() == loco.local_path_map.size());
  EXPECT_NEAR(loco.local_path_base.front().x, 0.0, 1e-4);
  EXPECT_NEAR(loco.local_path_base.front().y, 0.0, 1e-4);
  EXPECT_TRUE(std::hypot(loco.lookahead_goal_base.x,
                         loco.lookahead_goal_base.y) > 0.25);

  std::cout << "[PASS] testGlobalPriorLocalOverrideAndDynamicReplan\n";
  return true;
}

}  // namespace

int main() {
  if (!testStairNotMisclassifiedWithNoiseAndHoles()) {
    return 1;
  }
  if (!testFlatDetourPreservedByLOSAndBSpline()) {
    return 1;
  }
  if (!testMPPISpeedLimitOnStairs()) {
    return 1;
  }
  if (!testGlobalPriorLocalOverrideAndDynamicReplan()) {
    return 1;
  }
  std::cout << "ALL ELEVATION NAV TESTS PASSED\n";
  return 0;
}
