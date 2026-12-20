#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

#include "my_nav/stages/stage_manager.hpp"

namespace {

#define EXPECT_TRUE(cond)                                                     \
  do {                                                                        \
    if (!(cond)) {                                                            \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " -> " #cond   \
                << "\n";                                                      \
      return false;                                                           \
    }                                                                         \
  } while (0)

bool testAllStageProfilesValid() {
  const std::vector<my_nav::StageMode> all_modes = {
      my_nav::StageMode::FLAT_TRANSIT,    my_nav::StageMode::SLALOM,
      my_nav::StageMode::TASK_ARENA,      my_nav::StageMode::STAIR_SLOPE,
      my_nav::StageMode::TIRES,           my_nav::StageMode::BRICK_BARK_PIT,
      my_nav::StageMode::STEPPING_STONES, my_nav::StageMode::SINGLE_BRIDGE,
      my_nav::StageMode::LOW_FRAME,       my_nav::StageMode::HIGH_WALL,
      my_nav::StageMode::GAP_JUMP,
  };

  for (my_nav::StageMode m : all_modes) {
    const my_nav::StageProfile prof = my_nav::makeStageProfile(m);
    EXPECT_TRUE(prof.mode == m);
    EXPECT_TRUE(!prof.name.empty());
    EXPECT_TRUE(prof.nav_config.planner.robot_radius > 0.05f);
    EXPECT_TRUE(prof.preferred_speed > 0.0);

    const bool expected_skill =
        (m == my_nav::StageMode::HIGH_WALL || m == my_nav::StageMode::GAP_JUMP);
    EXPECT_TRUE(prof.requires_special_skill == expected_skill);

    const bool expected_short_edge =
        (m == my_nav::StageMode::TIRES ||
         m == my_nav::StageMode::BRICK_BARK_PIT ||
         m == my_nav::StageMode::STEPPING_STONES ||
         m == my_nav::StageMode::SINGLE_BRIDGE);
    EXPECT_TRUE(prof.enforce_short_edge_entry == expected_short_edge);
  }

  std::cout << "[PASS] testAllStageProfilesValid (11 modes)\n";
  return true;
}

bool testTireArrayBlockedInFlatPassableInTiresMode() {
  // 2x4 165/70R13 轮胎阵：外径 0.55m，内径 0.33m，胎厚 0.165m，矩阵 2.20m x 1.10m
  my_nav::ElevationGrid elev;
  elev.resolution = 0.02;
  elev.width = 300;   // 6.0m
  elev.height = 200;  // 4.0m
  elev.origin_x = 0.0;
  elev.origin_y = 0.0;
  const std::size_t total = static_cast<std::size_t>(elev.width) * elev.height;
  elev.elevation.assign(total, 0.0f);
  elev.validity.assign(total, 2);

  const double outer_r = 0.275;
  const double inner_r = 0.165;
  const double mid_r = 0.5 * (outer_r + inner_r);
  const double half_band = 0.5 * (outer_r - inner_r);

  for (int gy = 0; gy < elev.height; ++gy) {
    for (int gx = 0; gx < elev.width; ++gx) {
      const auto p = elev.gridToWorld(gx, gy);
      for (int ix = 0; ix < 4; ++ix) {
        const double cx = 2.175 + ix * 0.55;
        for (int iy = 0; iy < 2; ++iy) {
          const double cy = 1.725 + iy * 0.55;
          const double r = std::hypot(p.x - cx, p.y - cy);
          if (r >= inner_r && r <= outer_r) {
            const double norm = std::clamp(std::abs(r - mid_r) / half_band, 0.0, 1.0);
            const float h = static_cast<float>(0.165 * std::sqrt(1.0 - 0.65 * norm * norm));
            const int idx = elev.toIndex(gx, gy);
            elev.elevation[idx] = std::max(elev.elevation[idx], h);
          }
        }
      }
    }
  }

  const my_nav::StageZone tire_zone{"Tires", my_nav::StageMode::TIRES,
                                    1.90,    1.45,
                                    4.10,    2.55,
                                    true,    true};
  const my_nav::Point2D start{1.2, 2.0};
  const my_nav::Point2D goal{4.8, 2.0};

  auto addCorridorChannelWalls = [&](my_nav::GridMap& m) {
    my_nav::StageManager::applyZoneSideWalls(tire_zone, m, 0.08, false);
    m.setRectOccupied(1.90, 0.0, 4.10, 1.449, true);
    m.setRectOccupied(1.90, 2.551, 4.10, 4.0, true);
    m.computeESDF();
  };

  // 1. 平地转场模式下，圆弧轮胎+空洞被判成致命墙，长边封堵后无法穿过
  {
    my_nav::NavEngine flat_engine(
        my_nav::makeStageProfile(my_nav::StageMode::FLAT_TRANSIT).nav_config);
    flat_engine.loadGlobalElevationMap(elev, 0.05);
    addCorridorChannelWalls(flat_engine.map());
    EXPECT_TRUE(!flat_engine.setGoal(my_nav::Pose2D{start.x, start.y, 0.0}, goal));
  }

  // 2. TIRES 模式下，低矮不规则凸起进 ROUGH 通道，可沿短边穿过轮胎阵且限速 <= 0.22 m/s
  {
    my_nav::NavEngine tire_engine(
        my_nav::makeStageProfile(my_nav::StageMode::TIRES).nav_config);
    tire_engine.loadGlobalElevationMap(elev, 0.05);
    addCorridorChannelWalls(tire_engine.map());
    EXPECT_TRUE(tire_engine.setGoal(my_nav::Pose2D{start.x, start.y, 0.0}, goal));
    EXPECT_TRUE(tire_engine.state() == my_nav::NavState::RUNNING);

    const auto& path = !tire_engine.lastPlan().optimized_path.empty()
                           ? tire_engine.lastPlan().optimized_path
                           : tire_engine.lastPlan().simplified_path;
    for (const auto& pt : path) {
      if (pt.x >= 1.95 && pt.x <= 4.05) {
        EXPECT_TRUE(pt.y > 1.45 && pt.y < 2.55);
      }
    }

    // 在轮胎阵内部步进 MPPI，验证限速 <= stair_max_vx (0.22)
    my_nav::Pose2D in_tires{2.5, 2.0, 0.0};
    my_nav::VelocityCmd cur_vel{};
    for (int k = 0; k < 15; ++k) {
      cur_vel = tire_engine.step(in_tires, cur_vel);
      EXPECT_TRUE(cur_vel.vx <= 0.22 + 1e-6);
      in_tires.x += cur_vel.vx * tire_engine.config().mppi.model_dt;
    }
  }

  std::cout << "[PASS] testTireArrayBlockedInFlatPassableInTiresMode\n";
  return true;
}

bool testSingleBridge400mmPassable() {
  // 单木桥：长 3.0m，宽 0.40m (y in [1.80, 2.20])，高 0.10m
  my_nav::ElevationGrid elev;
  elev.resolution = 0.02;
  elev.width = 300;   // 6.0m
  elev.height = 200;  // 4.0m
  elev.origin_x = 0.0;
  elev.origin_y = 0.0;
  const std::size_t total = static_cast<std::size_t>(elev.width) * elev.height;
  elev.elevation.assign(total, 0.0f);
  elev.validity.assign(total, 2);

  for (int gy = 0; gy < elev.height; ++gy) {
    for (int gx = 0; gx < elev.width; ++gx) {
      const auto p = elev.gridToWorld(gx, gy);
      if (p.x >= 1.50 && p.x <= 4.50 && p.y >= 1.80 && p.y <= 2.20) {
        elev.elevation[elev.toIndex(gx, gy)] = 0.10f;
      }
    }
  }

  const my_nav::StageZone bridge_zone{"Bridge",
                                      my_nav::StageMode::SINGLE_BRIDGE,
                                      1.50,
                                      1.80,
                                      4.50,
                                      2.20,
                                      true,
                                      true};
  const my_nav::Pose2D start{0.8, 2.0, 0.0};
  const my_nav::Point2D goal{5.2, 2.0};

  auto addBridgeChasmWalls = [&](my_nav::GridMap& m) {
    my_nav::StageManager::applyZoneSideWalls(bridge_zone, m, 0.10, false);
    m.setRectOccupied(1.50, 0.0, 4.50, 1.799, true);
    m.setRectOccupied(1.50, 2.201, 4.50, 4.0, true);
    m.computeESDF();
  };

  // 1. 普通模式 robot_radius=0.25m 无法通过 400mm 桥面
  {
    my_nav::NavEngine flat_engine(
        my_nav::makeStageProfile(my_nav::StageMode::FLAT_TRANSIT).nav_config);
    flat_engine.loadGlobalElevationMap(elev, 0.05);
    addBridgeChasmWalls(flat_engine.map());
    EXPECT_TRUE(!flat_engine.setGoal(start, goal));
  }

  // 2. SINGLE_BRIDGE 模式收缩半径到 0.10m，稳稳贴桥中轴通过
  {
    my_nav::NavEngine bridge_engine(
        my_nav::makeStageProfile(my_nav::StageMode::SINGLE_BRIDGE).nav_config);
    bridge_engine.loadGlobalElevationMap(elev, 0.05);
    addBridgeChasmWalls(bridge_engine.map());
    EXPECT_TRUE(bridge_engine.setGoal(start, goal));
    EXPECT_TRUE(bridge_engine.state() == my_nav::NavState::RUNNING);

    const auto& path = !bridge_engine.lastPlan().optimized_path.empty()
                           ? bridge_engine.lastPlan().optimized_path
                           : bridge_engine.lastPlan().simplified_path;
    for (const auto& pt : path) {
      if (pt.x >= 1.60 && pt.x <= 4.40) {
        EXPECT_TRUE(pt.y >= 1.85 && pt.y <= 2.15);
      }
    }
  }

  std::cout << "[PASS] testSingleBridge400mmPassable\n";
  return true;
}

bool testSlalomPolesStrictlyLethal() {
  // 绕桩：φ100mm × h100mm 竖桩，间距 900mm
  my_nav::ElevationGrid elev;
  elev.resolution = 0.02;
  elev.width = 300;   // 6.0m
  elev.height = 200;  // 4.0m
  elev.origin_x = 0.0;
  elev.origin_y = 0.0;
  const std::size_t total = static_cast<std::size_t>(elev.width) * elev.height;
  elev.elevation.assign(total, 0.0f);
  elev.validity.assign(total, 2);

  const std::vector<double> pole_xs = {2.0, 2.9, 3.8};
  for (int gy = 0; gy < elev.height; ++gy) {
    for (int gx = 0; gx < elev.width; ++gx) {
      const auto p = elev.gridToWorld(gx, gy);
      for (double px : pole_xs) {
        if (std::hypot(p.x - px, p.y - 2.0) <= 0.05) {
          elev.elevation[elev.toIndex(gx, gy)] = 0.10f;
        }
      }
    }
  }

  const auto prof = my_nav::makeStageProfile(my_nav::StageMode::SLALOM);
  my_nav::NavEngine engine(prof.nav_config);
  engine.loadGlobalElevationMap(elev, 0.05);

  for (double px : pole_xs) {
    int gx = 0, gy = 0;
    EXPECT_TRUE(engine.map().worldToGrid(px, 2.0, gx, gy));
    EXPECT_TRUE(engine.map().isOccupied(gx, gy));
  }

  EXPECT_TRUE(engine.setGoal(my_nav::Pose2D{1.2, 2.0, 0.0},
                             my_nav::Point2D{4.6, 2.0}));
  for (const auto& pt : engine.lastPlan().raw_path) {
    EXPECT_TRUE(engine.map().getESDFWorld(pt.x, pt.y) >=
                prof.nav_config.planner.robot_radius - 1e-4f);
  }

  std::cout << "[PASS] testSlalomPolesStrictlyLethal\n";
  return true;
}

bool testStageManagerAutoSwitching() {
  my_nav::NavConfig base;
  my_nav::StageManager mgr(base, my_nav::StageMode::FLAT_TRANSIT);
  mgr.addZone(my_nav::StageZone{"Tires", my_nav::StageMode::TIRES, 1.0, 1.0, 3.2,
                                2.1, true, true});
  mgr.addZone(my_nav::StageZone{"Bridge", my_nav::StageMode::SINGLE_BRIDGE, 4.0,
                                1.8, 7.0, 2.2, true, true});
  mgr.addZone(my_nav::StageZone{"LowFrame", my_nav::StageMode::LOW_FRAME, 7.5,
                                1.6, 8.3, 2.4, true, false});
  mgr.addZone(my_nav::StageZone{"HighWall", my_nav::StageMode::HIGH_WALL, 9.0,
                                1.6, 9.8, 2.4, true, false});

  my_nav::NavEngine engine(base);
  bool changed = false;

  // 平地起步
  const auto& p0 =
      mgr.updateForPose(my_nav::Pose2D{0.2, 0.5, 0.0}, engine, &changed);
  EXPECT_TRUE(changed);
  EXPECT_TRUE(p0.mode == my_nav::StageMode::FLAT_TRANSIT);
  EXPECT_TRUE(p0.gait_hint == my_nav::LocomotionGaitHint::NORMAL);

  // 同区不重复触发切换
  mgr.updateForPose(my_nav::Pose2D{0.4, 0.5, 0.0}, engine, &changed);
  EXPECT_TRUE(!changed);

  // 进入轮胎阵
  const auto& p1 =
      mgr.updateForPose(my_nav::Pose2D{2.0, 1.6, 0.0}, engine, &changed);
  EXPECT_TRUE(changed);
  EXPECT_TRUE(p1.mode == my_nav::StageMode::TIRES);
  EXPECT_TRUE(p1.gait_hint == my_nav::LocomotionGaitHint::ROUGH);
  EXPECT_TRUE(engine.config().elevation_costmap.allow_rough_traversable);

  // 进入单木桥
  const auto& p2 =
      mgr.updateForPose(my_nav::Pose2D{5.5, 2.0, 0.0}, engine, &changed);
  EXPECT_TRUE(changed);
  EXPECT_TRUE(p2.mode == my_nav::StageMode::SINGLE_BRIDGE);
  EXPECT_TRUE(p2.gait_hint == my_nav::LocomotionGaitHint::NARROW_BEAM);
  EXPECT_TRUE(std::abs(engine.config().planner.robot_radius - 0.10f) < 1e-5f);

  // 进入限高框架
  const auto& p3 =
      mgr.updateForPose(my_nav::Pose2D{7.9, 2.0, 0.0}, engine, &changed);
  EXPECT_TRUE(changed);
  EXPECT_TRUE(p3.gait_hint == my_nav::LocomotionGaitHint::CROUCH);
  EXPECT_TRUE(!p3.requires_special_skill);

  // 进入高墙触发区
  const auto& p4 =
      mgr.updateForPose(my_nav::Pose2D{9.4, 2.0, 0.0}, engine, &changed);
  EXPECT_TRUE(changed);
  EXPECT_TRUE(p4.gait_hint == my_nav::LocomotionGaitHint::CLIMB_WALL);
  EXPECT_TRUE(p4.requires_special_skill);

  std::cout << "[PASS] testStageManagerAutoSwitching\n";
  return true;
}

}  // namespace

int main() {
  if (!testAllStageProfilesValid()) {
    return 1;
  }
  if (!testTireArrayBlockedInFlatPassableInTiresMode()) {
    return 1;
  }
  if (!testSingleBridge400mmPassable()) {
    return 1;
  }
  if (!testSlalomPolesStrictlyLethal()) {
    return 1;
  }
  if (!testStageManagerAutoSwitching()) {
    return 1;
  }
  std::cout << "ALL STAGE MODE TESTS PASSED\n";
  return 0;
}
