#include <cmath>
#include <iostream>

#include "my_nav/nav_engine.hpp"
#include "my_nav/stages/stage_profiles.hpp"

namespace {

int g_failed = 0;

#define EXPECT_TRUE(cond)                                                     \
  do {                                                                        \
    if (!(cond)) {                                                            \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " -> " << #cond \
                << "\n";                                                      \
      ++g_failed;                                                             \
    }                                                                         \
  } while (0)

// 测试 1：起点蹭进墙体膨胀区 -> Level 2 Signed ESDF 梯度挪出 -> 自动重规划恢复 RUNNING
void testEsdfGradientEscape() {
  my_nav::NavConfig cfg;
  cfg.tracker_type = my_nav::TrackerType::MPPI;
  cfg.mppi.omni_mode = true;
  cfg.planner.robot_radius = 0.25f;
  cfg.recovery.enabled = true;
  cfg.recovery.wait_rescan_s = 0.10;

  my_nav::NavEngine engine(cfg);
  engine.map().init(100, 100, 0.05, 0.0, 0.0);
  // 在 x ∈ [0.8, 1.0] 放一堵墙，让机器人站在膨胀区内 (x = 1.12, 离墙仅 0.12m < 0.25m)
  engine.map().setRectOccupied(0.80, 0.50, 1.00, 4.50, true);
  engine.map().computeESDF();
  engine.map().saveStaticPrior();

  my_nav::Pose2D pose{1.12, 2.50, 0.0};
  const my_nav::Point2D goal{3.50, 2.50};

  EXPECT_TRUE(!engine.setGoal(pose, goal));
  EXPECT_TRUE(engine.state() == my_nav::NavState::RECOVERING);

  bool saw_esdf_push = false;
  for (int i = 0; i < 80; ++i) {
    const auto cmd = engine.step(pose);
    if (engine.state() == my_nav::NavState::RECOVERING &&
        engine.recoveryLevel() == my_nav::RecoveryLevel::ESDF_ESCAPE) {
      EXPECT_TRUE(cmd.vx >= -1.0e-6);  // 墙在左侧，正梯度绝不朝 -X 推向墙内
      if (cmd.vx > 0.05) {
        saw_esdf_push = true;
      }
    }
    pose.x += cmd.vx * cfg.mppi.model_dt;
    pose.y += cmd.vy * cfg.mppi.model_dt;
    if (engine.state() == my_nav::NavState::RUNNING) {
      break;
    }
  }

  EXPECT_TRUE(saw_esdf_push);
  EXPECT_TRUE(engine.state() == my_nav::NavState::RUNNING);
  EXPECT_TRUE(pose.x > 1.25);
  std::cout << "[PASS] testEsdfGradientEscape (escaped_x=" << pose.x << ")\n";
}

// 测试 2：物理卡腿（原地踏步超 2s）+ 单木桥白名单（禁用 ESDF 推离与转圈，只许沿面包屑直退）
void testPhysicalStuckAndSingleBridgeBacktrack() {
  auto profile = my_nav::makeStageProfile(my_nav::StageMode::SINGLE_BRIDGE);
  profile.nav_config.mppi.omni_mode = true;
  profile.nav_config.recovery.stuck_timeout_s = 0.40;
  profile.nav_config.recovery.backtrack_dist = 0.25;

  EXPECT_TRUE(!profile.nav_config.recovery.allow_esdf_escape);
  EXPECT_TRUE(!profile.nav_config.recovery.allow_spin);
  EXPECT_TRUE(profile.nav_config.recovery.allow_backtrack);

  my_nav::NavEngine engine(profile.nav_config);
  engine.map().init(120, 40, 0.05, 0.0, 0.0);
  // 留出 400mm 桥面通道 y ∈ [0.80, 1.20]
  engine.map().setRectOccupied(0.0, 0.0, 6.0, 0.799, true);
  engine.map().setRectOccupied(0.0, 1.201, 6.0, 2.0, true);
  engine.map().computeESDF();
  engine.map().saveStaticPrior();

  my_nav::Pose2D pose{0.60, 1.00, 0.0};
  const my_nav::Point2D goal{4.50, 1.00};
  EXPECT_TRUE(engine.setGoal(pose, goal));

  // 先正常沿桥面中轴走 0.6m 留下安全面包屑（单木桥限速低，给足步数）
  for (int i = 0; i < 100 && pose.x < 1.20; ++i) {
    const auto cmd = engine.step(pose);
    pose.x += cmd.vx * profile.nav_config.mppi.model_dt;
    pose.y += cmd.vy * profile.nav_config.mppi.model_dt;
  }
  EXPECT_TRUE(pose.x >= 1.15);

  // 模拟物理卡腿：持续下发速度但机器人原地不动
  const double stuck_x = pose.x;
  bool entered_backtrack = false;
  for (int i = 0; i < 20; ++i) {
    const auto cmd = engine.step(pose);
    if (engine.state() == my_nav::NavState::RECOVERING) {
      EXPECT_TRUE(engine.recoveryLevel() == my_nav::RecoveryLevel::BACKTRACK);
      EXPECT_TRUE(engine.recoveryNeedsHighStepGait());
      EXPECT_TRUE(cmd.vx < -0.05);          // 沿桥面中轴原路倒退
      EXPECT_TRUE(std::abs(cmd.wz) < 0.05); // 严禁在单木桥原地转圈
      entered_backtrack = true;
      break;
    }
  }
  EXPECT_TRUE(entered_backtrack);

  // 允许机器狗沿面包屑退回并自动恢复 RUNNING
  for (int i = 0; i < 50; ++i) {
    const auto cmd = engine.step(pose);
    pose.x += cmd.vx * profile.nav_config.mppi.model_dt;
    pose.y += cmd.vy * profile.nav_config.mppi.model_dt;
    if (engine.state() == my_nav::NavState::RUNNING) {
      break;
    }
  }
  EXPECT_TRUE(engine.state() == my_nav::NavState::RUNNING);
  EXPECT_TRUE(pose.x < stuck_x - 0.15);
  std::cout << "[PASS] testPhysicalStuckAndSingleBridgeBacktrack (stuck_x="
            << stuck_x << " -> back_x=" << pose.x << ")\n";
}

// 测试 3：高墙/沟壑跳跃模式关闭停滞检测，防止起跳前停顿误触发自救
void testHighWallDisablesStuckDetector() {
  const auto hw = my_nav::makeStageProfile(my_nav::StageMode::HIGH_WALL);
  const auto gj = my_nav::makeStageProfile(my_nav::StageMode::GAP_JUMP);
  EXPECT_TRUE(!hw.nav_config.recovery.enable_stuck_detector);
  EXPECT_TRUE(!gj.nav_config.recovery.enable_stuck_detector);
  std::cout << "[PASS] testHighWallDisablesStuckDetector\n";
}

}  // namespace

int main() {
  testEsdfGradientEscape();
  testPhysicalStuckAndSingleBridgeBacktrack();
  testHighWallDisablesStuckDetector();
  if (g_failed != 0) {
    std::cerr << "test_recovery FAILED count=" << g_failed << "\n";
    return 1;
  }
  std::cout << "ALL test_recovery PASSED!\n";
  return 0;
}
