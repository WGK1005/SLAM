#pragma once

#include "my_nav/stages/stage_types.hpp"

namespace my_nav {

/// 生成矩形足迹多边形（用于 MPPI SE(2) 旋转包围盒碰撞检测）
inline std::vector<Point2D> makeRectFootprint(double half_l, double half_w) {
  return {
      Point2D{half_l, half_w},
      Point2D{half_l, -half_w},
      Point2D{-half_l, -half_w},
      Point2D{-half_l, half_w},
  };
}

// 1. 平地转场 / 绕桩 / 任务赛（src/stages/flat_and_slalom_mode.cpp）
StageProfile makeFlatTransitProfile(const NavConfig& base = NavConfig{});
StageProfile makeSlalomProfile(const NavConfig& base = NavConfig{});
StageProfile makeTaskArenaProfile(const NavConfig& base = NavConfig{});

// 2. 台阶与斜坡（src/stages/stair_and_slope_mode.cpp）
StageProfile makeStairSlopeProfile(const NavConfig& base = NavConfig{});

// 3. 高代价复杂可踏区：轮胎阵 / 砖木坑 / 梅花桩（src/stages/rough_terrain_mode.cpp）
StageProfile makeTiresProfile(const NavConfig& base = NavConfig{});
StageProfile makeBrickBarkPitProfile(const NavConfig& base = NavConfig{});
StageProfile makeSteppingStonesProfile(const NavConfig& base = NavConfig{});

// 4. 窄桥通道：单木桥（src/stages/narrow_beam_mode.cpp）
StageProfile makeSingleBridgeProfile(const NavConfig& base = NavConfig{});

// 5. 特殊动作关卡：限高框架 / 高墙 / 沟壑跳跃（src/stages/special_action_mode.cpp）
StageProfile makeLowFrameProfile(const NavConfig& base = NavConfig{});
StageProfile makeHighWallProfile(const NavConfig& base = NavConfig{});
StageProfile makeGapJumpProfile(const NavConfig& base = NavConfig{});

/// 统一按枚举生成对应关卡配置（src/stages/stage_manager.cpp）
StageProfile makeStageProfile(StageMode mode, const NavConfig& base = NavConfig{});

}  // namespace my_nav
