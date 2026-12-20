#pragma once

#include <cstdint>
#include <string>

#include "my_nav/nav_engine.hpp"

namespace my_nav {

/// ROBOCON 2027 足式机器人挑战赛：按关卡拆分的导航模式
enum class StageMode : uint8_t {
  FLAT_TRANSIT = 0,     ///< 平地转场（常规高速）
  SLALOM = 1,           ///< 绕桩（φ100×h100 竖桩严格避障）
  TASK_ARENA = 2,       ///< 任务赛（平地物资搬运 + 挡车杆通道）
  STAIR_SLOPE = 3,      ///< 沟壑组合：12cm×32cm 台阶与 20° 斜坡
  TIRES = 4,            ///< 轮胎阵（2×4 外胎，允许高代价低速通过，强制短边进出）
  BRICK_BARK_PIT = 5,   ///< 砖木坑（15cm 护栏 + 碎砖树皮，允许高代价低速通过，强制短边进出）
  STEPPING_STONES = 6,  ///< 梅花桩（200×200×100 方块交错，允许低速通过）
  SINGLE_BRIDGE = 7,    ///< 单木桥（400mm 窄桥，缩紧膨胀半径贴中轴通过）
  LOW_FRAME = 8,        ///< 限高框架（290mm 净高，切换蹲姿低速穿过）
  HIGH_WALL = 9,        ///< 高墙（300mm，先正对对齐再切攀爬/跳跃技能）
  GAP_JUMP = 10         ///< 沟壑断崖（360mm 沟，正对边缘对齐后切跳跃技能）
};

/// 给下游运控的步态/技能切换提示
enum class LocomotionGaitHint : uint8_t {
  NORMAL = 0,
  STAIR = 1,
  ROUGH = 2,
  NARROW_BEAM = 3,
  CROUCH = 4,
  CLIMB_WALL = 5,
  JUMP_GAP = 6
};

inline const char* stageModeToString(StageMode mode) {
  switch (mode) {
    case StageMode::FLAT_TRANSIT:
      return "FLAT_TRANSIT";
    case StageMode::SLALOM:
      return "SLALOM";
    case StageMode::TASK_ARENA:
      return "TASK_ARENA";
    case StageMode::STAIR_SLOPE:
      return "STAIR_SLOPE";
    case StageMode::TIRES:
      return "TIRES";
    case StageMode::BRICK_BARK_PIT:
      return "BRICK_BARK_PIT";
    case StageMode::STEPPING_STONES:
      return "STEPPING_STONES";
    case StageMode::SINGLE_BRIDGE:
      return "SINGLE_BRIDGE";
    case StageMode::LOW_FRAME:
      return "LOW_FRAME";
    case StageMode::HIGH_WALL:
      return "HIGH_WALL";
    case StageMode::GAP_JUMP:
      return "GAP_JUMP";
  }
  return "UNKNOWN";
}

inline const char* gaitHintToString(LocomotionGaitHint hint) {
  switch (hint) {
    case LocomotionGaitHint::NORMAL:
      return "NORMAL";
    case LocomotionGaitHint::STAIR:
      return "STAIR";
    case LocomotionGaitHint::ROUGH:
      return "ROUGH";
    case LocomotionGaitHint::NARROW_BEAM:
      return "NARROW_BEAM";
    case LocomotionGaitHint::CROUCH:
      return "CROUCH";
    case LocomotionGaitHint::CLIMB_WALL:
      return "CLIMB_WALL";
    case LocomotionGaitHint::JUMP_GAP:
      return "JUMP_GAP";
  }
  return "UNKNOWN";
}

/// 单个关卡模式的完整规划/控制配置
struct StageProfile {
  StageMode mode = StageMode::FLAT_TRANSIT;
  std::string name;
  NavConfig nav_config;
  LocomotionGaitHint gait_hint = LocomotionGaitHint::NORMAL;
  bool requires_special_skill = false;    ///< true 表示需运控执行攀爬/跳跃技能（高墙、沟壑）
  bool enforce_short_edge_entry = false;  ///< true 表示规则要求从短边进出（需加长边虚拟挡墙）
  double preferred_speed = 0.80;
};

/// 场地坐标区域绑定（赛前按公布布局注册后实现自动切换）
struct StageZone {
  std::string name;
  StageMode mode = StageMode::FLAT_TRANSIT;
  double x_min = 0.0;
  double y_min = 0.0;
  double x_max = 0.0;
  double y_max = 0.0;
  bool long_axis_is_x = true;             ///< true=长边沿X向（Y上下侧加虚拟墙），false=长边沿Y向
  bool enforce_short_edge_walls = false;  ///< 是否在先验/代价地图两侧自动封堵长边

  bool contains(double x, double y) const {
    return x >= x_min && x <= x_max && y >= y_min && y <= y_max;
  }
};

}  // namespace my_nav
