#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

namespace my_nav {

/// 局部地形类别（高程分析产出）
enum class TerrainType : uint8_t {
  UNKNOWN = 0,  ///< 观测不足 / 未知区域
  FLAT = 1,     ///< 平地
  SLOPE = 2,    ///< 缓坡
  STAIR = 3,    ///< 可跨越规整台阶
  LETHAL = 4,   ///< 致命障碍（墙、高落差悬崖、过陡/乱石）
  ROUGH = 5     ///< 高代价复杂可踏区（如轮胎阵、砖木坑、梅花桩）
};

/// 局部规划路径点（带地面高程、切向航向与地形类别）
struct LocalPathPoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  TerrainType terrain = TerrainType::FLAT;
};

/// 2D 连续位姿（世界坐标系，单位：米、弧度）
struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

/// 2D 连续点（世界坐标系，单位：米）
struct Point2D {
  double x = 0.0;
  double y = 0.0;
};

/// 3D 连续点（世界/机体系，单位：米）
struct Point3D {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

/// 3D 连续位姿（世界坐标系，单位：米、弧度）
struct Pose3D {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

/// 栅格离散索引
struct GridIndex {
  int x = 0;
  int y = 0;

  bool operator==(const GridIndex& other) const noexcept {
    return x == other.x && y == other.y;
  }
};

/// 底层速度指令（机器人本体坐标系：vx 前向，vy 左向，wz 逆时针角速度）
struct VelocityCmd {
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

/// 最小决策状态机状态
enum class NavState {
  IDLE = 0,        ///< 空闲待命（未下发目标或已取消）
  RUNNING = 1,     ///< 正在跟踪路径前往目标
  REACHED = 2,     ///< 已到达目标容差范围内
  FAILED = 3,      ///< 规划失败或自救耗尽不可达
  RECOVERING = 4   ///< 卡死自动脱困自救中（清图/ESDF推离/面包屑回溯）
};

/// 将状态枚举转为可读字符串（用于日志和调试）
inline const char* navStateToString(NavState state) {
  switch (state) {
    case NavState::IDLE:
      return "IDLE";
    case NavState::RUNNING:
      return "RUNNING";
    case NavState::REACHED:
      return "REACHED";
    case NavState::FAILED:
      return "FAILED";
    case NavState::RECOVERING:
      return "RECOVERING";
  }
  return "UNKNOWN";
}

/// 输出给下游运控模块的综合导航指令（速度 + 局部路径 + 前瞻点）
struct LocomotionCommand {
  VelocityCmd cmd_vel{};
  std::vector<LocalPathPoint> local_path_map;   ///< map 系局部参考路径
  std::vector<LocalPathPoint> local_path_base;  ///< base_link 系局部参考路径
  Pose2D lookahead_goal_base{};                 ///< base_link 系前瞻点
  TerrainType current_terrain = TerrainType::FLAT;
  NavState state = NavState::IDLE;
  bool valid = false;
};

/// 单次全局路径规划的输出结果
struct PlanResult {
  bool success = false;
  std::vector<Point2D> raw_path;         ///< 原始栅格搜索路径（世界坐标）
  std::vector<Point2D> simplified_path;  ///< 视线（LOS）抽稀后的拐点路径
  std::vector<Point2D> optimized_path;   ///< B样条+L-BFGS 平滑优化后的轨迹
  double plan_time_ms = 0.0;             ///< 前端规划耗时（毫秒）
  double optimize_time_ms = 0.0;         ///< 后端优化耗时（毫秒）
};

/// 将角度归一化到 [-pi, pi]
inline double normalizeAngle(double angle) {
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

}  // namespace my_nav
