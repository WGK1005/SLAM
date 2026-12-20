#pragma once

#include "my_nav/grid_map.hpp"
#include "my_nav/types.hpp"

namespace my_nav {

/// 势场引导 A* 规划器配置参数
struct AStarConfig {
  float robot_radius = 0.25f;  ///< 机器人外接安全半径（米），低于此值判定为碰撞
  float pf_weight = 0.65f;     ///< 人工势场排斥权重，引导路径尽量走通道中央
  float pf_offset = 0.08f;     ///< 势场分母平滑偏置（米），防止靠近障碍时数值爆炸
  float pf_cutoff = 1.50f;     ///< 超过该距离后不再施加势场惩罚（米）
  float trav_weight = 1.00f;   ///< 2.5D 可通行性附加代价权重（里程碑 2 使用）
  float los_margin = 0.05f;    ///< 视线化简时的额外安全余量（米）
  float los_max_trav_increase = 0.15f;  ///< 视线抽稀时允许穿过的最大附加可通行代价增量
};

/**
 * @brief 自研势场引导 A* 前端路径规划器（8 邻域 + 视线抽稀）
 */
class AStarPlanner {
 public:
  explicit AStarPlanner(const AStarConfig& cfg = AStarConfig{}) : cfg_(cfg) {}

  void setConfig(const AStarConfig& cfg) { cfg_ = cfg; }
  const AStarConfig& config() const { return cfg_; }

  /// 规划从世界坐标 start 到 goal 的无碰撞路径
  PlanResult plan(const GridMap& map, const Point2D& start,
                  const Point2D& goal) const;

 private:
  /// 使用 Bresenham 栅格直线检测，抽稀冗余共线/可视拐点
  std::vector<Point2D> simplifyPathLOS(const GridMap& map,
                                       const std::vector<GridIndex>& raw_cells,
                                       float required_clearance) const;

  /// 检查两栅格之间的线段上每个格子是否都满足安全净空与可通行代价上限
  bool hasLineOfSight(const GridMap& map, const GridIndex& a,
                      const GridIndex& b, float required_clearance,
                      float max_allowed_trav) const;

  AStarConfig cfg_;
};

}  // namespace my_nav
