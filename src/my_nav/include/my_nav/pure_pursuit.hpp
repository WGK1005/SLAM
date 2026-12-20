#pragma once

#include <vector>

#include "my_nav/types.hpp"

namespace my_nav {

/// Pure Pursuit 路径跟踪控制器参数
struct PurePursuitConfig {
  double lookahead_dist = 0.60;         ///< 前瞻距离 L（米），越大越平滑但内切越明显
  double max_vx = 1.00;                 ///< 最大前向线速度（m/s）
  double max_vy = 0.60;                 ///< 全向模式下最大侧向线速度（m/s）
  double max_wz = 1.50;                 ///< 最大旋转角速度（rad/s）
  double goal_tolerance = 0.15;         ///< 到点判定距离阈值（米）
  double k_yaw = 2.00;                  ///< 朝向比例增益（全向模式 / 原地转向）
  double rotate_in_place_angle = 1.00;  ///< 差速模式下超过该航向误差时先原地转向（rad）
  bool omni_mode = false;               ///< false = 差速底盘，true = 全向底盘
};

/**
 * @brief 纯跟踪（Pure Pursuit）路径跟踪控制器
 *
 * 支持差速（vx, wz）和全向（vx, vy, wz）两种底盘输出模式。
 */
class PurePursuit {
 public:
  explicit PurePursuit(const PurePursuitConfig& cfg = PurePursuitConfig{})
      : cfg_(cfg) {}

  void setConfig(const PurePursuitConfig& cfg) { cfg_ = cfg; }
  const PurePursuitConfig& config() const { return cfg_; }

  /// 设置新的参考路径并重置搜索游标
  void setPath(const std::vector<Point2D>& path);

  /// 清空当前路径
  void clearPath();

  /// 根据当前位姿计算速度指令；若到达终点则输出零速并置 reached = true
  bool computeVelocity(const Pose2D& pose, VelocityCmd& cmd, bool& reached);

 private:
  /// 将折线路径按固定步长密化，保证总能找到连续的前瞻点
  void densifyPath(const std::vector<Point2D>& raw_path, double step_m);

  PurePursuitConfig cfg_;
  std::vector<Point2D> path_;
  std::size_t closest_idx_ = 0;
};

}  // namespace my_nav
