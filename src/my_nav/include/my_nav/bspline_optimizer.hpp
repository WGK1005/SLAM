#pragma once

#include <string>
#include <vector>

#include "my_nav/grid_map.hpp"
#include "my_nav/types.hpp"

namespace my_nav {

/// 均匀三次 B 样条 + L-BFGS 路径优化参数
struct BSplineOptimizerConfig {
  bool enabled = true;

  double input_path_step = 0.20;      ///< 输入离散路径重采样间隔（米）
  double output_path_step = 0.05;     ///< 输出平滑轨迹弧长采样步长（米）
  double output_param_step = 0.10;    ///< 样条参数采样步长

  double obstacle_dist = 0.45;        ///< 产生 ESDF 排斥代价的安全距离（米）
  double lambda_smooth = 1.0;         ///< 二阶差分平滑权重
  double lambda_distance = 5.0;       ///< ESDF 避障推离权重
  double lambda_reference = 0.08;     ///< 参考路径偏差约束权重
  double reference_tolerance = 0.20;  ///< 允许无惩罚偏离参考轨迹的容差（米）
  double lambda_curvature = 0.002;    ///< 最大曲率惩罚权重
  double max_curvature = 1.2;         ///< 允许的无惩罚最大曲率（1/m）
  double lambda_traversability = 0.30;  ///< 地形可通行软代价梯度权重
  double tangent_epsilon = 1.0e-4;    ///< 曲率退化正则项

  int fixed_boundary_points = 3;      ///< 首尾固定的控制点数量
  int samples_per_span = 3;           ///< 优化时每段样条内的采样点数

  int max_iterations = 150;           ///< L-BFGS 最大迭代次数
  int memory_size = 8;                ///< L-BFGS 历史记忆窗口
  double g_epsilon = 1.0e-3;          ///< 梯度收敛阈值
  int lbfgs_past = 5;                 ///< 相对下降率判断窗口
  double lbfgs_delta = 1.0e-4;        ///< 相对下降率停止阈值
  int max_linesearch = 20;            ///< 单步线搜索最大尝试次数
};

/// 单次路径优化输出
struct OptimizePathResult {
  bool success = false;
  bool used_fallback = false;
  std::vector<Point2D> path;
  std::string message;
};

/**
 * @brief 均匀三次 B 样条 + L-BFGS 后端轨迹平滑器（纯 C++ + Eigen，无 ROS 依赖）
 */
class BSplineOptimizer {
 public:
  explicit BSplineOptimizer(
      const BSplineOptimizerConfig& cfg = BSplineOptimizerConfig{})
      : cfg_(cfg) {}

  void setConfig(const BSplineOptimizerConfig& cfg) { cfg_ = cfg; }
  const BSplineOptimizerConfig& config() const { return cfg_; }

  /**
   * @brief 将前端路径平滑为 C^2 连续、无碰撞且曲率受控的轨迹
   * @param map 含 Signed ESDF 的地图（用于距离与梯度查询）
   * @param raw_path 前端规划路径（如 A* raw_path）
   */
  OptimizePathResult optimize(const GridMap& map,
                              const std::vector<Point2D>& raw_path) const;

 private:
  BSplineOptimizerConfig cfg_;
};

}  // namespace my_nav
