#pragma once

#include <chrono>
#include <vector>

#include "my_nav/astar_planner.hpp"
#include "my_nav/bspline_optimizer.hpp"
#include "my_nav/elevation_costmap.hpp"
#include "my_nav/grid_map.hpp"
#include "my_nav/ground_segmentor.hpp"
#include "my_nav/mppi_controller.hpp"
#include "my_nav/pure_pursuit.hpp"
#include "my_nav/recovery_manager.hpp"
#include "my_nav/types.hpp"

namespace my_nav {

/// 局部跟踪/控制算法选择
enum class TrackerType {
  PURE_PURSUIT = 0,
  MPPI = 1,
};

/// 导航引擎聚合配置
struct NavConfig {
  AStarConfig planner;
  BSplineOptimizerConfig optimizer;
  PurePursuitConfig tracker;
  MPPIConfig mppi;
  CloudPreprocessConfig cloud_preprocess;
  GroundSegmentorConfig ground_segmentor;
  ElevationCostmapConfig elevation_costmap;
  RecoveryConfig recovery;

  TrackerType tracker_type = TrackerType::PURE_PURSUIT;
  bool enable_path_optimizer = true;

  // 点云转栅格参数
  double min_obstacle_height = 0.04;
  double max_obstacle_height = 2.0;
  int min_obstacle_points_per_cell = 2;

  // 双层高程重规划与运控局部路径输出参数
  bool enable_dynamic_replan = true;
  double replan_check_horizon = 3.0;
  double local_path_horizon = 2.0;
  double local_path_step = 0.10;
  double lookahead_goal_dist = 0.80;
};

/**
 * @brief 导航核心引擎（纯 C++，零 ROS 依赖）
 *
 * 组合 GridMap + AStarPlanner + BSplineOptimizer + PurePursuit/MPPI
 * + GroundSegmentor，并维护最小决策状态机：IDLE -> RUNNING -> REACHED / FAILED
 */
class NavEngine {
 public:
  explicit NavEngine(const NavConfig& cfg = NavConfig{});

  void setConfig(const NavConfig& cfg);
  const NavConfig& config() const { return cfg_; }

  GridMap& map() { return map_; }
  const GridMap& map() const { return map_; }

  /// 接收世界坐标系点云并执行裁剪、滑窗融合、PCA地面分割、地图更新与 ESDF 重算
  const GroundSegmentationResult& ingestPointCloud(
      const std::vector<Point3D>& world_points, const Pose3D& robot_pose);

  /// 加载全局先验高程图，转换并保存为静态底图快照
  ElevationAnalysisResult loadGlobalElevationMap(
      const ElevationGrid& global_elev, double map_resolution = 0.05);

  /// 注入局部实时高程图：恢复先验底图并在观测区覆写、重算 ESDF，若阻断当前路径则自动重规划
  bool ingestLocalElevationMap(const ElevationGrid& local_elev,
                               const Pose2D& current_pose);

  /// 检查当前活跃路径前方检查视距内是否被新障碍/悬崖阻断
  bool isActivePathBlocked(const Pose2D& current_pose) const;

  /// 生成下游运控可直接使用的综合指令（cmd_vel + map/base 局部路径 + 前瞻点）
  LocomotionCommand buildLocomotionCommand(const Pose2D& current_pose,
                                           const VelocityCmd& cmd_vel) const;

  /// 接收新目标点并触发全局规划（+ 可选 B样条 L-BFGS 优化）；成功则切入 RUNNING
  bool setGoal(const Pose2D& current_pose, const Point2D& goal);

  /// 取消当前任务，回到 IDLE
  void cancel();

  /// 控制周期步进（无外部速度反馈时使用内部预测速度）
  VelocityCmd step(const Pose2D& current_pose);

  /// 控制周期步进（带外部里程计速度反馈，推荐 MPPI 模式使用）
  VelocityCmd step(const Pose2D& current_pose, const VelocityCmd& current_vel);

  NavState state() const { return state_; }
  RecoveryLevel recoveryLevel() const { return recovery_.level(); }
  bool recoveryNeedsHighStepGait() const {
    return state_ == NavState::RECOVERING && recovery_.physicalStuckFlag();
  }
  const Point2D& goal() const { return goal_; }
  const PlanResult& lastPlan() const { return last_plan_; }
  const std::vector<Pose2D>& predictedTrajectory() const {
    return mppi_.predictedTrajectory();
  }
  const GroundSegmentationResult& lastGroundSegmentation() const {
    return last_seg_;
  }

 private:
  NavConfig cfg_;
  GridMap map_;
  AStarPlanner planner_;
  BSplineOptimizer optimizer_;
  PurePursuit tracker_;
  MPPIController mppi_;
  SlidingWindowCloud cloud_window_;
  GroundSegmentor ground_segmentor_;
  ElevationCostmapAnalyzer elevation_analyzer_;
  RecoveryManager recovery_;

  /// 脱困周期步进辅助函数
  VelocityCmd stepRecovery(const Pose2D& current_pose);

  NavState state_ = NavState::IDLE;
  Point2D goal_{};
  PlanResult last_plan_{};
  std::vector<Point2D> active_path_;
  GroundSegmentationResult last_seg_{};
};

}  // namespace my_nav
