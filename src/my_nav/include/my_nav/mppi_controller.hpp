#pragma once

#include <random>
#include <vector>

#include "my_nav/grid_map.hpp"
#include "my_nav/types.hpp"

namespace my_nav {

/// MPPI 局部规划控制器参数（支持差速与全向底盘）
struct MPPIConfig {
  bool omni_mode = false;        ///< false = 差速 (vx, wz)；true = 全向 (vx, vy, wz)
  double model_dt = 0.05;        ///< 预测步长（秒），应与控制周期一致
  int time_steps = 30;           ///< 预测时域步数
  int batch_size = 200;          ///< 每轮采样的候选控制序列数量
  int iteration_count = 1;       ///< 每周期优化迭代次数

  // 运动学速度与加速度限制
  double min_vx = -0.15;
  double max_vx = 1.00;
  double max_vy = 0.60;
  double max_wz = 1.50;
  double max_ax = 1.80;
  double max_ay = 1.50;
  double max_az = 3.50;

  // 噪声与温度参数
  double vx_std = 0.22;
  double vy_std = 0.18;
  double wz_std = 0.45;
  double vx_alpha = 0.80;        ///< AR(1) 时间相关系数
  double vy_alpha = 0.80;
  double wz_alpha = 0.88;

  bool adaptive_temperature = true;
  double temperature = 0.70;
  double target_ess_ratio = 0.30;
  double min_temperature = 0.15;
  double max_temperature = 2.50;
  double gamma = 0.01;
  bool shift_control_sequence = true;

  // 终点与足迹安全参数
  double goal_tolerance = 0.15;
  double robot_radius = 0.25;
  std::vector<Point2D> footprint;  ///< 若为空，则由 robot_radius 自动生成八边形足迹
  double footprint_sample_step = 0.08;

  double esdf_safe_distance = 0.38;
  double esdf_collision_distance = 0.02;
  double esdf_repulsion_weight = 8.0;
  double esdf_collision_cost = 1.0e5;

  // 2.5D 地形可通行软代价与台阶限速（按采样步数均值归一化，防止台阶前畏缩停滞）
  double traversability_weight = 1.5;
  bool enable_terrain_speed_limit = true;
  double stair_max_vx = 0.35;
  double stair_max_vy = 0.15;
  double stair_trav_threshold = 0.30;
  double terrain_lookahead_dist = 0.45;

  // 路径跟随与跟踪 Critic 权重
  double path_follow_weight = 4.0;
  int path_follow_lookahead_steps = 5;

  double path_tracking_weight = 1.0;
  double lateral_error_weight = 16.0;
  double heading_error_weight = 8.0;
  double speed_error_weight = 12.0;
  double lateral_velocity_weight = 2.5;
  double yaw_rate_error_weight = 1.5;
  double yaw_rate_gate_distance = 0.25;
  double curvature_gain = 1.2;
  double min_curve_speed = 0.10;
  double convergence_gain = 1.5;
  double softening_speed = 0.20;
  double max_convergence_angle = 0.45;
  double time_discount = 0.96;
  int trajectory_step = 2;
  int projection_search_window = 16;

  uint32_t random_seed = 42;
};

/**
 * @brief 自研纯 C++ MPPI 局部规划控制器（支持差速 & 全向模式，零 xtensor/ROS 依赖）
 *
 * 融合了 AR(1) 时序相关噪声、正负成对采样、确定性先验候选注入、
 * 基于 ESS 的二分法自适应温度，以及 ESDF 足迹碰撞与曲率前馈跟踪评价。
 */
class MPPIController {
 public:
  explicit MPPIController(const MPPIConfig& cfg = MPPIConfig{});

  void setConfig(const MPPIConfig& cfg);
  const MPPIConfig& config() const { return cfg_; }

  void setPath(const std::vector<Point2D>& path);
  void clearPath();
  void reset();

  /**
   * @brief 计算本周期控制指令
   * @param map 含 Signed ESDF 的栅格地图（允许为空指针或未初始化，未提供时不做 ESDF 碰撞代价）
   * @param pose 当前机器人位姿
   * @param current_vel 当前反馈速度（用于加速度平滑约束）
   * @param cmd 输出速度指令
   * @param reached 是否到达终点
   */
  bool computeVelocity(const GridMap* map, const Pose2D& pose,
                       const VelocityCmd& current_vel, VelocityCmd& cmd,
                       bool& reached);

  /// 无外部速度反馈时使用内部上一周期指令作为当前速度估计
  bool computeVelocity(const GridMap* map, const Pose2D& pose, VelocityCmd& cmd,
                       bool& reached);

  const std::vector<Pose2D>& predictedTrajectory() const {
    return predicted_trajectory_;
  }

 private:
  void rebuildFootprintSamples();
  void resizeBuffers();
  void generateNoise();
  void buildCandidatesAndRollout(const Pose2D& pose,
                                 const VelocityCmd& current_vel);
  void evaluateCritics(const GridMap* map, std::size_t progress_idx);
  bool updateControlSequence();
  double effectiveSampleSize(double min_cost, double temperature) const;
  double selectTemperature(double min_cost) const;
  void buildPredictedTrajectory(const Pose2D& pose,
                                const VelocityCmd& current_vel);
  bool validatePredictedTrajectory(const GridMap* map) const;
  void shiftControlSequence();

  double clampLinearX(double curr, double target) const;
  double clampLinearY(double curr, double target) const;
  double clampAngularZ(double curr, double target) const;

  std::size_t updateProgressIndex(const Pose2D& pose);

  MPPIConfig cfg_;
  std::vector<Point2D> path_;
  std::vector<Point2D> footprint_samples_;
  std::size_t progress_idx_ = 0;

  // 名义控制序列（长度为 time_steps）
  std::vector<double> nom_vx_;
  std::vector<double> nom_vy_;
  std::vector<double> nom_wz_;

  // 候选控制与预测轨迹（平铺 batch_size * time_steps）
  std::vector<double> noise_vx_;
  std::vector<double> noise_vy_;
  std::vector<double> noise_wz_;

  std::vector<double> cand_vx_;
  std::vector<double> cand_vy_;
  std::vector<double> cand_wz_;

  std::vector<double> traj_x_;
  std::vector<double> traj_y_;
  std::vector<double> traj_yaw_;
  std::vector<double> traj_vx_;
  std::vector<double> traj_vy_;
  std::vector<double> traj_wz_;

  std::vector<double> costs_;
  std::vector<Pose2D> predicted_trajectory_;
  VelocityCmd last_cmd_{};

  std::mt19937 rng_;
  std::normal_distribution<double> normal_dist_{0.0, 1.0};
};

}  // namespace my_nav
