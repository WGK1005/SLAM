#pragma once

#include <deque>
#include <vector>

#include "my_nav/types.hpp"

namespace my_nav {

/// 点云预处理与滑动窗口融合参数（纯 C++，无 PCL 依赖）
struct CloudPreprocessConfig {
  double crop_half_x = 7.0;          ///< 以机器人为中心的 X 裁剪半宽（米）
  double crop_half_y = 7.0;          ///< 以机器人为中心的 Y 裁剪半宽（米）
  double crop_min_z = -2.0;          ///< 相对机器人基准高度的最低 Z（米）
  double crop_max_z = 2.0;           ///< 相对机器人基准高度的最高 Z（米，可用于过滤天花板/限高上方结构）
  int sliding_window_size = 3;       ///< 多帧融合窗口大小（1 表示仅单帧）
  double voxel_leaf_size = 0.04;     ///< 空间哈希体素降采样尺寸（<=0 关闭）
};

/// 2.5D 多分辨率网格 + 局部 PCA 地面分割参数
struct GroundSegmentorConfig {
  double min_range = 0.15;
  double max_range = 15.0;
  double min_z = -2.0;
  double max_z = 2.0;

  bool enable_voxel_downsample = true;
  double voxel_leaf_size = 0.03;

  // 距离分带 2.5D 网格分辨率
  double near_band_max_range = 4.0;
  double mid_band_max_range = 10.0;
  double near_grid_resolution = 0.50;
  double mid_grid_resolution = 0.90;
  double far_grid_resolution = 1.30;

  // 局部 PCA 平面拟合参数
  int min_points_per_cell = 4;
  int max_pca_samples = 48;
  double plane_fit_z_thresh = 0.20;
  double max_plane_flatness = 0.03;
  double min_plane_planarity = 0.02;

  // 地面种子与主地面高度估计
  double seed_max_angle_deg = 15.0;
  double seed_local_height_range_thresh = 0.20;
  double seed_height_thresh = 0.20;
  double seed_search_radius = 2.5;
  double ground_percentile_for_init = 0.15;

  // 区域生长与分组合并
  double grow_max_angle_deg = 15.0;
  double grow_center_height_diff = 0.20;
  double grow_border_height_diff = 0.15;
  int grow_min_neighbor_points = 4;
  double border_band_width = 0.25;
  bool allow_no_plane_neighbor = true;
  double low_percentile_for_border = 0.30;

  double group_merge_height_diff = 0.15;
  double group_merge_angle_deg = 15.0;
  double gap_tolerance = 1.5;
  double group_merge_gap_angle_deg = 20.0;
  double group_gap_max_predict_height_diff = 0.10;

  // Mixed-cell 三阶段恢复与点级置信度分类
  double mixed_cell_height_range_thresh = 0.20;
  double mixed_cell_low_percentile = 0.12;
  int mixed_cell_min_low_points = 4;
  double mixed_cell_recovered_max_angle_deg = 40.0;
  double mixed_cell_recovered_height_diff = 0.15;
  double mixed_cell_point_to_plane_thresh = 0.05;

  double point_to_plane_ground_thresh = 0.15;
  double confidence_thresh = 0.10;
};

/// 地面分割结果
struct GroundSegmentationResult {
  std::vector<Point3D> ground_points;
  std::vector<Point3D> non_ground_points;
  double estimated_ground_z = 0.0;
  bool has_estimated_ground_z = false;
  int ground_cell_count = 0;
  int recovered_cell_count = 0;
};

/**
 * @brief 点云裁剪与多帧滑窗融合辅助类（纯 C++，无 PCL 依赖）
 */
class SlidingWindowCloud {
 public:
  explicit SlidingWindowCloud(
      const CloudPreprocessConfig& cfg = CloudPreprocessConfig{})
      : cfg_(cfg) {}

  void setConfig(const CloudPreprocessConfig& cfg);
  const CloudPreprocessConfig& config() const { return cfg_; }
  void clear();

  /**
   * @brief 注入一帧世界坐标系下的点云，按机器人位置裁剪并输出滑动窗口融合点云
   * @param raw_world_points 当前帧点云（世界坐标系）
   * @param robot_pose 机器人当前 3D 位姿
   * @return 裁剪+融合+降采样后的世界坐标系点云
   */
  std::vector<Point3D> pushAndFuse(
      const std::vector<Point3D>& raw_world_points, const Pose3D& robot_pose);

 private:
  CloudPreprocessConfig cfg_;
  std::deque<std::vector<Point3D>> window_;
};

/**
 * @brief 多分辨率 2.5D 网格 + 局部 PCA + 区域生长 + Mixed-Cell 恢复地面分割器
 *
 * 纯 C++17 + Eigen3 实现（零 PCL / ROS 依赖），可直接嵌入 my_nav_core 离线测试。
 */
class GroundSegmentor {
 public:
  explicit GroundSegmentor(
      const GroundSegmentorConfig& cfg = GroundSegmentorConfig{})
      : cfg_(cfg) {}

  void setConfig(const GroundSegmentorConfig& cfg) { cfg_ = cfg; }
  const GroundSegmentorConfig& config() const { return cfg_; }

  GroundSegmentationResult segment(const std::vector<Point3D>& world_points,
                                   const Pose3D& robot_pose) const;

 private:
  GroundSegmentorConfig cfg_;
};

}  // namespace my_nav
