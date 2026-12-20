#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

#include "my_nav/grid_map.hpp"
#include "my_nav/types.hpp"

namespace my_nav {

/// 2.5D 高程栅格输入容器（行优先：index = gy * width + gx）
struct ElevationGrid {
  int width = 0;
  int height = 0;
  double resolution = 0.02;
  double origin_x = 0.0;
  double origin_y = 0.0;

  std::vector<float> elevation;   ///< 高度 z（米），未知或无效填 NaN
  std::vector<uint8_t> validity;  ///< 0 = 未知，1 = 补洞，2 = 实测（为空时按 elevation 是否有限自动判断）

  bool inBounds(int gx, int gy) const {
    return gx >= 0 && gx < width && gy >= 0 && gy < height;
  }

  int toIndex(int gx, int gy) const { return gy * width + gx; }

  bool worldToGrid(double wx, double wy, int& gx, int& gy) const {
    if (width <= 0 || height <= 0 || resolution <= 1.0e-6) {
      return false;
    }
    gx = static_cast<int>(std::floor((wx - origin_x) / resolution));
    gy = static_cast<int>(std::floor((wy - origin_y) / resolution));
    return inBounds(gx, gy);
  }

  Point2D gridToWorld(int gx, int gy) const {
    return Point2D{
        origin_x + (static_cast<double>(gx) + 0.5) * resolution,
        origin_y + (static_cast<double>(gy) + 0.5) * resolution,
    };
  }
};

/// 高程图 → 可通行/代价地图分析器参数（双尺度 + 双聚类不误杀台阶）
struct ElevationCostmapConfig {
  // 1. 预处理：去正毛刺与对侧支撑保边补洞
  bool enable_spike_filter = true;
  float spike_height_thresh = 0.10f;
  float spike_support_tol = 0.04f;
  int spike_max_support_neighbors = 1;

  bool enable_hole_fill = true;
  int hole_fill_iterations = 3;
  int hole_fill_min_neighbors = 4;
  bool hole_fill_require_opposite_support = true;
  float hole_fill_riser_span_thresh = 0.08f;

  // 2. 双尺度几何窗口与台阶判据
  float step_window_radius = 0.08f;
  float macro_slope_radius = 0.28f;
  int macro_sample_stride = 2;
  float min_valid_ratio = 0.60f;
  float trim_ratio = 0.05f;
  float h_flat = 0.05f;
  float h_max = 0.24f;
  float tread_std_max = 0.030f;
  float stair_mid_band_ratio = 0.15f;
  float stair_min_layer_ratio = 0.15f;
  float stair_max_mid_ratio = 0.35f;
  float max_slope_rad = 0.56f;
  float max_stair_macro_slope_rad = 0.70f;
  float max_roughness = 0.05f;
  float roughness_deadband = 0.015f;

  // 3. 软代价权重与孤立障碍去噪
  float slope_cost_weight = 0.45f;
  float roughness_cost_weight = 0.35f;
  float stair_base_cost = 0.35f;
  float stair_height_weight = 0.30f;
  float filled_cell_penalty = 0.12f;
  float unknown_cost = 0.85f;
  bool unknown_is_lethal = false;
  bool enable_despike_lethal = true;

  // 4. 复杂非致命可踏区（轮胎阵 / 砖木坑 / 梅花桩专用）
  bool allow_rough_traversable = false;
  float rough_max_height = 0.20f;
  float rough_traversable_cost = 0.80f;
};

/// 单次高程图分析结果
struct ElevationAnalysisResult {
  int width = 0;
  int height = 0;
  double resolution = 0.02;
  double origin_x = 0.0;
  double origin_y = 0.0;

  std::vector<float> cleaned_elevation;
  std::vector<uint8_t> cleaned_validity;
  std::vector<uint8_t> occupancy;
  std::vector<float> traversability;
  std::vector<TerrainType> terrain;
};

/**
 * @brief 将 2.5D 高程图转换为包含硬障碍、台阶软代价与地形类别的代价分析模块（纯 C++17）
 */
class ElevationCostmapAnalyzer {
 public:
  explicit ElevationCostmapAnalyzer(
      const ElevationCostmapConfig& cfg = ElevationCostmapConfig{})
      : cfg_(cfg) {}

  void setConfig(const ElevationCostmapConfig& cfg) { cfg_ = cfg; }
  const ElevationCostmapConfig& config() const { return cfg_; }

  /// 对输入高程图执行：去毛刺 -> 保边补洞 -> 双尺度+双聚类可通行分析 -> 孤立致命格去噪
  ElevationAnalysisResult analyze(const ElevationGrid& input) const;

  /// 将分析结果保守投影写入目标 GridMap（忽略 UNKNOWN 区域，支持细格到粗格投影）
  void applyToGridMap(const ElevationAnalysisResult& analysis, GridMap& map,
                      bool recompute_esdf = true) const;

 private:
  ElevationCostmapConfig cfg_;
};

}  // namespace my_nav
