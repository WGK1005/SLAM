#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <limits>
#include <shared_mutex>
#include <vector>

namespace stair_elevation_mapper {

struct GridConfig {
  double length_x = 4.0;
  double length_y = 4.0;
  double resolution = 0.02;

  float min_variance = 1.0e-5f;
  float max_variance = 0.05f;
  float process_noise_per_sec = 0.0f;
  float mahalanobis_thresh = 2.5f;

  // Dual-state candidate confirmation prevents flying-pixel spikes on stair edges.
  int candidate_confirm_hits = 2;
  int single_frame_confirm_points = 4;
  bool single_frame_lidar_only = false;
  int depth_init_confirm_hits = 1;
  float candidate_merge_tol = 0.04f;

  // Height cropping relative to robot base_z to reject ceilings / upper stair flights.
  float min_rel_z = -1.50f;
  float max_rel_z = 0.65f;
  float max_rel_z_slope = 0.65f;
  float max_rel_z_far = 1.60f;

  // Intra-cell aggregation quantile when >= 3 points land in the same cell in one frame.
  float intra_cell_percentile = 0.75f;

  // Lightweight 2D DDA ray-casting visibility cleanup for dynamic obstacles.
  bool enable_ray_cleanup = true;
  float ray_clearance_margin = 0.12f;
  float ray_decay_step = 0.35f;
  float ray_clear_threshold = 2.0f;
  int ray_stride = 2;

  // Edge-preserving post-processing filters.
  bool enable_spike_filter = true;
  float spike_height_thresh = 0.08f;
  int spike_max_support_neighbors = 0;

  bool enable_hole_fill = true;
  int hole_fill_min_neighbors = 3;
  int hole_fill_iterations = 4;
  bool hole_fill_require_opposite_support = false;
  float hole_fill_riser_span_thresh = 0.08f;

  // Dual-layer overhang / height-limit bar clearance detection (e.g. 29cm RC frame).
  bool enable_overhang_detection = true;
  float overhang_min_clearance = 0.18f;
  float overhang_max_clearance = 0.65f;
  float overhang_mid_band_margin = 0.05f;
};

struct SelfFilterConfig {
  bool enable = true;
  float min_x = -0.42f;
  float max_x = 0.42f;
  float min_y = -0.26f;
  float max_y = 0.26f;
  float min_z = -0.45f;
  float max_z = 0.25f;
};

/// Returns true if a body-frame point lies inside the robot's chassis/leg bounding box.
inline bool isPointInsideSelfFilter(const Eigen::Vector3f& p_body,
                                    const SelfFilterConfig& cfg) {
  if (!cfg.enable) {
    return false;
  }
  return p_body.x() >= cfg.min_x && p_body.x() <= cfg.max_x &&
         p_body.y() >= cfg.min_y && p_body.y() <= cfg.max_y &&
         p_body.z() >= cfg.min_z && p_body.z() <= cfg.max_z;
}

struct Cell {
  float z = std::numeric_limits<float>::quiet_NaN();
  float var = 1.0f;
  double last_stamp = 0.0;
  float cand_z = std::numeric_limits<float>::quiet_NaN();
  float cand_var = 1.0f;
  float clear_score = 0.0f;
  float overhang_z = std::numeric_limits<float>::quiet_NaN();
  uint16_t cand_hits = 0;
  uint8_t valid = 0;
  uint8_t source_flags = 0;  // 1 = lidar, 2 = depth
  uint8_t overhang_valid = 0;
};

struct PointObservation {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float var = 0.01f;
  uint8_t source_flag = 1;
};

struct GridSnapshot {
  int nx = 0;
  int ny = 0;
  double resolution = 0.02;
  double center_x = 0.0;
  double center_y = 0.0;
  // Row-major logical arrays: idx = ly * nx + lx (x corresponds to lx, y to ly).
  std::vector<float> elevation;
  std::vector<float> variance;
  std::vector<float> overhang_clearance;
  std::vector<uint8_t> validity;  // 2 = raw, 1 = hole-filled, 0 = invalid
};

/**
 * @brief Robot-centric 2cm O(1) ring-buffer elevation grid with edge-preserving
 *        dual-state Kalman fusion, 2D DDA ray cleanup, and small-hole median fill.
 */
class RollingElevationGrid {
 public:
  explicit RollingElevationGrid(const GridConfig& cfg = GridConfig{});

  void reset();

  /// O(1) ring-buffer recenter around (center_x, center_y), clearing newly exposed margins.
  void recenter(double center_x, double center_y);

  /// Integrate a frame of world-frame observations and run optional ray cleanup + post-process.
  void integrateFrame(const std::vector<PointObservation>& obs,
                      const Eigen::Vector3f& sensor_origin, double base_z,
                      double stamp_sec);

  /// Seed unobserved cells within a world-frame footprint rectangle with a floor prior.
  void seedFootprintPrior(double cx, double cy, double half_x, double half_y,
                          float z_floor, float var, double stamp_sec);

  /// Run asymmetric spike filter + edge-preserving median hole fill on current grid.
  void runPostProcess();

  /// Thread-safe snapshot for RViz2 / GridMap publishing.
  void snapshot(GridSnapshot& out) const;

  /// Shared mutex for batched zero-lock-overhead read access by HeightScanSampler.
  std::shared_mutex& mutex() const { return mutex_; }

  // --- Unlocked read helpers (caller must hold shared_lock on mutex()) ---
  bool initialized() const { return initialized_; }
  int nx() const { return nx_; }
  int ny() const { return ny_; }
  double resolution() const { return cfg_.resolution; }
  double invResolution() const { return inv_res_; }
  int originGx() const { return origin_gx_; }
  int originGy() const { return origin_gy_; }
  double centerX() const;
  double centerY() const;

  bool worldToGlobalCell(double wx, double wy, int& gx, int& gy) const;
  bool globalCellToLogical(int gx, int gy, int& lx, int& ly) const;
  std::size_t logicalToFlat(int lx, int ly) const;
  bool queryRawOrFilledLogical(int lx, int ly, float& z_out, float& var_out,
                               bool& is_raw) const;
  bool queryRawOrFilledWorld(double wx, double wy, float& z_out, float& var_out,
                             bool& is_raw) const;
  bool queryOverhangLogical(int lx, int ly, float& clearance_out) const;

  const GridConfig& config() const { return cfg_; }

 private:
  struct BucketEntry {
    uint32_t flat_idx;
    float z;
    float var;
    uint8_t source_flag;
  };

  void clearAllLocked();
  void clearCellAtPhysical(int px, int py);
  void recenterLocked(double center_x, double center_y);
  void runPostProcessLocked();

  GridConfig cfg_;
  double inv_res_ = 50.0;
  int nx_ = 200;
  int ny_ = 200;

  bool initialized_ = false;
  int origin_gx_ = 0;
  int origin_gy_ = 0;
  int ring_x_ = 0;
  int ring_y_ = 0;

  std::vector<Cell> cells_;
  std::vector<float> filled_z_;
  std::vector<uint8_t> filled_valid_;
  std::vector<float> filled_z_next_;
  std::vector<uint8_t> filled_valid_next_;

  // Reusable scratch buffers to keep steady-state heap allocations at zero.
  std::vector<BucketEntry> frame_buckets_;
  std::vector<float> scratch_z_;
  std::vector<uint8_t> spike_kill_mask_;

  mutable std::shared_mutex mutex_;
};

}  // namespace stair_elevation_mapper
