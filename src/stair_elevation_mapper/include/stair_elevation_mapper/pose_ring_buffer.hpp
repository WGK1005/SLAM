#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <shared_mutex>
#include <vector>

namespace stair_elevation_mapper {

struct StampedPose {
  double stamp_sec = 0.0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

/**
 * @brief Thread-safe fixed-capacity ring buffer of timestamped 6-DoF poses
 *        with LERP position and SLERP orientation interpolation.
 */
class PoseRingBuffer {
 public:
  explicit PoseRingBuffer(std::size_t capacity = 256);

  /// Push a new pose; normalizes orientation and preserves monotonic ordering.
  void push(double stamp_sec, const Eigen::Vector3d& position,
            const Eigen::Quaterniond& orientation);

  /// Interpolate pose at query_stamp_sec within max_extrapolation_sec tolerance.
  bool interpolate(double query_stamp_sec, StampedPose& out,
                   double max_extrapolation_sec = 0.05) const;

  /// Retrieve the most recent pose in the buffer.
  bool latest(StampedPose& out) const;

  /// Number of stored poses.
  std::size_t size() const;

  void clear();

 private:
  const StampedPose& atLogical(std::size_t logical_idx) const;

  std::vector<StampedPose> buffer_;
  std::size_t capacity_;
  std::size_t head_ = 0;
  std::size_t size_ = 0;
  mutable std::shared_mutex mutex_;
};

/// Extract yaw angle (rad) around world Z axis from rotation matrix.
double extractYaw(const Eigen::Matrix3d& rot);

/// Extract yaw angle (rad) around world Z axis from quaternion.
double extractYaw(const Eigen::Quaterniond& q);

/// Build an Isometry3d from [x, y, z, roll, pitch, yaw] (extrinsic XYZ / intrinsic ZYX).
Eigen::Isometry3d makeTransformFromXYZRPY(double x, double y, double z,
                                          double roll, double pitch, double yaw);

}  // namespace stair_elevation_mapper
