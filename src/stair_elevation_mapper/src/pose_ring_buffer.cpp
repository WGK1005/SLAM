#include "stair_elevation_mapper/pose_ring_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace stair_elevation_mapper {

PoseRingBuffer::PoseRingBuffer(std::size_t capacity)
    : buffer_(std::max<std::size_t>(capacity, 2)),
      capacity_(std::max<std::size_t>(capacity, 2)) {}

const StampedPose& PoseRingBuffer::atLogical(std::size_t logical_idx) const {
  return buffer_[(head_ + logical_idx) % capacity_];
}

void PoseRingBuffer::push(double stamp_sec, const Eigen::Vector3d& position,
                          const Eigen::Quaterniond& orientation) {
  if (!std::isfinite(stamp_sec) || !position.allFinite()) {
    return;
  }
  Eigen::Quaterniond q = orientation.normalized();
  if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
    return;
  }

  std::unique_lock<std::shared_mutex> lock(mutex_);
  if (size_ > 0) {
    const std::size_t newest_idx = (head_ + size_ - 1) % capacity_;
    const double newest_stamp = buffer_[newest_idx].stamp_sec;
    if (stamp_sec < newest_stamp) {
      // Drop delayed out-of-order poses so binary search invariant holds.
      return;
    }
    if (std::abs(stamp_sec - newest_stamp) < 1e-9) {
      buffer_[newest_idx] = StampedPose{stamp_sec, position, q};
      return;
    }
  }

  if (size_ < capacity_) {
    const std::size_t write_idx = (head_ + size_) % capacity_;
    buffer_[write_idx] = StampedPose{stamp_sec, position, q};
    ++size_;
  } else {
    buffer_[head_] = StampedPose{stamp_sec, position, q};
    head_ = (head_ + 1) % capacity_;
  }
}

bool PoseRingBuffer::latest(StampedPose& out) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  if (size_ == 0) {
    return false;
  }
  out = atLogical(size_ - 1);
  return true;
}

std::size_t PoseRingBuffer::size() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return size_;
}

void PoseRingBuffer::clear() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  head_ = 0;
  size_ = 0;
}

bool PoseRingBuffer::interpolate(double query_stamp_sec, StampedPose& out,
                                 double max_extrapolation_sec) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  if (size_ == 0) {
    return false;
  }

  const StampedPose& oldest = atLogical(0);
  const StampedPose& newest = atLogical(size_ - 1);

  if (query_stamp_sec >= newest.stamp_sec) {
    if (query_stamp_sec - newest.stamp_sec <= max_extrapolation_sec) {
      out = newest;
      out.stamp_sec = query_stamp_sec;
      return true;
    }
    return false;
  }

  if (query_stamp_sec <= oldest.stamp_sec) {
    if (oldest.stamp_sec - query_stamp_sec <= max_extrapolation_sec) {
      out = oldest;
      out.stamp_sec = query_stamp_sec;
      return true;
    }
    return false;
  }

  // Binary search for largest index lo where atLogical(lo).stamp_sec <= query_stamp_sec.
  std::size_t lo = 0;
  std::size_t hi = size_ - 1;
  while (lo + 1 < hi) {
    const std::size_t mid = lo + (hi - lo) / 2;
    if (atLogical(mid).stamp_sec <= query_stamp_sec) {
      lo = mid;
    } else {
      hi = mid;
    }
  }

  const StampedPose& p0 = atLogical(lo);
  const StampedPose& p1 = atLogical(hi);
  const double dt = p1.stamp_sec - p0.stamp_sec;
  const double alpha =
      (dt > 1e-9) ? std::clamp((query_stamp_sec - p0.stamp_sec) / dt, 0.0, 1.0)
                  : 0.0;

  out.stamp_sec = query_stamp_sec;
  out.position = (1.0 - alpha) * p0.position + alpha * p1.position;
  Eigen::Quaterniond q1 = p1.orientation;
  if (p0.orientation.dot(q1) < 0.0) {
    q1.coeffs() = -q1.coeffs();
  }
  out.orientation = p0.orientation.slerp(alpha, q1).normalized();
  return true;
}

double extractYaw(const Eigen::Matrix3d& rot) {
  return std::atan2(rot(1, 0), rot(0, 0));
}

double extractYaw(const Eigen::Quaterniond& q) {
  const Eigen::Quaterniond qn = q.normalized();
  const double siny_cosp =
      2.0 * (qn.w() * qn.z() + qn.x() * qn.y());
  const double cosy_cosp =
      1.0 - 2.0 * (qn.y() * qn.y() + qn.z() * qn.z());
  return std::atan2(siny_cosp, cosy_cosp);
}

Eigen::Isometry3d makeTransformFromXYZRPY(double x, double y, double z,
                                          double roll, double pitch, double yaw) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, y, z);
  Eigen::AngleAxisd rx(roll, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());
  T.linear() = (rz * ry * rx).toRotationMatrix();
  return T;
}

}  // namespace stair_elevation_mapper
