#include "my_nav/ground_segmentor.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace my_nav {
namespace {

struct VoxelKey {
  int64_t ix = 0;
  int64_t iy = 0;
  int64_t iz = 0;

  bool operator==(const VoxelKey& o) const noexcept {
    return ix == o.ix && iy == o.iy && iz == o.iz;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& k) const noexcept {
    const uint64_t h1 = static_cast<uint64_t>(k.ix) * 73856093ULL;
    const uint64_t h2 = static_cast<uint64_t>(k.iy) * 19349663ULL;
    const uint64_t h3 = static_cast<uint64_t>(k.iz) * 83492791ULL;
    return static_cast<std::size_t>(h1 ^ h2 ^ h3);
  }
};

std::vector<Point3D> voxelDownsample(const std::vector<Point3D>& points,
                                     double leaf_size) {
  if (leaf_size <= 1.0e-4 || points.empty()) {
    return points;
  }

  struct Accum {
    double sx = 0.0;
    double sy = 0.0;
    double sz = 0.0;
    int count = 0;
  };

  std::unordered_map<VoxelKey, Accum, VoxelKeyHash> grid;
  grid.reserve(points.size());
  const double inv_leaf = 1.0 / leaf_size;

  for (const auto& pt : points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    const VoxelKey key{
        static_cast<int64_t>(std::floor(pt.x * inv_leaf)),
        static_cast<int64_t>(std::floor(pt.y * inv_leaf)),
        static_cast<int64_t>(std::floor(pt.z * inv_leaf)),
    };
    auto& acc = grid[key];
    acc.sx += pt.x;
    acc.sy += pt.y;
    acc.sz += pt.z;
    acc.count += 1;
  }

  std::vector<Point3D> out;
  out.reserve(grid.size());
  for (const auto& kv : grid) {
    const double inv_c = 1.0 / static_cast<double>(kv.second.count);
    out.push_back(Point3D{
        static_cast<float>(kv.second.sx * inv_c),
        static_cast<float>(kv.second.sy * inv_c),
        static_cast<float>(kv.second.sz * inv_c),
    });
  }
  return out;
}

struct CellKey {
  int band = 0;
  int gx = 0;
  int gy = 0;

  bool operator==(const CellKey& o) const noexcept {
    return band == o.band && gx == o.gx && gy == o.gy;
  }
};

struct CellKeyHash {
  std::size_t operator()(const CellKey& k) const noexcept {
    const uint64_t h1 = static_cast<uint64_t>(k.band) * 83492791ULL;
    const uint64_t h2 = static_cast<uint64_t>(k.gx) * 73856093ULL;
    const uint64_t h3 = static_cast<uint64_t>(k.gy) * 19349663ULL;
    return static_cast<std::size_t>(h1 ^ h2 ^ h3);
  }
};

struct PlaneModel {
  bool valid = false;
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  double flatness = 0.0;
  double planarity = 0.0;

  double predictZ(double x, double y) const {
    if (std::abs(normal.z()) < 1.0e-6) {
      return centroid.z();
    }
    return centroid.z() -
           (normal.x() * (x - centroid.x()) + normal.y() * (y - centroid.y())) /
               normal.z();
  }

  double signedPointDistance(const Point3D& p) const {
    return normal.x() * (p.x - centroid.x()) +
           normal.y() * (p.y - centroid.y()) +
           normal.z() * (p.z - centroid.z());
  }
};

struct GridCell {
  CellKey key;
  double resolution = 0.5;
  double center_x = 0.0;
  double center_y = 0.0;
  double min_x = 0.0;
  double max_x = 0.0;
  double min_y = 0.0;
  double max_y = 0.0;

  std::vector<std::size_t> point_indices;
  double min_z = std::numeric_limits<double>::infinity();
  double max_z = -std::numeric_limits<double>::infinity();
  double height_range = 0.0;
  double mean_z = 0.0;

  PlaneModel plane;
  PlaneModel fallback_plane;
  PlaneModel recovered_plane;

  bool is_mixed_like = false;
  bool is_seed = false;
  int group_id = -1;
  bool is_ground = false;
  bool has_recovered_plane = false;
};

double angleBetweenNormalsDeg(const Eigen::Vector3d& a,
                              const Eigen::Vector3d& b) {
  const double dot_val = std::clamp(std::abs(a.dot(b)), 0.0, 1.0);
  return std::acos(dot_val) * (180.0 / M_PI);
}

double angleWithVerticalDeg(const Eigen::Vector3d& n) {
  const double dot_val = std::clamp(std::abs(n.z()), 0.0, 1.0);
  return std::acos(dot_val) * (180.0 / M_PI);
}

double computePercentileZ(const std::vector<Point3D>& all_pts,
                          const std::vector<std::size_t>& indices,
                          double percentile) {
  if (indices.empty()) {
    return 0.0;
  }
  std::vector<double> zs;
  zs.reserve(indices.size());
  for (std::size_t idx : indices) {
    zs.push_back(static_cast<double>(all_pts[idx].z));
  }
  const double clamped_p = std::clamp(percentile, 0.0, 1.0);
  const std::size_t k = static_cast<std::size_t>(
      std::floor(clamped_p * static_cast<double>(zs.size() - 1)));
  std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(k),
                   zs.end());
  return zs[k];
}

std::vector<std::size_t> uniformSubsample(
    const std::vector<std::size_t>& indices, int max_samples) {
  if (max_samples <= 0 || static_cast<int>(indices.size()) <= max_samples) {
    return indices;
  }
  std::vector<std::size_t> out;
  out.reserve(static_cast<std::size_t>(max_samples));
  const double stride =
      static_cast<double>(indices.size()) / static_cast<double>(max_samples);
  for (int i = 0; i < max_samples; ++i) {
    const std::size_t pos = std::min(
        indices.size() - 1,
        static_cast<std::size_t>(std::floor(static_cast<double>(i) * stride)));
    out.push_back(indices[pos]);
  }
  return out;
}

PlaneModel fitPlanePCA(const std::vector<Point3D>& pts,
                       const std::vector<std::size_t>& indices,
                       int max_samples, double max_flatness,
                       double min_planarity) {
  PlaneModel model;
  if (indices.size() < 3) {
    return model;
  }

  const std::vector<std::size_t> sampled =
      uniformSubsample(indices, max_samples);
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (std::size_t idx : sampled) {
    mean.x() += pts[idx].x;
    mean.y() += pts[idx].y;
    mean.z() += pts[idx].z;
  }
  mean /= static_cast<double>(sampled.size());

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (std::size_t idx : sampled) {
    const Eigen::Vector3d d(pts[idx].x - mean.x(), pts[idx].y - mean.y(),
                            pts[idx].z - mean.z());
    cov += d * d.transpose();
  }
  cov /= static_cast<double>(sampled.size());

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
  if (solver.info() != Eigen::Success) {
    return model;
  }

  const Eigen::Vector3d evals = solver.eigenvalues().cwiseMax(0.0);
  const double l0 = evals(0);
  const double l1 = evals(1);
  const double l2 = evals(2);
  const double sum = l0 + l1 + l2;
  if (sum <= 1.0e-12 || l2 <= 1.0e-12) {
    return model;
  }

  const double flatness = l0 / sum;
  const double planarity = (l1 - l0) / l2;
  if (flatness > max_flatness || planarity < min_planarity) {
    return model;
  }

  Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();
  if (normal.z() < 0.0) {
    normal = -normal;
  }

  model.valid = true;
  model.normal = normal;
  model.centroid = mean;
  model.flatness = flatness;
  model.planarity = planarity;
  return model;
}

std::vector<std::size_t> extractLowPercentileIndices(
    const std::vector<Point3D>& pts, const std::vector<std::size_t>& indices,
    double percentile) {
  if (indices.empty()) {
    return {};
  }
  const double z_thresh = computePercentileZ(pts, indices, percentile) + 1.0e-4;
  std::vector<std::size_t> low;
  low.reserve(indices.size());
  for (std::size_t idx : indices) {
    if (static_cast<double>(pts[idx].z) <= z_thresh) {
      low.push_back(idx);
    }
  }
  return low;
}

bool cellsOverlapOrTouch(const GridCell& a, const GridCell& b, double tol) {
  const bool overlap_x = (a.max_x + tol >= b.min_x) && (b.max_x + tol >= a.min_x);
  const bool overlap_y = (a.max_y + tol >= b.min_y) && (b.max_y + tol >= a.min_y);
  return overlap_x && overlap_y;
}

std::vector<std::size_t> extractBorderBandPoints(
    const std::vector<Point3D>& pts, const GridCell& src, const GridCell& dst,
    double band_width) {
  const double ix0 = std::max(src.min_x, dst.min_x) - band_width;
  const double ix1 = std::min(src.max_x, dst.max_x) + band_width;
  const double iy0 = std::max(src.min_y, dst.min_y) - band_width;
  const double iy1 = std::min(src.max_y, dst.max_y) + band_width;

  std::vector<std::size_t> out;
  for (std::size_t idx : src.point_indices) {
    const auto& p = pts[idx];
    if (p.x >= ix0 && p.x <= ix1 && p.y >= iy0 && p.y <= iy1) {
      out.push_back(idx);
    }
  }
  return out;
}

}  // namespace

void SlidingWindowCloud::setConfig(const CloudPreprocessConfig& cfg) {
  cfg_ = cfg;
  cfg_.sliding_window_size = std::max(1, cfg_.sliding_window_size);
  while (static_cast<int>(window_.size()) > cfg_.sliding_window_size) {
    window_.pop_front();
  }
}

void SlidingWindowCloud::clear() { window_.clear(); }

std::vector<Point3D> SlidingWindowCloud::pushAndFuse(
    const std::vector<Point3D>& raw_world_points, const Pose3D& robot_pose) {
  std::vector<Point3D> cropped;
  cropped.reserve(raw_world_points.size());

  const double min_x = robot_pose.x - cfg_.crop_half_x;
  const double max_x = robot_pose.x + cfg_.crop_half_x;
  const double min_y = robot_pose.y - cfg_.crop_half_y;
  const double max_y = robot_pose.y + cfg_.crop_half_y;
  const double min_z = robot_pose.z + cfg_.crop_min_z;
  const double max_z = robot_pose.z + cfg_.crop_max_z;

  for (const auto& p : raw_world_points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    if (p.x >= min_x && p.x <= max_x && p.y >= min_y && p.y <= max_y &&
        p.z >= min_z && p.z <= max_z) {
      cropped.push_back(p);
    }
  }

  window_.push_back(std::move(cropped));
  const int win_sz = std::max(1, cfg_.sliding_window_size);
  while (static_cast<int>(window_.size()) > win_sz) {
    window_.pop_front();
  }

  std::size_t total = 0;
  for (const auto& frame : window_) {
    total += frame.size();
  }
  std::vector<Point3D> fused;
  fused.reserve(total);
  for (const auto& frame : window_) {
    fused.insert(fused.end(), frame.begin(), frame.end());
  }

  if (cfg_.voxel_leaf_size > 1.0e-4) {
    return voxelDownsample(fused, cfg_.voxel_leaf_size);
  }
  return fused;
}

GroundSegmentationResult GroundSegmentor::segment(
    const std::vector<Point3D>& world_points, const Pose3D& robot_pose) const {
  GroundSegmentationResult output;

  // 1. 基础距离与高度过滤 + 可选体素下采样
  std::vector<Point3D> filtered;
  filtered.reserve(world_points.size());
  const double r2_min = cfg_.min_range * cfg_.min_range;
  const double r2_max = cfg_.max_range * cfg_.max_range;
  const double z_min = robot_pose.z + cfg_.min_z;
  const double z_max = robot_pose.z + cfg_.max_z;

  for (const auto& p : world_points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    const double dx = p.x - robot_pose.x;
    const double dy = p.y - robot_pose.y;
    const double r2 = dx * dx + dy * dy;
    if (r2 < r2_min || r2 > r2_max || p.z < z_min || p.z > z_max) {
      continue;
    }
    filtered.push_back(p);
  }

  if (cfg_.enable_voxel_downsample && cfg_.voxel_leaf_size > 1.0e-4) {
    filtered = voxelDownsample(filtered, cfg_.voxel_leaf_size);
  }
  if (filtered.empty()) {
    return output;
  }

  // 2. 构建多分辨率 2.5D 网格
  std::unordered_map<CellKey, std::size_t, CellKeyHash> key_to_idx;
  std::vector<GridCell> cells;
  key_to_idx.reserve(filtered.size() / 4 + 16);

  for (std::size_t i = 0; i < filtered.size(); ++i) {
    const auto& p = filtered[i];
    const double dist = std::hypot(p.x - robot_pose.x, p.y - robot_pose.y);
    int band = 2;
    double res = cfg_.far_grid_resolution;
    if (dist <= cfg_.near_band_max_range) {
      band = 0;
      res = cfg_.near_grid_resolution;
    } else if (dist <= cfg_.mid_band_max_range) {
      band = 1;
      res = cfg_.mid_grid_resolution;
    }
    res = std::max(0.05, res);

    const int gx = static_cast<int>(std::floor((p.x - robot_pose.x) / res));
    const int gy = static_cast<int>(std::floor((p.y - robot_pose.y) / res));
    const CellKey key{band, gx, gy};

    auto it = key_to_idx.find(key);
    if (it == key_to_idx.end()) {
      GridCell cell;
      cell.key = key;
      cell.resolution = res;
      cell.min_x = robot_pose.x + static_cast<double>(gx) * res;
      cell.max_x = cell.min_x + res;
      cell.min_y = robot_pose.y + static_cast<double>(gy) * res;
      cell.max_y = cell.min_y + res;
      cell.center_x = 0.5 * (cell.min_x + cell.max_x);
      cell.center_y = 0.5 * (cell.min_y + cell.max_y);
      cell.point_indices.push_back(i);
      cell.min_z = p.z;
      cell.max_z = p.z;
      cell.mean_z = p.z;
      key_to_idx.emplace(key, cells.size());
      cells.push_back(std::move(cell));
    } else {
      auto& cell = cells[it->second];
      cell.point_indices.push_back(i);
      cell.min_z = std::min(cell.min_z, static_cast<double>(p.z));
      cell.max_z = std::max(cell.max_z, static_cast<double>(p.z));
      cell.mean_z += p.z;
    }
  }

  for (auto& c : cells) {
    c.mean_z /= static_cast<double>(c.point_indices.size());
    c.height_range = c.max_z - c.min_z;
  }

  // 构建空间邻接图（因为跨距离分带可能尺寸不同，使用包围盒触碰检测）
  // 先按精细格桶加速邻域检索
  const double bucket_res =
      std::max(0.2, std::min({cfg_.near_grid_resolution, cfg_.mid_grid_resolution,
                              cfg_.far_grid_resolution}));
  std::unordered_map<CellKey, std::vector<std::size_t>, CellKeyHash> buckets;
  for (std::size_t ci = 0; ci < cells.size(); ++ci) {
    const auto& c = cells[ci];
    const int bx0 = static_cast<int>(std::floor((c.min_x - robot_pose.x) / bucket_res));
    const int bx1 = static_cast<int>(std::floor((c.max_x - robot_pose.x) / bucket_res));
    const int by0 = static_cast<int>(std::floor((c.min_y - robot_pose.y) / bucket_res));
    const int by1 = static_cast<int>(std::floor((c.max_y - robot_pose.y) / bucket_res));
    for (int bx = bx0; bx <= bx1; ++bx) {
      for (int by = by0; by <= by1; ++by) {
        buckets[CellKey{0, bx, by}].push_back(ci);
      }
    }
  }

  std::vector<std::vector<std::size_t>> neighbors(cells.size());
  for (std::size_t ci = 0; ci < cells.size(); ++ci) {
    const auto& c = cells[ci];
    const double pad = 0.05;
    const int bx0 = static_cast<int>(std::floor((c.min_x - pad - robot_pose.x) / bucket_res));
    const int bx1 = static_cast<int>(std::floor((c.max_x + pad - robot_pose.x) / bucket_res));
    const int by0 = static_cast<int>(std::floor((c.min_y - pad - robot_pose.y) / bucket_res));
    const int by1 = static_cast<int>(std::floor((c.max_y + pad - robot_pose.y) / bucket_res));
    std::unordered_set<std::size_t> visited_cand;
    for (int bx = bx0; bx <= bx1; ++bx) {
      for (int by = by0; by <= by1; ++by) {
        auto bit = buckets.find(CellKey{0, bx, by});
        if (bit == buckets.end()) {
          continue;
        }
        for (std::size_t cj : bit->second) {
          if (cj == ci || !visited_cand.insert(cj).second) {
            continue;
          }
          if (cellsOverlapOrTouch(c, cells[cj], 0.05)) {
            neighbors[ci].push_back(cj);
          }
        }
      }
    }
  }

  // 3. 分层局部 PCA 平面拟合（clean cell / mixed-like cell + fallback PCA）
  for (auto& c : cells) {
    if (static_cast<int>(c.point_indices.size()) < cfg_.min_points_per_cell) {
      continue;
    }
    if (c.height_range <= cfg_.plane_fit_z_thresh) {
      c.plane = fitPlanePCA(filtered, c.point_indices, cfg_.max_pca_samples,
                            cfg_.max_plane_flatness, cfg_.min_plane_planarity);
    } else {
      c.is_mixed_like = true;
      const auto low_idx = extractLowPercentileIndices(
          filtered, c.point_indices, cfg_.mixed_cell_low_percentile);
      if (static_cast<int>(low_idx.size()) >= cfg_.mixed_cell_min_low_points) {
        const PlaneModel low_plane =
            fitPlanePCA(filtered, low_idx, cfg_.max_pca_samples,
                        cfg_.max_plane_flatness, cfg_.min_plane_planarity);
        if (low_plane.valid &&
            angleWithVerticalDeg(low_plane.normal) <= cfg_.seed_max_angle_deg) {
          c.plane = low_plane;
        }
      }
      if (!c.plane.valid) {
        c.fallback_plane =
            fitPlanePCA(filtered, c.point_indices, cfg_.max_pca_samples,
                        cfg_.max_plane_flatness, cfg_.min_plane_planarity);
        c.plane = c.fallback_plane;
      }
    }
  }

  // 4. 估计车体附近主地面高度与严格种子筛选
  std::vector<std::size_t> init_indices;
  const double seed_r2 = cfg_.seed_search_radius * cfg_.seed_search_radius;
  for (std::size_t i = 0; i < filtered.size(); ++i) {
    const double dx = filtered[i].x - robot_pose.x;
    const double dy = filtered[i].y - robot_pose.y;
    if (dx * dx + dy * dy <= seed_r2) {
      init_indices.push_back(i);
    }
  }
  if (!init_indices.empty()) {
    output.estimated_ground_z = computePercentileZ(
        filtered, init_indices, cfg_.ground_percentile_for_init);
    output.has_estimated_ground_z = true;
  }

  if (output.has_estimated_ground_z) {
    for (auto& c : cells) {
      if (!c.plane.valid) {
        continue;
      }
      if (angleWithVerticalDeg(c.plane.normal) > cfg_.seed_max_angle_deg) {
        continue;
      }
      if (c.height_range > cfg_.seed_local_height_range_thresh) {
        continue;
      }
      if (std::abs(c.plane.centroid.z() - output.estimated_ground_z) >
          cfg_.seed_height_thresh) {
        continue;
      }
      c.is_seed = true;
    }
  }

  // 5. 地面区域生长
  int current_group_id = 0;
  for (std::size_t ci = 0; ci < cells.size(); ++ci) {
    if (!cells[ci].is_seed || cells[ci].group_id != -1) {
      continue;
    }
    const int gid = current_group_id++;
    std::queue<std::size_t> q;
    cells[ci].group_id = gid;
    q.push(ci);

    while (!q.empty()) {
      const std::size_t cur = q.front();
      q.pop();
      const auto& cc = cells[cur];

      for (std::size_t ni : neighbors[cur]) {
        auto& nc = cells[ni];
        if (nc.group_id != -1) {
          continue;
        }
        if (static_cast<int>(nc.point_indices.size()) <
            cfg_.grow_min_neighbor_points) {
          continue;
        }

        // 边界点低分位连续性检查
        const auto b_cur = extractBorderBandPoints(
            filtered, cc, nc, cfg_.border_band_width);
        const auto b_nbr = extractBorderBandPoints(
            filtered, nc, cc, cfg_.border_band_width);
        if (!b_cur.empty() && !b_nbr.empty()) {
          const double z_cur = computePercentileZ(
              filtered, b_cur, cfg_.low_percentile_for_border);
          const double z_nbr = computePercentileZ(
              filtered, b_nbr, cfg_.low_percentile_for_border);
          if (std::abs(z_cur - z_nbr) > cfg_.grow_border_height_diff) {
            continue;
          }
        }

        if (nc.plane.valid && cc.plane.valid) {
          if (angleBetweenNormalsDeg(cc.plane.normal, nc.plane.normal) >
              cfg_.grow_max_angle_deg) {
            continue;
          }
          if (std::abs(cc.plane.centroid.z() - nc.plane.centroid.z()) >
              cfg_.grow_center_height_diff) {
            continue;
          }
        } else if (!cfg_.allow_no_plane_neighbor) {
          continue;
        } else {
          const double nc_low_z = computePercentileZ(
              filtered, nc.point_indices, cfg_.low_percentile_for_border);
          const double cc_z =
              cc.plane.valid ? cc.plane.centroid.z() : cc.mean_z;
          if (std::abs(cc_z - nc_low_z) > cfg_.grow_center_height_diff) {
            continue;
          }
        }

        nc.group_id = gid;
        q.push(ni);
      }
    }
  }

  // 6. 地面分组合并（选择距离机器人最近的组作为主地面组，再合并相邻或跨小缺口满足双向预测的组）
  if (current_group_id > 0) {
    struct GroupStats {
      std::vector<std::size_t> cell_indices;
      Eigen::Vector3d mean_normal = Eigen::Vector3d::Zero();
      double mean_z = 0.0;
      double min_robot_dist = std::numeric_limits<double>::infinity();
      int plane_count = 0;
    };
    std::vector<GroupStats> groups(static_cast<std::size_t>(current_group_id));
    for (std::size_t ci = 0; ci < cells.size(); ++ci) {
      const int gid = cells[ci].group_id;
      if (gid < 0) {
        continue;
      }
      auto& g = groups[static_cast<std::size_t>(gid)];
      g.cell_indices.push_back(ci);
      const double d = std::hypot(cells[ci].center_x - robot_pose.x,
                                  cells[ci].center_y - robot_pose.y);
      g.min_robot_dist = std::min(g.min_robot_dist, d);
      if (cells[ci].plane.valid) {
        g.mean_normal += cells[ci].plane.normal;
        g.mean_z += cells[ci].plane.centroid.z();
        g.plane_count++;
      }
    }

    int main_gid = 0;
    double best_dist = std::numeric_limits<double>::infinity();
    for (int gid = 0; gid < current_group_id; ++gid) {
      auto& g = groups[static_cast<std::size_t>(gid)];
      if (g.plane_count > 0) {
        g.mean_normal.normalize();
        g.mean_z /= static_cast<double>(g.plane_count);
      } else {
        g.mean_normal = Eigen::Vector3d::UnitZ();
      }
      if (g.min_robot_dist < best_dist) {
        best_dist = g.min_robot_dist;
        main_gid = gid;
      }
    }

    std::vector<bool> merged(static_cast<std::size_t>(current_group_id), false);
    merged[static_cast<std::size_t>(main_gid)] = true;
    const auto& main_g = groups[static_cast<std::size_t>(main_gid)];

    for (int gid = 0; gid < current_group_id; ++gid) {
      if (gid == main_gid) {
        continue;
      }
      const auto& og = groups[static_cast<std::size_t>(gid)];
      if (angleBetweenNormalsDeg(main_g.mean_normal, og.mean_normal) >
          cfg_.group_merge_angle_deg) {
        continue;
      }
      if (std::abs(main_g.mean_z - og.mean_z) > cfg_.group_merge_height_diff) {
        continue;
      }

      // 查找两组之间最近一对带有效平面的 cell 做跨缺口双向平面外推检查
      double min_pair_dist = std::numeric_limits<double>::infinity();
      std::size_t best_a = 0;
      std::size_t best_b = 0;
      bool found_pair = false;
      for (std::size_t ca : main_g.cell_indices) {
        if (!cells[ca].plane.valid) {
          continue;
        }
        for (std::size_t cb : og.cell_indices) {
          if (!cells[cb].plane.valid) {
            continue;
          }
          const double d = std::hypot(cells[ca].center_x - cells[cb].center_x,
                                      cells[ca].center_y - cells[cb].center_y);
          if (d < min_pair_dist) {
            min_pair_dist = d;
            best_a = ca;
            best_b = cb;
            found_pair = true;
          }
        }
      }

      if (found_pair && min_pair_dist <= cfg_.gap_tolerance) {
        const auto& pa = cells[best_a].plane;
        const auto& pb = cells[best_b].plane;
        if (angleBetweenNormalsDeg(pa.normal, pb.normal) <=
            cfg_.group_merge_gap_angle_deg) {
          const double err_a = std::abs(
              pa.predictZ(cells[best_b].center_x, cells[best_b].center_y) -
              pb.centroid.z());
          const double err_b = std::abs(
              pb.predictZ(cells[best_a].center_x, cells[best_a].center_y) -
              pa.centroid.z());
          if (std::max(err_a, err_b) <= cfg_.group_gap_max_predict_height_diff) {
            merged[static_cast<std::size_t>(gid)] = true;
          }
        }
      }
    }

    for (auto& c : cells) {
      if (c.group_id >= 0 && merged[static_cast<std::size_t>(c.group_id)]) {
        c.is_ground = true;
        output.ground_cell_count++;
      }
    }
  }

  // 7. Mixed-Cell 三轮空间邻域恢复（1-hop -> 2-hop -> 传播迭代）
  auto tryRecoverMixedCell = [&](std::size_t ci, bool allow_recovered_ref,
                                 bool wide_neighborhood) -> bool {
    auto& c = cells[ci];
    if (c.is_ground || c.has_recovered_plane) {
      return false;
    }
    if (static_cast<int>(c.point_indices.size()) < cfg_.min_points_per_cell ||
        c.height_range < cfg_.mixed_cell_height_range_thresh) {
      return false;
    }

    // 收集邻域参考平面
    std::vector<const PlaneModel*> refs;
    std::unordered_set<std::size_t> ring_set(neighbors[ci].begin(),
                                             neighbors[ci].end());
    if (wide_neighborhood) {
      for (std::size_t ni : neighbors[ci]) {
        ring_set.insert(neighbors[ni].begin(), neighbors[ni].end());
      }
      ring_set.erase(ci);
    }

    for (std::size_t ri : ring_set) {
      const auto& rc = cells[ri];
      if (rc.is_ground && rc.plane.valid) {
        refs.push_back(&rc.plane);
      } else if (allow_recovered_ref && rc.has_recovered_plane &&
                 rc.recovered_plane.valid) {
        refs.push_back(&rc.recovered_plane);
      }
    }
    if (refs.empty()) {
      return false;
    }

    PlaneModel cand;
    const auto low_idx = extractLowPercentileIndices(
        filtered, c.point_indices, cfg_.mixed_cell_low_percentile);
    if (static_cast<int>(low_idx.size()) >= cfg_.mixed_cell_min_low_points) {
      cand = fitPlanePCA(filtered, low_idx, cfg_.max_pca_samples,
                         cfg_.max_plane_flatness, cfg_.min_plane_planarity);
    }
    if (!cand.valid && c.fallback_plane.valid) {
      cand = c.fallback_plane;
    }
    if (!cand.valid) {
      return false;
    }

    // 与参考地面均值比较法向与高度
    Eigen::Vector3d ref_n = Eigen::Vector3d::Zero();
    double ref_z = 0.0;
    for (const auto* r : refs) {
      ref_n += r->normal;
      ref_z += r->centroid.z();
    }
    ref_n.normalize();
    ref_z /= static_cast<double>(refs.size());

    if (angleBetweenNormalsDeg(cand.normal, ref_n) >
            cfg_.mixed_cell_recovered_max_angle_deg ||
        std::abs(cand.centroid.z() - ref_z) >
            cfg_.mixed_cell_recovered_height_diff) {
      return false;
    }

    c.has_recovered_plane = true;
    c.recovered_plane = cand;
    output.recovered_cell_count++;
    return true;
  };

  for (std::size_t ci = 0; ci < cells.size(); ++ci) {
    tryRecoverMixedCell(ci, false, false);
  }
  for (std::size_t ci = 0; ci < cells.size(); ++ci) {
    tryRecoverMixedCell(ci, false, true);
  }
  for (int pass = 0; pass < 4; ++pass) {
    bool changed = false;
    for (std::size_t ci = 0; ci < cells.size(); ++ci) {
      changed |= tryRecoverMixedCell(ci, true, true);
    }
    if (!changed) {
      break;
    }
  }

  // 8. 点级置信度分类
  output.ground_points.reserve(filtered.size() / 2);
  output.non_ground_points.reserve(filtered.size() / 2);

  for (const auto& c : cells) {
    for (std::size_t idx : c.point_indices) {
      const auto& p = filtered[idx];
      double conf = 0.0;
      if (c.has_recovered_plane && c.recovered_plane.valid) {
        const double d = std::abs(c.recovered_plane.signedPointDistance(p));
        const double ratio =
            std::clamp(1.0 - d / cfg_.mixed_cell_point_to_plane_thresh, 0.0, 1.0);
        conf = ratio * ratio;  // 幂函数收紧恢复格子内高处障碍物点
      } else if (c.is_ground) {
        if (c.plane.valid) {
          const double d = std::abs(c.plane.signedPointDistance(p));
          conf = std::clamp(1.0 - d / cfg_.point_to_plane_ground_thresh, 0.0, 1.0);
        } else {
          conf = 0.5;
        }
      }

      if (conf >= cfg_.confidence_thresh) {
        output.ground_points.push_back(p);
      } else {
        output.non_ground_points.push_back(p);
      }
    }
  }

  return output;
}

}  // namespace my_nav
