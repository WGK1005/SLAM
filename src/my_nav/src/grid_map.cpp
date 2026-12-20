#include "my_nav/grid_map.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

namespace my_nav {

namespace {

constexpr float kInfDistSq = 1.0e20f;

/// Felzenszwalb & Huttenlocher 1D 抛物线下包络平方欧氏距离变换（O(N) 复杂度）
void distanceTransform1D(const float* f, int n, float* d, std::vector<int>& v,
                         std::vector<float>& z) {
  int k = 0;
  v[0] = 0;
  z[0] = -std::numeric_limits<float>::infinity();
  z[1] = std::numeric_limits<float>::infinity();

  for (int q = 1; q < n; ++q) {
    float s = 0.0f;
    while (true) {
      const int r = v[k];
      // 计算以 q 和 r 为顶点的两根抛物线交点横坐标
      const float fq = f[q];
      const float fr = f[r];
      s = ((fq + static_cast<float>(q * q)) -
           (fr + static_cast<float>(r * r))) /
          static_cast<float>(2 * q - 2 * r);
      if (s <= z[k]) {
        --k;
        if (k < 0) {
          k = 0;
          break;
        }
      } else {
        break;
      }
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = std::numeric_limits<float>::infinity();
  }

  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < static_cast<float>(q)) {
      ++k;
    }
    const float diff = static_cast<float>(q - v[k]);
    d[q] = diff * diff + f[v[k]];
  }
}

/// 读取 PGM 头部 token，自动跳过 '#' 注释行
bool readNextPGMToken(std::istream& in, std::string& token) {
  token.clear();
  char c = 0;
  while (in.get(c)) {
    if (std::isspace(static_cast<unsigned char>(c))) {
      continue;
    }
    if (c == '#') {
      std::string dummy;
      std::getline(in, dummy);
      continue;
    }
    token.push_back(c);
    while (in.get(c)) {
      if (std::isspace(static_cast<unsigned char>(c))) {
        break;
      }
      if (c == '#') {
        std::string dummy;
        std::getline(in, dummy);
        break;
      }
      token.push_back(c);
    }
    return true;
  }
  return false;
}

}  // namespace

void GridMap::init(int width, int height, double resolution, double origin_x,
                   double origin_y) {
  width_ = std::max(0, width);
  height_ = std::max(0, height);
  resolution_ = resolution > 1.0e-6 ? resolution : 0.05;
  origin_x_ = origin_x;
  origin_y_ = origin_y;

  const std::size_t total = static_cast<std::size_t>(width_) * height_;
  occupancy_.assign(total, 0);
  traversability_.assign(total, 0.0f);
  terrain_.assign(total, TerrainType::FLAT);
  elevation_.assign(total, 0.0f);
  const float init_dist =
      static_cast<float>(std::hypot(width_, height_) * resolution_);
  esdf_.assign(total, init_dist);
  signed_esdf_.assign(total, init_dist);

  has_static_prior_ = false;
  static_occupancy_.clear();
  static_traversability_.clear();
  static_terrain_.clear();
  static_elevation_.clear();
}

bool GridMap::loadFromPGM(const std::string& pgm_path, double resolution,
                          double origin_x, double origin_y,
                          uint8_t occupied_pixel_thresh, bool flip_y) {
  std::ifstream ifs(pgm_path, std::ios::binary);
  if (!ifs.is_open()) {
    return false;
  }

  std::string magic;
  std::string w_str;
  std::string h_str;
  std::string maxval_str;
  if (!readNextPGMToken(ifs, magic) || !readNextPGMToken(ifs, w_str) ||
      !readNextPGMToken(ifs, h_str) || !readNextPGMToken(ifs, maxval_str)) {
    return false;
  }

  if (magic != "P5" && magic != "P2") {
    return false;
  }

  int w = 0;
  int h = 0;
  int maxval = 255;
  try {
    w = std::stoi(w_str);
    h = std::stoi(h_str);
    maxval = std::stoi(maxval_str);
  } catch (...) {
    return false;
  }
  if (w <= 0 || h <= 0 || maxval <= 0) {
    return false;
  }

  init(w, h, resolution, origin_x, origin_y);

  if (magic == "P5") {
    // 紧跟 maxval 后通常有一个空白字节（readNextPGMToken 已消费一个分隔符，这里直接按二进制读取）
    const std::size_t total = static_cast<std::size_t>(w) * h;
    std::vector<uint8_t> raw(total, 255);
    if (maxval <= 255) {
      ifs.read(reinterpret_cast<char*>(raw.data()),
               static_cast<std::streamsize>(total));
      if (ifs.gcount() != static_cast<std::streamsize>(total)) {
        return false;
      }
      for (int row = 0; row < h; ++row) {
        // 标准 Nav2 PGM 第 0 行在图像最上方需垂直翻转；SCU-TDT 约定第 0 行对应 y=0 时设 flip_y=false
        const int gy = flip_y ? (h - 1 - row) : row;
        for (int col = 0; col < w; ++col) {
          const uint8_t px = raw[static_cast<std::size_t>(row) * w + col];
          occupancy_[toIndex(col, gy)] = (px < occupied_pixel_thresh) ? 100 : 0;
        }
      }
    } else {
      // 16-bit P5 PGM
      std::vector<uint8_t> raw16(total * 2, 255);
      ifs.read(reinterpret_cast<char*>(raw16.data()),
               static_cast<std::streamsize>(total * 2));
      if (ifs.gcount() != static_cast<std::streamsize>(total * 2)) {
        return false;
      }
      for (int row = 0; row < h; ++row) {
        const int gy = flip_y ? (h - 1 - row) : row;
        for (int col = 0; col < w; ++col) {
          const std::size_t idx = (static_cast<std::size_t>(row) * w + col) * 2;
          const int px16 = (static_cast<int>(raw16[idx]) << 8) | raw16[idx + 1];
          const int scaled = (px16 * 255) / maxval;
          occupancy_[toIndex(col, gy)] =
              (scaled < static_cast<int>(occupied_pixel_thresh)) ? 100 : 0;
        }
      }
    }
  } else {
    // P2 ASCII PGM
    for (int row = 0; row < h; ++row) {
      const int gy = flip_y ? (h - 1 - row) : row;
      for (int col = 0; col < w; ++col) {
        std::string val_tok;
        if (!readNextPGMToken(ifs, val_tok)) {
          return false;
        }
        int px = 255;
        try {
          px = std::stoi(val_tok);
        } catch (...) {
          return false;
        }
        const int scaled = (maxval == 255) ? px : (px * 255) / maxval;
        occupancy_[toIndex(col, gy)] =
            (scaled < static_cast<int>(occupied_pixel_thresh)) ? 100 : 0;
      }
    }
  }

  computeESDF();
  return true;
}

void GridMap::setOccupied(int gx, int gy, bool occupied) {
  if (!inBounds(gx, gy)) {
    return;
  }
  occupancy_[toIndex(gx, gy)] = occupied ? 100 : 0;
}

void GridMap::setRectOccupied(double x_min, double y_min, double x_max,
                              double y_max, bool occupied) {
  if (width_ <= 0 || height_ <= 0) {
    return;
  }
  const int gx0 = std::max(0, static_cast<int>(std::floor((std::min(x_min, x_max) - origin_x_) / resolution_)));
  const int gx1 = std::min(width_ - 1, static_cast<int>(std::floor((std::max(x_min, x_max) - origin_x_) / resolution_)));
  const int gy0 = std::max(0, static_cast<int>(std::floor((std::min(y_min, y_max) - origin_y_) / resolution_)));
  const int gy1 = std::min(height_ - 1, static_cast<int>(std::floor((std::max(y_min, y_max) - origin_y_) / resolution_)));

  for (int gy = gy0; gy <= gy1; ++gy) {
    for (int gx = gx0; gx <= gx1; ++gx) {
      occupancy_[toIndex(gx, gy)] = occupied ? 100 : 0;
    }
  }
}

void GridMap::setTraversabilityCost(int gx, int gy, float cost) {
  if (!inBounds(gx, gy)) {
    return;
  }
  traversability_[toIndex(gx, gy)] = std::max(0.0f, cost);
}

void GridMap::setTerrainType(int gx, int gy, TerrainType type) {
  if (!inBounds(gx, gy)) {
    return;
  }
  terrain_[toIndex(gx, gy)] = type;
}

TerrainType GridMap::getTerrainType(int gx, int gy) const {
  if (!inBounds(gx, gy) || terrain_.empty()) {
    return TerrainType::UNKNOWN;
  }
  return terrain_[toIndex(gx, gy)];
}

TerrainType GridMap::getTerrainTypeWorld(double wx, double wy) const {
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(wx, wy, gx, gy)) {
    return TerrainType::UNKNOWN;
  }
  return getTerrainType(gx, gy);
}

void GridMap::setElevation(int gx, int gy, float z) {
  if (!inBounds(gx, gy)) {
    return;
  }
  elevation_[toIndex(gx, gy)] = z;
}

float GridMap::getElevation(int gx, int gy) const {
  if (!inBounds(gx, gy) || elevation_.empty()) {
    return 0.0f;
  }
  return elevation_[toIndex(gx, gy)];
}

float GridMap::getElevationWorld(double wx, double wy) const {
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(wx, wy, gx, gy)) {
    return 0.0f;
  }
  return getElevation(gx, gy);
}

void GridMap::saveStaticPrior() {
  static_occupancy_ = occupancy_;
  static_traversability_ = traversability_;
  static_terrain_ = terrain_;
  static_elevation_ = elevation_;
  has_static_prior_ = !occupancy_.empty();
}

void GridMap::restoreStaticPrior() {
  if (!has_static_prior_ || static_occupancy_.size() != occupancy_.size()) {
    return;
  }
  occupancy_ = static_occupancy_;
  traversability_ = static_traversability_;
  terrain_ = static_terrain_;
  elevation_ = static_elevation_;
}

void GridMap::restoreStaticPriorInBox(double x_min, double y_min, double x_max,
                                      double y_max) {
  if (!has_static_prior_ || static_occupancy_.size() != occupancy_.size() ||
      width_ <= 0 || height_ <= 0) {
    return;
  }
  const int gx0 = std::max(0, static_cast<int>(std::floor((std::min(x_min, x_max) - origin_x_) / resolution_)));
  const int gx1 = std::min(width_ - 1, static_cast<int>(std::floor((std::max(x_min, x_max) - origin_x_) / resolution_)));
  const int gy0 = std::max(0, static_cast<int>(std::floor((std::min(y_min, y_max) - origin_y_) / resolution_)));
  const int gy1 = std::min(height_ - 1, static_cast<int>(std::floor((std::max(y_min, y_max) - origin_y_) / resolution_)));

  for (int gy = gy0; gy <= gy1; ++gy) {
    for (int gx = gx0; gx <= gx1; ++gx) {
      const int idx = toIndex(gx, gy);
      occupancy_[idx] = static_occupancy_[idx];
      traversability_[idx] = static_traversability_[idx];
      terrain_[idx] = static_terrain_[idx];
      elevation_[idx] = static_elevation_[idx];
    }
  }
}

void GridMap::updateFromSegmentedPoints(
    const std::vector<Point3D>& ground_points,
    const std::vector<Point3D>& non_ground_points, double sensor_z,
    double min_obstacle_height, double max_obstacle_height,
    int min_points_per_cell) {
  if (width_ <= 0 || height_ <= 0) {
    return;
  }

  const std::size_t total = static_cast<std::size_t>(width_) * height_;
  std::vector<int> ground_counts(total, 0);
  std::vector<int> obstacle_counts(total, 0);

  for (const auto& pt : ground_points) {
    int gx = 0;
    int gy = 0;
    if (worldToGrid(pt.x, pt.y, gx, gy)) {
      ground_counts[toIndex(gx, gy)]++;
    }
  }

  for (const auto& pt : non_ground_points) {
    const double rel_z = static_cast<double>(pt.z) - sensor_z;
    if (rel_z < min_obstacle_height || rel_z > max_obstacle_height) {
      continue;
    }
    int gx = 0;
    int gy = 0;
    if (worldToGrid(pt.x, pt.y, gx, gy)) {
      obstacle_counts[toIndex(gx, gy)]++;
    }
  }

  const int req_obs = std::max(1, min_points_per_cell);
  for (std::size_t i = 0; i < total; ++i) {
    if (obstacle_counts[i] >= req_obs) {
      occupancy_[i] = 100;
    } else if (ground_counts[i] > 0 && obstacle_counts[i] == 0) {
      occupancy_[i] = 0;
    }
  }
}

void GridMap::computeESDF() {
  if (width_ <= 0 || height_ <= 0) {
    return;
  }
  const std::size_t total = static_cast<std::size_t>(width_) * height_;
  bool has_obstacle = false;
  bool has_free = false;
  for (std::size_t i = 0; i < total; ++i) {
    if (occupancy_[i] >= 50) {
      has_obstacle = true;
    } else {
      has_free = true;
    }
  }

  const float max_dist =
      static_cast<float>(std::hypot(width_, height_) * resolution_);
  if (!has_obstacle) {
    esdf_.assign(total, max_dist);
    signed_esdf_.assign(total, max_dist);
    return;
  }
  if (!has_free) {
    esdf_.assign(total, 0.0f);
    signed_esdf_.assign(total, -max_dist);
    return;
  }

  const int max_dim = std::max(width_, height_);
  std::vector<float> tmp(total, kInfDistSq);
  std::vector<float> f_line(static_cast<std::size_t>(max_dim), 0.0f);
  std::vector<float> d_line(static_cast<std::size_t>(max_dim), 0.0f);
  std::vector<int> v(static_cast<std::size_t>(max_dim), 0);
  std::vector<float> z(static_cast<std::size_t>(max_dim) + 1, 0.0f);

  auto runEDT2D = [&](bool seed_occupied, std::vector<float>& out_dist) {
    for (std::size_t i = 0; i < total; ++i) {
      const bool is_occ = (occupancy_[i] >= 50);
      tmp[i] = (is_occ == seed_occupied) ? 0.0f : kInfDistSq;
    }
    for (int gy = 0; gy < height_; ++gy) {
      const float* row_ptr = &tmp[static_cast<std::size_t>(gy) * width_];
      distanceTransform1D(row_ptr, width_, d_line.data(), v, z);
      std::copy(d_line.begin(), d_line.begin() + width_,
                &tmp[static_cast<std::size_t>(gy) * width_]);
    }
    out_dist.resize(total);
    for (int gx = 0; gx < width_; ++gx) {
      for (int gy = 0; gy < height_; ++gy) {
        f_line[gy] = tmp[toIndex(gx, gy)];
      }
      distanceTransform1D(f_line.data(), height_, d_line.data(), v, z);
      for (int gy = 0; gy < height_; ++gy) {
        const float dist_cells = std::sqrt(std::max(0.0f, d_line[gy]));
        out_dist[toIndex(gx, gy)] = dist_cells * static_cast<float>(resolution_);
      }
    }
  };

  // Pass A：以障碍物为种子，得到自由空间到最近障碍的距离（障碍内为 0）
  runEDT2D(true, esdf_);

  // Pass B：以自由格为种子，得到障碍物内部到最近自由格的负距离，构成 Signed ESDF
  std::vector<float> inner_dist;
  runEDT2D(false, inner_dist);
  signed_esdf_.resize(total);
  for (std::size_t i = 0; i < total; ++i) {
    signed_esdf_[i] =
        (occupancy_[i] >= 50) ? -inner_dist[i] : esdf_[i];
  }
}

bool GridMap::inBounds(int gx, int gy) const {
  return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
}

bool GridMap::worldToGrid(double wx, double wy, int& gx, int& gy) const {
  if (width_ <= 0 || height_ <= 0) {
    return false;
  }
  gx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
  gy = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
  return inBounds(gx, gy);
}

Point2D GridMap::gridToWorld(int gx, int gy) const {
  return Point2D{
      origin_x_ + (static_cast<double>(gx) + 0.5) * resolution_,
      origin_y_ + (static_cast<double>(gy) + 0.5) * resolution_,
  };
}

bool GridMap::isOccupied(int gx, int gy) const {
  if (!inBounds(gx, gy)) {
    return true;
  }
  return occupancy_[toIndex(gx, gy)] >= 50;
}

float GridMap::getESDF(int gx, int gy) const {
  if (!inBounds(gx, gy)) {
    return 0.0f;
  }
  return esdf_[toIndex(gx, gy)];
}

float GridMap::getESDFWorld(double wx, double wy) const {
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(wx, wy, gx, gy)) {
    return 0.0f;
  }
  return getESDF(gx, gy);
}

float GridMap::getSignedESDF(int gx, int gy) const {
  if (!inBounds(gx, gy) || signed_esdf_.empty()) {
    return -static_cast<float>(resolution_);
  }
  return signed_esdf_[toIndex(gx, gy)];
}

float GridMap::getSignedESDFWorld(double wx, double wy) const {
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(wx, wy, gx, gy)) {
    return -static_cast<float>(resolution_);
  }
  return getSignedESDF(gx, gy);
}

bool GridMap::getSignedESDFBilinear(double wx, double wy, float& dist) const {
  float gx_dummy = 0.0f;
  float gy_dummy = 0.0f;
  return getESDFWithGrad(wx, wy, dist, gx_dummy, gy_dummy);
}

namespace {

bool sampleFieldBilinearWithGrad(const std::vector<float>& field, int width,
                                int height, double resolution, double origin_x,
                                double origin_y, double wx, double wy,
                                float& val, float& grad_x, float& grad_y) {
  if (width <= 0 || height <= 0 || field.empty() || !std::isfinite(wx) ||
      !std::isfinite(wy)) {
    return false;
  }
  const double max_x = origin_x + static_cast<double>(width) * resolution;
  const double max_y = origin_y + static_cast<double>(height) * resolution;
  if (wx < origin_x || wx >= max_x || wy < origin_y || wy >= max_y) {
    return false;
  }

  double gx = (wx - origin_x) / resolution - 0.5;
  double gy = (wy - origin_y) / resolution - 0.5;

  const float gx_scale =
      (width > 1 && gx >= 0.0 && gx <= static_cast<double>(width - 1)) ? 1.0f
                                                                        : 0.0f;
  const float gy_scale =
      (height > 1 && gy >= 0.0 && gy <= static_cast<double>(height - 1)) ? 1.0f
                                                                         : 0.0f;

  gx = std::clamp(gx, 0.0, static_cast<double>(width - 1));
  gy = std::clamp(gy, 0.0, static_cast<double>(height - 1));

  const int x0 = static_cast<int>(std::floor(gx));
  const int y0 = static_cast<int>(std::floor(gy));
  const int x1 = std::min(x0 + 1, width - 1);
  const int y1 = std::min(y0 + 1, height - 1);
  const float tx = static_cast<float>(gx - x0);
  const float ty = static_cast<float>(gy - y0);
  const float omt_x = 1.0f - tx;
  const float omt_y = 1.0f - ty;

  const auto idx = [width](int x, int y) { return y * width + x; };
  const float d00 = field[idx(x0, y0)];
  const float d10 = field[idx(x1, y0)];
  const float d01 = field[idx(x0, y1)];
  const float d11 = field[idx(x1, y1)];

  val = d00 * omt_x * omt_y + d10 * tx * omt_y + d01 * omt_x * ty +
        d11 * tx * ty;

  const float inv_res = 1.0f / static_cast<float>(resolution);
  grad_x = ((d10 - d00) * omt_y + (d11 - d01) * ty) * inv_res * gx_scale;
  grad_y = ((d01 - d00) * omt_x + (d11 - d10) * tx) * inv_res * gy_scale;
  return true;
}

}  // namespace

bool GridMap::getESDFWithGrad(double wx, double wy, float& dist, float& grad_x,
                              float& grad_y) const {
  return sampleFieldBilinearWithGrad(signed_esdf_, width_, height_, resolution_,
                                     origin_x_, origin_y_, wx, wy, dist, grad_x,
                                     grad_y);
}

float GridMap::getTraversability(int gx, int gy) const {
  if (!inBounds(gx, gy)) {
    return 1.0e6f;
  }
  return traversability_[toIndex(gx, gy)];
}

float GridMap::getTraversabilityWorld(double wx, double wy) const {
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(wx, wy, gx, gy)) {
    return 1.0e6f;
  }
  return getTraversability(gx, gy);
}

bool GridMap::getTraversabilityWithGrad(double wx, double wy, float& trav,
                                        float& grad_x, float& grad_y) const {
  return sampleFieldBilinearWithGrad(traversability_, width_, height_,
                                     resolution_, origin_x_, origin_y_, wx, wy,
                                     trav, grad_x, grad_y);
}

bool GridMap::isFreeForRobot(int gx, int gy, float robot_radius) const {
  if (!inBounds(gx, gy)) {
    return false;
  }
  if (isOccupied(gx, gy)) {
    return false;
  }
  return getESDF(gx, gy) >= robot_radius;
}

}  // namespace my_nav
