#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "my_nav/types.hpp"

namespace my_nav {

/**
 * @brief 规划器统一使用的 2D/2.5D 栅格地图容器
 *
 * 里程碑 1 使用二值占据栅格 + 精确欧氏距离场（ESDF）；
 * 同时预留 traversability_ 代价层，方便里程碑 2 直接注入高程图/滚动子图的坡度与阶差代价。
 */
class GridMap {
 public:
  GridMap() = default;

  /// 初始化指定尺寸的空白自由栅格地图
  void init(int width, int height, double resolution, double origin_x,
            double origin_y);

  /// 从 PGM 文件（支持 P5 二进制和 P2 ASCII）加载静态地图并计算 ESDF
  bool loadFromPGM(const std::string& pgm_path, double resolution,
                   double origin_x, double origin_y,
                   uint8_t occupied_pixel_thresh = 200,
                   bool flip_y = true);

  /// 设置单个栅格占据状态（注意：批量修改完后需手动调用 computeESDF()）
  void setOccupied(int gx, int gy, bool occupied);

  /// 在世界坐标矩形框内批量设置障碍物或清除障碍物
  void setRectOccupied(double x_min, double y_min, double x_max, double y_max,
                       bool occupied);

  /// 预留给里程碑 2：写入局部可通行性附加代价（>= 0，0 表示平地无额外代价）
  void setTraversabilityCost(int gx, int gy, float cost);

  /// 设置/查询地形类别与高程层
  void setTerrainType(int gx, int gy, TerrainType type);
  TerrainType getTerrainType(int gx, int gy) const;
  TerrainType getTerrainTypeWorld(double wx, double wy) const;

  void setElevation(int gx, int gy, float z);
  float getElevation(int gx, int gy) const;
  float getElevationWorld(double wx, double wy) const;

  /// 静态先验底图快照与恢复（用于赛场局部动态覆写）
  void saveStaticPrior();
  bool hasStaticPrior() const { return has_static_prior_; }
  void restoreStaticPrior();
  void restoreStaticPriorInBox(double x_min, double y_min, double x_max,
                               double y_max);

  /// 基于当前 occupancy_ 计算全图精确 O(W*H) 欧氏距离场（无符号 + 有符号，单位：米）
  void computeESDF();

  /**
   * @brief 使用分割后的地面点云与非地面点云增量更新局部占据状态（默认需手动调用 computeESDF()）
   * @param ground_points 地面点云（世界坐标）
   * @param non_ground_points 非地面点云（世界坐标）
   * @param sensor_z 传感器或地面基准高度，用于配合 min/max_obstacle_height 过滤地面残余与限高上方物体
   * @param min_obstacle_height 最小有效障碍物高度（米）
   * @param max_obstacle_height 最大有效障碍物高度（米，超过则视为上方无碰撞物体如天花板）
   * @param min_points_per_cell 判定为占据所需的最小非地面点数
   */
  void updateFromSegmentedPoints(const std::vector<Point3D>& ground_points,
                                 const std::vector<Point3D>& non_ground_points,
                                 double sensor_z = 0.0,
                                 double min_obstacle_height = 0.04,
                                 double max_obstacle_height = 2.0,
                                 int min_points_per_cell = 2);

  // --- 坐标与索引查询 ---
  bool inBounds(int gx, int gy) const;
  bool worldToGrid(double wx, double wy, int& gx, int& gy) const;
  Point2D gridToWorld(int gx, int gy) const;

  bool isOccupied(int gx, int gy) const;
  float getESDF(int gx, int gy) const;
  float getESDFWorld(double wx, double wy) const;
  float getSignedESDF(int gx, int gy) const;
  float getSignedESDFWorld(double wx, double wy) const;

  /// 双线性插值查询连续世界坐标的有符号 ESDF 距离；越界返回 false
  bool getSignedESDFBilinear(double wx, double wy, float& dist) const;

  /// 双线性插值查询连续世界坐标的有符号 ESDF 距离与解析梯度；越界返回 false
  bool getESDFWithGrad(double wx, double wy, float& dist, float& grad_x,
                       float& grad_y) const;

  float getTraversability(int gx, int gy) const;
  float getTraversabilityWorld(double wx, double wy) const;

  /// 双线性插值查询连续世界坐标的可通行代价与解析梯度；越界返回 false
  bool getTraversabilityWithGrad(double wx, double wy, float& trav,
                                 float& grad_x, float& grad_y) const;

  /// 判断对给定半径的机器人而言该栅格是否安全无碰撞（esdf >= robot_radius）
  bool isFreeForRobot(int gx, int gy, float robot_radius) const;

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return resolution_; }
  double originX() const { return origin_x_; }
  double originY() const { return origin_y_; }

  const std::vector<uint8_t>& occupancyData() const { return occupancy_; }
  const std::vector<float>& esdfData() const { return esdf_; }
  const std::vector<float>& signedEsdfData() const { return signed_esdf_; }

 private:
  int toIndex(int gx, int gy) const { return gy * width_ + gx; }

  int width_ = 0;
  int height_ = 0;
  double resolution_ = 0.05;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;

  std::vector<uint8_t> occupancy_;      ///< 0 = 自由，100 = 占据
  std::vector<float> traversability_;   ///< 附加可通行性代价（里程碑 2 注入）
  std::vector<TerrainType> terrain_;    ///< 地形类别
  std::vector<float> elevation_;        ///< 地面高程（米）
  std::vector<float> esdf_;             ///< 到最近障碍物的无符号欧氏距离（米）
  std::vector<float> signed_esdf_;      ///< 有符号欧氏距离（障碍外为正，障碍内为负，米）

  bool has_static_prior_ = false;
  std::vector<uint8_t> static_occupancy_;
  std::vector<float> static_traversability_;
  std::vector<TerrainType> static_terrain_;
  std::vector<float> static_elevation_;
};

}  // namespace my_nav
