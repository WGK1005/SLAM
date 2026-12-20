#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#ifdef MY_NAV_HAS_GRID_MAP
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#endif

#include "my_nav/nav_engine.hpp"
#include "my_nav/stages/stage_manager.hpp"

namespace {

double quatToYaw(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

bool parseStageMode(const std::string& name, my_nav::StageMode& out) {
  if (name == "FLAT_TRANSIT") {
    out = my_nav::StageMode::FLAT_TRANSIT;
  } else if (name == "SLALOM") {
    out = my_nav::StageMode::SLALOM;
  } else if (name == "TASK_ARENA") {
    out = my_nav::StageMode::TASK_ARENA;
  } else if (name == "STAIR_SLOPE") {
    out = my_nav::StageMode::STAIR_SLOPE;
  } else if (name == "TIRES") {
    out = my_nav::StageMode::TIRES;
  } else if (name == "BRICK_BARK_PIT") {
    out = my_nav::StageMode::BRICK_BARK_PIT;
  } else if (name == "STEPPING_STONES") {
    out = my_nav::StageMode::STEPPING_STONES;
  } else if (name == "SINGLE_BRIDGE") {
    out = my_nav::StageMode::SINGLE_BRIDGE;
  } else if (name == "LOW_FRAME") {
    out = my_nav::StageMode::LOW_FRAME;
  } else if (name == "HIGH_WALL") {
    out = my_nav::StageMode::HIGH_WALL;
  } else if (name == "GAP_JUMP") {
    out = my_nav::StageMode::GAP_JUMP;
  } else {
    return false;
  }
  return true;
}

const char* recoveryLevelToString(my_nav::RecoveryLevel level) {
  switch (level) {
    case my_nav::RecoveryLevel::NONE:
      return "NONE";
    case my_nav::RecoveryLevel::CLEAR_AND_WAIT:
      return "CLEAR_AND_WAIT";
    case my_nav::RecoveryLevel::ESDF_ESCAPE:
      return "ESDF_ESCAPE";
    case my_nav::RecoveryLevel::BACKTRACK:
      return "BACKTRACK";
    case my_nav::RecoveryLevel::SPIN_RESCAN:
      return "SPIN_RESCAN";
  }
  return "UNKNOWN";
}

nav_msgs::msg::Path toRosPath(const std::vector<my_nav::Point2D>& pts,
                              const std::string& frame_id,
                              const rclcpp::Time& stamp) {
  nav_msgs::msg::Path msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.poses.reserve(pts.size());
  for (const auto& pt : pts) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = msg.header;
    ps.pose.position.x = pt.x;
    ps.pose.position.y = pt.y;
    ps.pose.orientation.w = 1.0;
    msg.poses.push_back(ps);
  }
  return msg;
}

nav_msgs::msg::Path localPathToRosPath(
    const std::vector<my_nav::LocalPathPoint>& pts, const std::string& frame_id,
    const rclcpp::Time& stamp) {
  nav_msgs::msg::Path msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.poses.reserve(pts.size());
  for (const auto& pt : pts) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = msg.header;
    ps.pose.position.x = pt.x;
    ps.pose.position.y = pt.y;
    ps.pose.position.z = pt.z;
    ps.pose.orientation.z = std::sin(0.5 * pt.yaw);
    ps.pose.orientation.w = std::cos(0.5 * pt.yaw);
    msg.poses.push_back(ps);
  }
  return msg;
}

nav_msgs::msg::Path posesToRosPath(const std::vector<my_nav::Pose2D>& poses,
                                   const std::string& frame_id,
                                   const rclcpp::Time& stamp) {
  nav_msgs::msg::Path msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.poses.reserve(poses.size());
  for (const auto& p : poses) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = msg.header;
    ps.pose.position.x = p.x;
    ps.pose.position.y = p.y;
    ps.pose.orientation.z = std::sin(0.5 * p.yaw);
    ps.pose.orientation.w = std::cos(0.5 * p.yaw);
    msg.poses.push_back(ps);
  }
  return msg;
}

geometry_msgs::msg::PoseStamped pose2dToStamped(const my_nav::Pose2D& p,
                                                const std::string& frame_id,
                                                const rclcpp::Time& stamp) {
  geometry_msgs::msg::PoseStamped ps;
  ps.header.frame_id = frame_id;
  ps.header.stamp = stamp;
  ps.pose.position.x = p.x;
  ps.pose.position.y = p.y;
  ps.pose.orientation.z = std::sin(0.5 * p.yaw);
  ps.pose.orientation.w = std::cos(0.5 * p.yaw);
  return ps;
}

sensor_msgs::msg::PointCloud2 toRosCloud(const std::vector<my_nav::Point3D>& pts,
                                         const std::string& frame_id,
                                         const rclcpp::Time& stamp) {
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(pts.size());
  msg.is_bigendian = false;
  msg.is_dense = true;

  sensor_msgs::PointCloud2Modifier mod(msg);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(pts.size());

  sensor_msgs::PointCloud2Iterator<float> ix(msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iy(msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iz(msg, "z");
  for (const auto& p : pts) {
    *ix = p.x;
    *iy = p.y;
    *iz = p.z;
    ++ix;
    ++iy;
    ++iz;
  }
  return msg;
}

#ifdef MY_NAV_HAS_GRID_MAP
bool gridMapMsgToElevationGrid(const grid_map_msgs::msg::GridMap& msg,
                               const std::string& layer_name,
                               my_nav::ElevationGrid& out) {
  grid_map::GridMap gm;
  if (!grid_map::GridMapRosConverter::fromMessage(msg, gm)) {
    return false;
  }
  if (!gm.exists(layer_name)) {
    return false;
  }
  const double res = gm.getResolution();
  const auto len = gm.getLength();
  const auto center = gm.getPosition();
  if (res <= 1.0e-5 || len.x() <= 0.0 || len.y() <= 0.0) {
    return false;
  }

  out.resolution = res;
  out.width = std::max(1, static_cast<int>(std::llround(len.x() / res)));
  out.height = std::max(1, static_cast<int>(std::llround(len.y() / res)));
  out.origin_x = center.x() - 0.5 * static_cast<double>(out.width) * res;
  out.origin_y = center.y() - 0.5 * static_cast<double>(out.height) * res;

  const std::size_t total =
      static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height);
  out.elevation.assign(total, std::numeric_limits<float>::quiet_NaN());
  out.validity.assign(total, 0);

  const bool has_validity = gm.exists("validity");
  for (grid_map::GridMapIterator it(gm); !it.isPastEnd(); ++it) {
    const float z = gm.at(layer_name, *it);
    if (!std::isfinite(z)) {
      continue;
    }
    grid_map::Position pos;
    gm.getPosition(*it, pos);
    int gx = 0;
    int gy = 0;
    if (!out.worldToGrid(pos.x(), pos.y(), gx, gy)) {
      continue;
    }
    uint8_t valid_flag = 2;
    if (has_validity) {
      const float vf = gm.at("validity", *it);
      if (std::isfinite(vf)) {
        const int vi = static_cast<int>(std::lround(vf));
        if (vi <= 0) {
          continue;
        }
        valid_flag = static_cast<uint8_t>(std::clamp(vi, 1, 2));
      }
    }
    const int idx = out.toIndex(gx, gy);
    out.elevation[static_cast<std::size_t>(idx)] = z;
    out.validity[static_cast<std::size_t>(idx)] = valid_flag;
  }
  return true;
}
#endif

}  // namespace

class MyNavNode : public rclcpp::Node {
 public:
  MyNavNode() : Node("my_nav_node") {
    declareAllParameters();

    my_nav::NavConfig cfg = loadBaseNavConfig();
    engine_.setConfig(cfg);

    map_frame_ = this->get_parameter("map_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    elevation_layer_ = this->get_parameter("elevation_layer").as_string();
    enable_auto_stage_switch_ =
        this->get_parameter("enable_auto_stage_switch").as_bool();

    // 1. 初始化静态先验地图（PGM 或空白自由栅格）
    const std::string pgm_path =
        this->get_parameter("pgm_map_path").as_string();
    const double resolution = this->get_parameter("resolution").as_double();
    const double origin_x = this->get_parameter("origin_x").as_double();
    const double origin_y = this->get_parameter("origin_y").as_double();
    const bool pgm_flip_y = this->get_parameter("pgm_flip_y").as_bool();

    if (pgm_path.empty()) {
      const int map_w = this->get_parameter("map_width").as_int();
      const int map_h = this->get_parameter("map_height").as_int();
      engine_.map().init(map_w, map_h, resolution, origin_x, origin_y);
      RCLCPP_INFO(this->get_logger(),
                  "未指定 PGM 地图，已初始化空白先验图: %dx%d @ %.3fm",
                  engine_.map().width(), engine_.map().height(), resolution);
    } else if (!engine_.map().loadFromPGM(pgm_path, resolution, origin_x,
                                          origin_y, 200, pgm_flip_y)) {
      RCLCPP_ERROR(this->get_logger(), "加载 PGM 地图失败: %s，回退空白地图",
                   pgm_path.c_str());
      engine_.map().init(this->get_parameter("map_width").as_int(),
                         this->get_parameter("map_height").as_int(), resolution,
                         origin_x, origin_y);
    } else {
      RCLCPP_INFO(this->get_logger(),
                  "PGM 先验图加载完成: %s (%dx%d @ %.3fm, flip_y=%s)",
                  pgm_path.c_str(), engine_.map().width(),
                  engine_.map().height(), engine_.map().resolution(),
                  pgm_flip_y ? "true" : "false");
    }

    // 2. 初始化 StageManager 并注册 RC2027 关卡区域（长边虚拟挡墙写入先验底图）
    my_nav::StageMode def_mode = my_nav::StageMode::FLAT_TRANSIT;
    const std::string def_mode_str =
        this->get_parameter("default_stage_mode").as_string();
    if (!parseStageMode(def_mode_str, def_mode)) {
      RCLCPP_WARN(this->get_logger(),
                  "未知 default_stage_mode=%s，使用 FLAT_TRANSIT",
                  def_mode_str.c_str());
    }
    stage_manager_ = my_nav::StageManager(cfg, def_mode);
    loadStageZonesFromParams();

    // 将长边虚拟挡墙（轮胎阵/砖木坑/单木桥）烧录到静态先验底图，再保存先验快照
    for (const auto& z : stage_manager_.zones()) {
      if (z.enforce_short_edge_walls) {
        my_nav::StageManager::applyZoneSideWalls(z, engine_.map(), 0.06, false);
      }
    }
    engine_.map().computeESDF();
    engine_.map().saveStaticPrior();
    stage_manager_.applyMode(def_mode, engine_);

    // 3. 创建发布器（规划可视化 + 运控综合接口）
    auto latched_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    pub_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/my_nav/map", latched_qos);
    pub_trav_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/my_nav/traversability_map", latched_qos);
    pub_zone_markers_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/my_nav/stage_zones_markers", latched_qos);

    pub_raw_path_ =
        this->create_publisher<nav_msgs::msg::Path>("/my_nav/raw_path", 10);
    pub_simp_path_ = this->create_publisher<nav_msgs::msg::Path>(
        "/my_nav/simplified_path", 10);
    pub_opt_path_ = this->create_publisher<nav_msgs::msg::Path>(
        "/my_nav/optimized_path", 10);
    pub_pred_path_ = this->create_publisher<nav_msgs::msg::Path>(
        "/my_nav/mppi_predicted_path", 10);

    // 运控下游接口
    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>(
        this->get_parameter("cmd_vel_topic").as_string(), 10);
    pub_local_path_map_ = this->create_publisher<nav_msgs::msg::Path>(
        "/my_nav/local_path_map", 10);
    pub_local_path_base_ = this->create_publisher<nav_msgs::msg::Path>(
        "/my_nav/local_path_base", 10);
    pub_lookahead_base_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/my_nav/lookahead_goal_base", 10);
    pub_gait_hint_ = this->create_publisher<std_msgs::msg::String>(
        "/my_nav/gait_hint", latched_qos);
    pub_stage_mode_ = this->create_publisher<std_msgs::msg::String>(
        "/my_nav/stage_mode", latched_qos);
    pub_nav_state_ = this->create_publisher<std_msgs::msg::String>(
        "/my_nav/nav_state", 10);
    pub_special_skill_ = this->create_publisher<std_msgs::msg::String>(
        "/my_nav/special_skill_trigger", 10);

    publishMapAndTraversability();
    publishStageZoneMarkers();
    publishStageAndGaitState();

    // 4. 创建订阅器
    const bool odom_be =
        this->get_parameter("odom_qos_best_effort").as_bool();
    auto odom_qos = odom_be ? rclcpp::SensorDataQoS() : rclcpp::QoS(20);
    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        this->get_parameter("odom_topic").as_string(), odom_qos,
        std::bind(&MyNavNode::onOdometry, this, std::placeholders::_1));

    sub_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        this->get_parameter("goal_topic").as_string(), 10,
        std::bind(&MyNavNode::onGoalPose, this, std::placeholders::_1));

    sub_set_stage_ = this->create_subscription<std_msgs::msg::String>(
        "/my_nav/set_stage_mode", 10,
        std::bind(&MyNavNode::onSetStageMode, this, std::placeholders::_1));

    sub_cancel_ = this->create_subscription<std_msgs::msg::Empty>(
        "/my_nav/cancel", 10,
        std::bind(&MyNavNode::onCancel, this, std::placeholders::_1));

    if (this->get_parameter("enable_elevation_update").as_bool()) {
#ifdef MY_NAV_HAS_GRID_MAP
      const std::string elev_topic =
          this->get_parameter("elevation_topic").as_string();
      sub_grid_map_ = this->create_subscription<grid_map_msgs::msg::GridMap>(
          elev_topic, rclcpp::QoS(2).reliable(),
          std::bind(&MyNavNode::onElevationGridMap, this,
                    std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(),
                  "已开启 2.5D 高程图融合订阅: %s (layer=%s)",
                  elev_topic.c_str(), elevation_layer_.c_str());
#else
      RCLCPP_WARN(this->get_logger(),
                  "enable_elevation_update=true 但编译期未检测到 grid_map_ros，"
                  "已跳过高程图订阅");
#endif
    }

    if (this->get_parameter("enable_pointcloud_update").as_bool()) {
      pub_ground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/my_nav/ground_points", 5);
      pub_non_ground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/my_nav/non_ground_points", 5);
      sub_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          this->get_parameter("cloud_topic").as_string(),
          rclcpp::SensorDataQoS(),
          std::bind(&MyNavNode::onPointCloud, this, std::placeholders::_1));
    }

    // 5. 控制主循环定时器（默认 20Hz）
    const double ctrl_hz =
        std::max(2.0, this->get_parameter("control_hz").as_double());
    const auto period_ms =
        std::chrono::milliseconds(static_cast<int>(std::lround(1000.0 / ctrl_hz)));
    timer_ctrl_ = this->create_wall_timer(
        period_ms, std::bind(&MyNavNode::onControlTimer, this));

    RCLCPP_INFO(this->get_logger(),
                "my_nav_node 就绪 | ctrl=%.1fHz | tracker=%s | omni=%s | "
                "stage_zones=%zu | auto_switch=%s",
                ctrl_hz,
                cfg.tracker_type == my_nav::TrackerType::MPPI ? "mppi"
                                                              : "pure_pursuit",
                cfg.mppi.omni_mode ? "true" : "false",
                stage_manager_.zones().size(),
                enable_auto_stage_switch_ ? "true" : "false");
  }

 private:
  void declareAllParameters() {
    // 地图与坐标系
    this->declare_parameter<std::string>("pgm_map_path", "");
    this->declare_parameter<bool>("pgm_flip_y", true);
    this->declare_parameter<int>("map_width", 280);
    this->declare_parameter<int>("map_height", 120);
    this->declare_parameter<double>("resolution", 0.05);
    this->declare_parameter<double>("origin_x", 0.0);
    this->declare_parameter<double>("origin_y", 0.0);
    this->declare_parameter<std::string>("map_frame", "map");
    this->declare_parameter<std::string>("base_frame", "base_link");

    // 话题与频率
    this->declare_parameter<std::string>("odom_topic", "/Odometry");
    this->declare_parameter<bool>("odom_qos_best_effort", false);
    this->declare_parameter<std::string>("goal_topic", "/goal_pose");
    this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    this->declare_parameter<double>("control_hz", 20.0);

    // 2.5D 高程图与点云更新
    this->declare_parameter<bool>("enable_elevation_update", true);
    this->declare_parameter<std::string>("elevation_topic",
                                         "/stair_elevation/grid_map");
    this->declare_parameter<std::string>("elevation_layer", "elevation");
    this->declare_parameter<bool>("enable_pointcloud_update", false);
    this->declare_parameter<std::string>("cloud_topic", "/cloud_registered");
    this->declare_parameter<double>("crop_max_z", 2.0);
    this->declare_parameter<double>("min_obstacle_height", 0.04);
    this->declare_parameter<double>("max_obstacle_height", 2.0);

    // 规划与控制核心参数
    this->declare_parameter<double>("robot_radius", 0.25);
    this->declare_parameter<double>("lookahead_dist", 0.60);
    this->declare_parameter<double>("max_vx", 0.85);
    this->declare_parameter<double>("max_vy", 0.50);
    this->declare_parameter<double>("max_wz", 1.50);
    this->declare_parameter<bool>("omni_mode", true);
    this->declare_parameter<std::string>("tracker_type", "mppi");
    this->declare_parameter<bool>("enable_path_optimizer", true);
    this->declare_parameter<bool>("enable_dynamic_replan", true);
    this->declare_parameter<double>("replan_check_horizon", 3.0);
    this->declare_parameter<double>("local_path_horizon", 2.0);
    this->declare_parameter<double>("lookahead_goal_dist", 0.80);

    this->declare_parameter<double>("planner.pf_weight", 0.65);
    this->declare_parameter<double>("planner.trav_weight", 1.00);
    this->declare_parameter<double>("optimizer.obstacle_dist", 0.45);
    this->declare_parameter<double>("optimizer.lambda_smooth", 1.0);
    this->declare_parameter<double>("optimizer.lambda_distance", 5.0);
    this->declare_parameter<double>("mppi.traversability_weight", 1.5);
    this->declare_parameter<double>("mppi.stair_max_vx", 0.35);
    this->declare_parameter<double>("mppi.stair_max_vy", 0.15);

    // 高程分析参数
    this->declare_parameter<double>("elevation_costmap.h_flat", 0.05);
    this->declare_parameter<double>("elevation_costmap.h_max", 0.24);
    this->declare_parameter<double>("elevation_costmap.max_slope_rad", 0.56);
    this->declare_parameter<bool>("elevation_costmap.enable_hole_fill", true);
    this->declare_parameter<bool>("elevation_costmap.enable_despike_lethal",
                                  true);

    // 卡死自救参数
    this->declare_parameter<bool>("recovery.enabled", true);
    this->declare_parameter<double>("recovery.stuck_timeout_s", 2.0);
    this->declare_parameter<double>("recovery.escape_speed", 0.18);
    this->declare_parameter<double>("recovery.backtrack_dist", 0.35);

    // 分关卡调度参数
    this->declare_parameter<std::string>("default_stage_mode", "FLAT_TRANSIT");
    this->declare_parameter<bool>("enable_auto_stage_switch", true);
    this->declare_parameter<std::vector<std::string>>(
        "stage_zone_names", std::vector<std::string>{});
  }

  my_nav::NavConfig loadBaseNavConfig() {
    my_nav::NavConfig cfg;
    const double radius = this->get_parameter("robot_radius").as_double();
    const double max_vx = this->get_parameter("max_vx").as_double();
    const double max_vy = this->get_parameter("max_vy").as_double();
    const double max_wz = this->get_parameter("max_wz").as_double();
    const bool omni_mode = this->get_parameter("omni_mode").as_bool();

    cfg.planner.robot_radius = static_cast<float>(radius);
    cfg.planner.pf_weight =
        static_cast<float>(this->get_parameter("planner.pf_weight").as_double());
    cfg.planner.trav_weight = static_cast<float>(
        this->get_parameter("planner.trav_weight").as_double());

    cfg.tracker.lookahead_dist =
        this->get_parameter("lookahead_dist").as_double();
    cfg.tracker.max_vx = max_vx;
    cfg.tracker.max_vy = max_vy;
    cfg.tracker.max_wz = max_wz;
    cfg.tracker.omni_mode = omni_mode;

    cfg.mppi.robot_radius = radius;
    cfg.mppi.max_vx = max_vx;
    cfg.mppi.max_vy = max_vy;
    cfg.mppi.max_wz = max_wz;
    cfg.mppi.omni_mode = omni_mode;
    cfg.mppi.traversability_weight =
        this->get_parameter("mppi.traversability_weight").as_double();
    cfg.mppi.stair_max_vx =
        this->get_parameter("mppi.stair_max_vx").as_double();
    cfg.mppi.stair_max_vy =
        this->get_parameter("mppi.stair_max_vy").as_double();

    cfg.enable_path_optimizer =
        this->get_parameter("enable_path_optimizer").as_bool();
    cfg.enable_dynamic_replan =
        this->get_parameter("enable_dynamic_replan").as_bool();
    cfg.replan_check_horizon =
        this->get_parameter("replan_check_horizon").as_double();
    cfg.local_path_horizon =
        this->get_parameter("local_path_horizon").as_double();
    cfg.lookahead_goal_dist =
        this->get_parameter("lookahead_goal_dist").as_double();

    cfg.optimizer.obstacle_dist =
        this->get_parameter("optimizer.obstacle_dist").as_double();
    cfg.optimizer.lambda_smooth =
        this->get_parameter("optimizer.lambda_smooth").as_double();
    cfg.optimizer.lambda_distance =
        this->get_parameter("optimizer.lambda_distance").as_double();

    cfg.elevation_costmap.h_flat = static_cast<float>(
        this->get_parameter("elevation_costmap.h_flat").as_double());
    cfg.elevation_costmap.h_max = static_cast<float>(
        this->get_parameter("elevation_costmap.h_max").as_double());
    cfg.elevation_costmap.max_slope_rad = static_cast<float>(
        this->get_parameter("elevation_costmap.max_slope_rad").as_double());
    cfg.elevation_costmap.enable_hole_fill =
        this->get_parameter("elevation_costmap.enable_hole_fill").as_bool();
    cfg.elevation_costmap.enable_despike_lethal =
        this->get_parameter("elevation_costmap.enable_despike_lethal")
            .as_bool();

    cfg.recovery.enabled = this->get_parameter("recovery.enabled").as_bool();
    cfg.recovery.stuck_timeout_s =
        this->get_parameter("recovery.stuck_timeout_s").as_double();
    cfg.recovery.escape_speed =
        this->get_parameter("recovery.escape_speed").as_double();
    cfg.recovery.backtrack_dist =
        this->get_parameter("recovery.backtrack_dist").as_double();

    cfg.cloud_preprocess.crop_max_z =
        this->get_parameter("crop_max_z").as_double();
    cfg.ground_segmentor.max_z = cfg.cloud_preprocess.crop_max_z;
    cfg.min_obstacle_height =
        this->get_parameter("min_obstacle_height").as_double();
    cfg.max_obstacle_height =
        this->get_parameter("max_obstacle_height").as_double();

    const std::string tracker_str =
        this->get_parameter("tracker_type").as_string();
    cfg.tracker_type = (tracker_str == "mppi") ? my_nav::TrackerType::MPPI
                                               : my_nav::TrackerType::PURE_PURSUIT;
    return cfg;
  }

  void loadStageZonesFromParams() {
    const auto names =
        this->get_parameter("stage_zone_names").as_string_array();
    for (const auto& name : names) {
      const std::string pfx = "stage_zones." + name + ".";
      const std::string mode_str =
          this->declare_parameter<std::string>(pfx + "mode", "FLAT_TRANSIT");
      my_nav::StageMode mode = my_nav::StageMode::FLAT_TRANSIT;
      if (!parseStageMode(mode_str, mode)) {
        RCLCPP_WARN(this->get_logger(), "跳过未知关卡区域 %s (mode=%s)",
                    name.c_str(), mode_str.c_str());
        continue;
      }
      my_nav::StageZone z;
      z.name = name;
      z.mode = mode;
      z.x_min = this->declare_parameter<double>(pfx + "x_min", 0.0);
      z.y_min = this->declare_parameter<double>(pfx + "y_min", 0.0);
      z.x_max = this->declare_parameter<double>(pfx + "x_max", 0.0);
      z.y_max = this->declare_parameter<double>(pfx + "y_max", 0.0);
      z.long_axis_is_x =
          this->declare_parameter<bool>(pfx + "long_axis_is_x", true);
      z.enforce_short_edge_walls =
          this->declare_parameter<bool>(pfx + "enforce_short_edge_walls", false);
      stage_manager_.addZone(z);
      RCLCPP_INFO(this->get_logger(),
                  "注册关卡区域 [%s] -> %s | [%.2f,%.2f]-[%.2f,%.2f] | side_walls=%s",
                  z.name.c_str(), my_nav::stageModeToString(z.mode), z.x_min,
                  z.y_min, z.x_max, z.y_max,
                  z.enforce_short_edge_walls ? "true" : "false");
    }
  }

  void publishMapAndTraversability() {
    const auto& gm = engine_.map();
    if (gm.width() <= 0 || gm.height() <= 0) {
      return;
    }
    const auto stamp = this->now();

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = map_frame_;
    grid.header.stamp = stamp;
    grid.info.resolution = static_cast<float>(gm.resolution());
    grid.info.width = static_cast<uint32_t>(gm.width());
    grid.info.height = static_cast<uint32_t>(gm.height());
    grid.info.origin.position.x = gm.originX();
    grid.info.origin.position.y = gm.originY();
    grid.info.origin.orientation.w = 1.0;

    const std::size_t total = gm.occupancyData().size();
    grid.data.resize(total);
    for (std::size_t i = 0; i < total; ++i) {
      grid.data[i] = static_cast<int8_t>(gm.occupancyData()[i]);
    }
    pub_map_->publish(grid);

    // 2.5D 可通行软代价图（0=平地, 1..99=斜坡/台阶/复杂区, 100=致命, -1=未知）
    nav_msgs::msg::OccupancyGrid trav_grid = grid;
    for (int gy = 0; gy < gm.height(); ++gy) {
      for (int gx = 0; gx < gm.width(); ++gx) {
        const std::size_t idx =
            static_cast<std::size_t>(gy) * static_cast<std::size_t>(gm.width()) +
            static_cast<std::size_t>(gx);
        const auto tt = gm.getTerrainType(gx, gy);
        if (tt == my_nav::TerrainType::UNKNOWN) {
          trav_grid.data[idx] = -1;
        } else if (gm.isOccupied(gx, gy) || tt == my_nav::TerrainType::LETHAL) {
          trav_grid.data[idx] = 100;
        } else {
          const float c = std::clamp(gm.getTraversability(gx, gy), 0.0f, 0.99f);
          trav_grid.data[idx] = static_cast<int8_t>(std::lround(c * 99.0f));
        }
      }
    }
    pub_trav_map_->publish(trav_grid);
  }

  void publishStageZoneMarkers() {
    visualization_msgs::msg::MarkerArray arr;
    const auto stamp = this->now();
    int id = 0;
    for (const auto& z : stage_manager_.zones()) {
      visualization_msgs::msg::Marker box;
      box.header.frame_id = map_frame_;
      box.header.stamp = stamp;
      box.ns = "stage_zones";
      box.id = id++;
      box.type = visualization_msgs::msg::Marker::CUBE;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.pose.position.x = 0.5 * (z.x_min + z.x_max);
      box.pose.position.y = 0.5 * (z.y_min + z.y_max);
      box.pose.position.z = 0.02;
      box.pose.orientation.w = 1.0;
      box.scale.x = std::max(0.05, z.x_max - z.x_min);
      box.scale.y = std::max(0.05, z.y_max - z.y_min);
      box.scale.z = 0.03;
      box.color.a = 0.25f;
      if (z.mode == my_nav::StageMode::TIRES ||
          z.mode == my_nav::StageMode::BRICK_BARK_PIT ||
          z.mode == my_nav::StageMode::STEPPING_STONES) {
        box.color.r = 0.98f;
        box.color.g = 0.52f;
        box.color.b = 0.12f;
      } else if (z.mode == my_nav::StageMode::SINGLE_BRIDGE) {
        box.color.r = 0.15f;
        box.color.g = 0.85f;
        box.color.b = 0.45f;
      } else if (z.mode == my_nav::StageMode::HIGH_WALL ||
                 z.mode == my_nav::StageMode::GAP_JUMP) {
        box.color.r = 0.95f;
        box.color.g = 0.22f;
        box.color.b = 0.25f;
      } else {
        box.color.r = 0.22f;
        box.color.g = 0.74f;
        box.color.b = 0.97f;
      }
      arr.markers.push_back(box);

      visualization_msgs::msg::Marker txt = box;
      txt.ns = "stage_zone_labels";
      txt.id = id++;
      txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      txt.pose.position.z = 0.35;
      txt.scale.x = 0.0;
      txt.scale.y = 0.0;
      txt.scale.z = 0.22;
      txt.color.r = 1.0f;
      txt.color.g = 1.0f;
      txt.color.b = 1.0f;
      txt.color.a = 0.95f;
      txt.text = z.name + " (" + my_nav::stageModeToString(z.mode) + ")";
      arr.markers.push_back(txt);
    }
    pub_zone_markers_->publish(arr);
  }

  void publishGlobalPlanPaths(const rclcpp::Time& stamp) {
    const auto& plan = engine_.lastPlan();
    pub_raw_path_->publish(toRosPath(plan.raw_path, map_frame_, stamp));
    pub_simp_path_->publish(toRosPath(plan.simplified_path, map_frame_, stamp));
    if (!plan.optimized_path.empty()) {
      pub_opt_path_->publish(toRosPath(plan.optimized_path, map_frame_, stamp));
    }
  }

  void publishStageAndGaitState() {
    std_msgs::msg::String mode_msg;
    mode_msg.data = my_nav::stageModeToString(stage_manager_.currentMode());
    pub_stage_mode_->publish(mode_msg);

    std_msgs::msg::String gait_msg;
    if (engine_.recoveryNeedsHighStepGait()) {
      gait_msg.data = "HIGH_STEP_RECOVERY";
    } else {
      gait_msg.data =
          my_nav::gaitHintToString(stage_manager_.currentProfile().gait_hint);
    }
    pub_gait_hint_->publish(gait_msg);
  }

  void onOdometry(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_pose_.x = msg->pose.pose.position.x;
    current_pose_.y = msg->pose.pose.position.y;
    const auto& q = msg->pose.pose.orientation;
    current_pose_.yaw = quatToYaw(q.x, q.y, q.z, q.w);

    current_pose3d_.x = current_pose_.x;
    current_pose3d_.y = current_pose_.y;
    current_pose3d_.z = msg->pose.pose.position.z;
    current_pose3d_.yaw = current_pose_.yaw;

    current_vel_.vx = msg->twist.twist.linear.x;
    current_vel_.vy = msg->twist.twist.linear.y;
    current_vel_.wz = msg->twist.twist.angular.z;
    has_odom_ = true;
  }

#ifdef MY_NAV_HAS_GRID_MAP
  void onElevationGridMap(const grid_map_msgs::msg::GridMap::SharedPtr msg) {
    if (!has_odom_ || !msg) {
      return;
    }
    my_nav::ElevationGrid local_elev;
    if (!gridMapMsgToElevationGrid(*msg, elevation_layer_, local_elev)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                           "高程图消息转换失败或缺少层: %s",
                           elevation_layer_.c_str());
      return;
    }

    const bool replanned =
        engine_.ingestLocalElevationMap(local_elev, current_pose_);
    publishMapAndTraversability();
    if (replanned) {
      RCLCPP_INFO(this->get_logger(), "局部高程变化触发动态重规划 (state=%s)",
                  my_nav::navStateToString(engine_.state()));
      publishGlobalPlanPaths(this->now());
    }
  }
#endif

  void onPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (!has_odom_ || !msg) {
      return;
    }
    std::vector<my_nav::Point3D> pts;
    pts.reserve(static_cast<std::size_t>(msg->width) * msg->height);

    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      pts.push_back(my_nav::Point3D{*ix, *iy, *iz});
    }

    const auto& seg = engine_.ingestPointCloud(pts, current_pose3d_);
    const auto stamp = this->now();
    if (pub_ground_) {
      pub_ground_->publish(toRosCloud(seg.ground_points, map_frame_, stamp));
    }
    if (pub_non_ground_) {
      pub_non_ground_->publish(
          toRosCloud(seg.non_ground_points, map_frame_, stamp));
    }
    publishMapAndTraversability();
  }

  void onSetStageMode(const std_msgs::msg::String::SharedPtr msg) {
    if (!msg) {
      return;
    }
    if (msg->data == "AUTO") {
      manual_stage_override_ = false;
      RCLCPP_INFO(this->get_logger(), "已恢复关卡模式自动切换 (AUTO)");
      return;
    }
    my_nav::StageMode target = my_nav::StageMode::FLAT_TRANSIT;
    if (!parseStageMode(msg->data, target)) {
      RCLCPP_WARN(this->get_logger(), "收到未知关卡模式指令: %s",
                  msg->data.c_str());
      return;
    }
    manual_stage_override_ = true;
    stage_manager_.applyMode(target, engine_);
    special_skill_fired_ = false;
    publishStageAndGaitState();
    RCLCPP_INFO(this->get_logger(), "手动切换关卡模式 -> %s (gait=%s)",
                my_nav::stageModeToString(target),
                my_nav::gaitHintToString(
                    stage_manager_.currentProfile().gait_hint));
  }

  void onCancel(const std_msgs::msg::Empty::SharedPtr /*msg*/) {
    engine_.cancel();
    special_skill_fired_ = false;
    geometry_msgs::msg::Twist zero;
    pub_cmd_vel_->publish(zero);
    RCLCPP_INFO(this->get_logger(), "收到取消指令，导航已回到 IDLE");
  }

  void onGoalPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    if (!has_odom_) {
      RCLCPP_WARN(this->get_logger(), "尚未收到里程计，忽略目标点");
      return;
    }

    if (enable_auto_stage_switch_ && !manual_stage_override_) {
      bool changed = false;
      stage_manager_.updateForPose(current_pose_, engine_, &changed);
      if (changed) {
        publishStageAndGaitState();
      }
    }

    special_skill_fired_ = false;
    const my_nav::Point2D goal{msg->pose.position.x, msg->pose.position.y};
    const bool ok = engine_.setGoal(current_pose_, goal);
    const auto& plan = engine_.lastPlan();

    if (!ok) {
      RCLCPP_WARN(this->get_logger(),
                  "规划失败: (%.2f, %.2f) -> (%.2f, %.2f) | state=%s | mode=%s",
                  current_pose_.x, current_pose_.y, goal.x, goal.y,
                  my_nav::navStateToString(engine_.state()),
                  my_nav::stageModeToString(stage_manager_.currentMode()));
      return;
    }

    RCLCPP_INFO(this->get_logger(),
                "规划成功 [%s]: 原始=%zu, 抽稀=%zu, 优化=%zu | A*=%.2f ms, "
                "L-BFGS=%.2f ms",
                my_nav::stageModeToString(stage_manager_.currentMode()),
                plan.raw_path.size(), plan.simplified_path.size(),
                plan.optimized_path.size(), plan.plan_time_ms,
                plan.optimize_time_ms);

    publishGlobalPlanPaths(this->now());
  }

  void onControlTimer() {
    if (!has_odom_) {
      return;
    }

    // 1. 按当前位姿自动切换关卡模式
    if (enable_auto_stage_switch_ && !manual_stage_override_) {
      bool mode_changed = false;
      const auto& prof =
          stage_manager_.updateForPose(current_pose_, engine_, &mode_changed);
      if (mode_changed) {
        special_skill_fired_ = false;
        RCLCPP_INFO(this->get_logger(),
                    "自动切换关卡模式 -> %s (gait=%s, max_vx=%.2f)",
                    my_nav::stageModeToString(prof.mode),
                    my_nav::gaitHintToString(prof.gait_hint),
                    prof.preferred_speed);
        publishStageAndGaitState();
      }
    }

    // 2. 控制步进（含 MPPI 局部控制 + 4 级卡死脱困恢复）
    const auto prev_state = engine_.state();
    const bool prev_high_step = engine_.recoveryNeedsHighStepGait();
    const my_nav::VelocityCmd cmd = engine_.step(current_pose_, current_vel_);
    const auto cur_state = engine_.state();
    const auto stamp = this->now();

    if (prev_state != cur_state) {
      RCLCPP_INFO(this->get_logger(), "导航状态切换: %s -> %s (recovery=%s)",
                  my_nav::navStateToString(prev_state),
                  my_nav::navStateToString(cur_state),
                  recoveryLevelToString(engine_.recoveryLevel()));
    }
    if (prev_high_step != engine_.recoveryNeedsHighStepGait()) {
      publishStageAndGaitState();
    }

    // 3. 高墙 / 沟壑特殊技能触发信号（到达起跳对齐点时发一次）
    if (cur_state == my_nav::NavState::REACHED &&
        stage_manager_.currentProfile().requires_special_skill &&
        !special_skill_fired_) {
      special_skill_fired_ = true;
      std_msgs::msg::String skill_msg;
      skill_msg.data =
          my_nav::gaitHintToString(stage_manager_.currentProfile().gait_hint);
      pub_special_skill_->publish(skill_msg);
      RCLCPP_INFO(this->get_logger(), "已到达起跳对齐位，触发特殊技能 -> %s",
                  skill_msg.data.c_str());
    }

    // 4. 发布下游运控综合指令（速度 + map/base 局部路径 + 前瞻点）
    const my_nav::LocomotionCommand loco =
        engine_.buildLocomotionCommand(current_pose_, cmd);

    geometry_msgs::msg::Twist twist;
    twist.linear.x = loco.cmd_vel.vx;
    twist.linear.y = loco.cmd_vel.vy;
    twist.angular.z = loco.cmd_vel.wz;
    pub_cmd_vel_->publish(twist);

    if (loco.valid) {
      pub_local_path_map_->publish(
          localPathToRosPath(loco.local_path_map, map_frame_, stamp));
      pub_local_path_base_->publish(
          localPathToRosPath(loco.local_path_base, base_frame_, stamp));
      pub_lookahead_base_->publish(
          pose2dToStamped(loco.lookahead_goal_base, base_frame_, stamp));
    }

    if (engine_.config().tracker_type == my_nav::TrackerType::MPPI &&
        !engine_.predictedTrajectory().empty()) {
      pub_pred_path_->publish(
          posesToRosPath(engine_.predictedTrajectory(), map_frame_, stamp));
    }

    std_msgs::msg::String state_msg;
    state_msg.data = my_nav::navStateToString(cur_state);
    if (cur_state == my_nav::NavState::RECOVERING) {
      state_msg.data += ":";
      state_msg.data += recoveryLevelToString(engine_.recoveryLevel());
    }
    pub_nav_state_->publish(state_msg);
  }

  my_nav::NavEngine engine_;
  my_nav::StageManager stage_manager_;
  my_nav::Pose2D current_pose_{};
  my_nav::Pose3D current_pose3d_{};
  my_nav::VelocityCmd current_vel_{};
  bool has_odom_ = false;
  bool enable_auto_stage_switch_ = true;
  bool manual_stage_override_ = false;
  bool special_skill_fired_ = false;

  std::string map_frame_ = "map";
  std::string base_frame_ = "base_link";
  std::string elevation_layer_ = "elevation";

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_map_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_trav_map_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      pub_zone_markers_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_raw_path_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_simp_path_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_opt_path_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_pred_path_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_local_path_map_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_local_path_base_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
      pub_lookahead_base_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_gait_hint_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_stage_mode_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_nav_state_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_special_skill_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_non_ground_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_set_stage_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_cancel_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
#ifdef MY_NAV_HAS_GRID_MAP
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_grid_map_;
#endif
  rclcpp::TimerBase::SharedPtr timer_ctrl_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MyNavNode>());
  rclcpp::shutdown();
  return 0;
}
