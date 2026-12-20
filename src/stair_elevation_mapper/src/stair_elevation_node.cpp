#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stair_elevation_msgs/msg/height_scan17x11.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <string>
#include <vector>

#include "stair_elevation_mapper/depth_projector.hpp"
#include "stair_elevation_mapper/height_scan_sampler.hpp"
#include "stair_elevation_mapper/pose_ring_buffer.hpp"
#include "stair_elevation_mapper/rolling_elevation_grid.hpp"
#include "stair_elevation_mapper/slalom_pole_matcher.hpp"

namespace stair_elevation_mapper {

namespace {

double stampToSec(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

Eigen::Isometry3d parseTransformParam(const std::vector<double>& v) {
  if (v.size() != 6) {
    return Eigen::Isometry3d::Identity();
  }
  return makeTransformFromXYZRPY(v[0], v[1], v[2], v[3], v[4], v[5]);
}

Eigen::Quaterniond integrateOrientationStep(const Eigen::Quaterniond& q,
                                          const Eigen::Vector3d& omega,
                                          double dt) {
  if (dt <= 0.0 || dt >= 0.05 || !omega.allFinite()) {
    return q;
  }
  const Eigen::Vector3d dtheta = omega * dt;
  const double angle = dtheta.norm();
  if (angle < 1e-12) {
    return q;
  }
  const Eigen::Quaterniond dq(Eigen::AngleAxisd(angle, dtheta / angle));
  return (q * dq).normalized();
}

void filterSelfFromMapObservations(std::vector<PointObservation>& obs,
                                   const Eigen::Isometry3f& T_body_map,
                                   const SelfFilterConfig& cfg) {
  if (!cfg.enable || obs.empty()) {
    return;
  }
  obs.erase(std::remove_if(obs.begin(), obs.end(),
                           [&](const PointObservation& o) {
                             const Eigen::Vector3f p_body =
                                 T_body_map * Eigen::Vector3f(o.x, o.y, o.z);
                             return isPointInsideSelfFilter(p_body, cfg);
                           }),
            obs.end());
}

sensor_msgs::msg::PointCloud2 buildXYZICloud(
    const std::string& frame_id, const rclcpp::Time& stamp,
    const std::vector<float>& xs, const std::vector<float>& ys,
    const std::vector<float>& zs, const std::vector<float>& intensities) {
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(xs.size());
  msg.is_bigendian = false;
  msg.is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
      sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(xs.size());

  sensor_msgs::PointCloud2Iterator<float> it_x(msg, "x");
  sensor_msgs::PointCloud2Iterator<float> it_y(msg, "y");
  sensor_msgs::PointCloud2Iterator<float> it_z(msg, "z");
  sensor_msgs::PointCloud2Iterator<float> it_i(msg, "intensity");
  for (std::size_t i = 0; i < xs.size();
       ++i, ++it_x, ++it_y, ++it_z, ++it_i) {
    *it_x = xs[i];
    *it_y = ys[i];
    *it_z = zs[i];
    *it_i = intensities[i];
  }
  return msg;
}

}  // namespace

class StairElevationNode : public rclcpp::Node {
 public:
  StairElevationNode() : Node("stair_elevation_node"), poses_(256) {
    loadParameters();
    grid_ = std::make_unique<RollingElevationGrid>(grid_cfg_);

    odom_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    imu_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sensor_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sampler_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    viz_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions odom_opts;
    odom_opts.callback_group = odom_cbg_;
    auto odom_qos = odom_qos_best_effort_
                        ? rclcpp::QoS(rclcpp::SensorDataQoS())
                        : rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, odom_qos,
        std::bind(&StairElevationNode::odomCallback, this, std::placeholders::_1),
        odom_opts);

    if (imu_enable_) {
      rclcpp::SubscriptionOptions imu_opts;
      imu_opts.callback_group = imu_cbg_;
      // Large reliable queue (>= 200) prevents drops on 184-200 Hz Mid-360 IMU.
      auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(200)).reliable();
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          imu_topic_, imu_qos,
          std::bind(&StairElevationNode::imuCallback, this, std::placeholders::_1),
          imu_opts);
    }

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_topic_, rclcpp::QoS(10).reliable(),
        std::bind(&StairElevationNode::goalCallback, this, std::placeholders::_1),
        odom_opts);

    rclcpp::SubscriptionOptions sensor_opts;
    sensor_opts.callback_group = sensor_cbg_;
    auto cloud_qos = rclcpp::SensorDataQoS();
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic_, cloud_qos,
        std::bind(&StairElevationNode::lidarCallback, this, std::placeholders::_1),
        sensor_opts);

    if (enable_depth_) {
      if (depth_input_mode_ == "pointcloud") {
        depth_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            depth_cloud_topic_, cloud_qos,
            std::bind(&StairElevationNode::depthCloudCallback, this,
                      std::placeholders::_1),
            sensor_opts);
        RCLCPP_INFO(get_logger(), "Depth mode: PointCloud2 (%s)",
                    depth_cloud_topic_.c_str());
      } else {
        depth_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            depth_info_topic_, cloud_qos,
            std::bind(&StairElevationNode::cameraInfoCallback, this,
                      std::placeholders::_1),
            sensor_opts);
        depth_image_sub_ = create_subscription<sensor_msgs::msg::Image>(
            depth_image_topic_, cloud_qos,
            std::bind(&StairElevationNode::depthImageCallback, this,
                      std::placeholders::_1),
            sensor_opts);
        RCLCPP_INFO(get_logger(), "Depth mode: Image (%s + %s)",
                    depth_image_topic_.c_str(), depth_info_topic_.c_str());
      }
    } else {
      RCLCPP_INFO(get_logger(), "Depth fusion disabled (LiDAR-only mode).");
    }

    auto loc_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    auto imu_pub_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();
    auto viz_qos = rclcpp::SensorDataQoS();
    height_scan_pub_ =
        create_publisher<stair_elevation_msgs::msg::HeightScan17x11>(
            height_scan_topic_, loc_qos);
    if (publish_float_array_) {
      height_array_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
          height_scan_array_topic_, loc_qos);
    }
    if (publish_base_pose_) {
      base_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(
          base_pose_topic_, loc_qos);
    }
    if (imu_enable_ && publish_base_imu_) {
      base_imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
          base_imu_topic_, imu_pub_qos);
    }
    target_ground_z_pub_ = create_publisher<std_msgs::msg::Float32>(
        target_ground_z_topic_, loc_qos);
    scan_points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        height_scan_points_topic_, viz_qos);

    if (publish_grid_map_) {
      grid_map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(
          grid_map_topic_, rclcpp::QoS(1).reliable());
    }
    if (publish_map_cloud_) {
      map_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          map_cloud_topic_, viz_qos);
    }
    if (enable_slalom_matcher_) {
      slalom_poles_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
          slalom_poles_topic_, rclcpp::QoS(5).reliable());
      slalom_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
          slalom_pose_topic_, rclcpp::QoS(5).reliable());
    }

    const auto sample_period = std::chrono::duration<double>(
        1.0 / std::max(1.0, sampler_publish_hz_));
    sampler_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(sample_period),
        std::bind(&StairElevationNode::samplerTimerCallback, this),
        sampler_cbg_);

    const auto grid_viz_period =
        std::chrono::duration<double>(1.0 / std::max(0.5, grid_map_hz_));
    grid_viz_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(grid_viz_period),
        std::bind(&StairElevationNode::gridVizTimerCallback, this), viz_cbg_);

    const auto scan_viz_period =
        std::chrono::duration<double>(1.0 / std::max(0.5, scan_points_hz_));
    scan_viz_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(scan_viz_period),
        std::bind(&StairElevationNode::scanVizTimerCallback, this), viz_cbg_);

    diag_timer_ = create_wall_timer(
        std::chrono::seconds(5),
        std::bind(&StairElevationNode::diagTimerCallback, this), viz_cbg_);

    RCLCPP_INFO(
        get_logger(),
        "stair_elevation_node started | grid: %.1fm x %.1fm @ %.3fm (%dx%d) | "
        "sampler: %dx%d @ %.1fHz (x_min=%.2f, y_min=%.2f, %s, %s)",
        grid_cfg_.length_x, grid_cfg_.length_y, grid_cfg_.resolution,
        grid_->nx(), grid_->ny(), sampler_cfg_.nx, sampler_cfg_.ny,
        sampler_publish_hz_, sampler_cfg_.x_min, sampler_cfg_.y_min,
        sampler_cfg_.sample_mode.c_str(), sampler_cfg_.sign_convention.c_str());
  }

 private:
  void loadParameters() {
    map_frame_ = declare_parameter<std::string>("map_frame", "camera_init");
    body_frame_ = declare_parameter<std::string>("body_frame", "body");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
    lidar_topic_ =
        declare_parameter<std::string>("lidar_topic", "/cloud_registered");
    lidar_in_map_frame_ = declare_parameter<bool>("lidar_in_map_frame", true);
    odom_qos_best_effort_ =
        declare_parameter<bool>("odom_qos_best_effort", false);

    enable_depth_ = declare_parameter<bool>("enable_depth", false);
    depth_input_mode_ =
        declare_parameter<std::string>("depth_input_mode", "image");
    depth_image_topic_ = declare_parameter<std::string>(
        "depth.image_topic", "/camera/camera/depth/image_rect_raw");
    depth_info_topic_ = declare_parameter<std::string>(
        "depth.info_topic", "/camera/camera/depth/camera_info");
    depth_cloud_topic_ = declare_parameter<std::string>(
        "depth.cloud_topic", "/camera/camera/depth/color/points");
    depth_cloud_in_map_frame_ =
        declare_parameter<bool>("depth.cloud_in_map_frame", false);

    fallback_K_.fx =
        static_cast<float>(declare_parameter<double>("depth.fallback_fx", 0.0));
    fallback_K_.fy =
        static_cast<float>(declare_parameter<double>("depth.fallback_fy", 0.0));
    fallback_K_.cx =
        static_cast<float>(declare_parameter<double>("depth.fallback_cx", 0.0));
    fallback_K_.cy =
        static_cast<float>(declare_parameter<double>("depth.fallback_cy", 0.0));
    fallback_K_.width = declare_parameter<int>("depth.fallback_width", 640);
    fallback_K_.height = declare_parameter<int>("depth.fallback_height", 400);
    fallback_K_.valid = (fallback_K_.fx > 1.0f && fallback_K_.fy > 1.0f &&
                         fallback_K_.width > 0 && fallback_K_.height > 0);

    depth_cfg_.stride = declare_parameter<int>("depth.stride", 2);
    depth_cfg_.min_range =
        static_cast<float>(declare_parameter<double>("depth.min_range", 0.30));
    depth_cfg_.max_range =
        static_cast<float>(declare_parameter<double>("depth.max_range", 2.20));
    depth_cfg_.flying_pixel_jump_thresh = static_cast<float>(
        declare_parameter<double>("depth.flying_pixel_jump_thresh", 0.04));
    depth_cfg_.flying_pixel_dist_ratio = static_cast<float>(
        declare_parameter<double>("depth.flying_pixel_dist_ratio", 0.025));
    depth_cfg_.erode_invalid_border =
        declare_parameter<bool>("depth.erode_invalid_border", false);
    depth_defer_future_frames_ =
        declare_parameter<bool>("depth.defer_future_frames", true);
    depth_max_defer_queue_ =
        declare_parameter<int>("depth.max_defer_queue", 4);
    depth_cfg_.depth_scale = static_cast<float>(
        declare_parameter<double>("depth.depth_scale", 0.001));
    depth_cfg_.min_valid_pixel_ratio = static_cast<float>(
        declare_parameter<double>("depth.min_valid_pixel_ratio", 0.05));
    depth_cfg_.var_base =
        static_cast<float>(declare_parameter<double>("depth.var_base", 0.004));
    depth_cfg_.var_dist_sq_coeff = static_cast<float>(
        declare_parameter<double>("depth.var_dist_sq_coeff", 0.008));
    depth_cfg_.time_offset_sec =
        declare_parameter<double>("depth.time_offset_sec", 0.0);
    depth_cfg_.T_body_cam = parseTransformParam(declare_parameter<std::vector<double>>(
        "depth.T_body_cam", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}));

    grid_cfg_.length_x = declare_parameter<double>("grid.length_x", 4.0);
    grid_cfg_.length_y = declare_parameter<double>("grid.length_y", 4.0);
    grid_cfg_.resolution = declare_parameter<double>("grid.resolution", 0.02);
    grid_cfg_.min_variance = static_cast<float>(
        declare_parameter<double>("grid.min_variance", 1.0e-5));
    grid_cfg_.max_variance = static_cast<float>(
        declare_parameter<double>("grid.max_variance", 0.05));
    grid_cfg_.process_noise_per_sec = static_cast<float>(
        declare_parameter<double>("grid.process_noise_per_sec", 0.0));
    grid_cfg_.mahalanobis_thresh = static_cast<float>(
        declare_parameter<double>("grid.mahalanobis_thresh", 2.5));
    grid_cfg_.candidate_confirm_hits =
        declare_parameter<int>("grid.candidate_confirm_hits", 2);
    grid_cfg_.single_frame_confirm_points =
        declare_parameter<int>("grid.single_frame_confirm_points", 4);
    grid_cfg_.single_frame_lidar_only =
        declare_parameter<bool>("grid.single_frame_lidar_only", false);
    grid_cfg_.depth_init_confirm_hits =
        declare_parameter<int>("grid.depth_init_confirm_hits", 1);
    grid_cfg_.candidate_merge_tol = static_cast<float>(
        declare_parameter<double>("grid.candidate_merge_tol", 0.04));
    grid_cfg_.min_rel_z =
        static_cast<float>(declare_parameter<double>("grid.min_rel_z", -1.60));
    grid_cfg_.max_rel_z =
        static_cast<float>(declare_parameter<double>("grid.max_rel_z", 0.65));
    grid_cfg_.max_rel_z_slope = static_cast<float>(
        declare_parameter<double>("grid.max_rel_z_slope", 0.65));
    grid_cfg_.max_rel_z_far = static_cast<float>(
        declare_parameter<double>("grid.max_rel_z_far", 1.60));
    grid_cfg_.intra_cell_percentile = static_cast<float>(
        declare_parameter<double>("grid.intra_cell_percentile", 0.75));
    grid_cfg_.enable_ray_cleanup =
        declare_parameter<bool>("grid.enable_ray_cleanup", true);
    grid_cfg_.ray_clearance_margin = static_cast<float>(
        declare_parameter<double>("grid.ray_clearance_margin", 0.12));
    grid_cfg_.ray_decay_step = static_cast<float>(
        declare_parameter<double>("grid.ray_decay_step", 0.35));
    grid_cfg_.ray_clear_threshold = static_cast<float>(
        declare_parameter<double>("grid.ray_clear_threshold", 2.0));
    grid_cfg_.ray_stride = declare_parameter<int>("grid.ray_stride", 2);
    grid_cfg_.enable_spike_filter =
        declare_parameter<bool>("grid.enable_spike_filter", true);
    grid_cfg_.spike_height_thresh = static_cast<float>(
        declare_parameter<double>("grid.spike_height_thresh", 0.08));
    grid_cfg_.spike_max_support_neighbors =
        declare_parameter<int>("grid.spike_max_support_neighbors", 1);
    grid_cfg_.enable_hole_fill =
        declare_parameter<bool>("grid.enable_hole_fill", true);
    grid_cfg_.hole_fill_min_neighbors =
        declare_parameter<int>("grid.hole_fill_min_neighbors", 3);
    grid_cfg_.hole_fill_iterations =
        declare_parameter<int>("grid.hole_fill_iterations", 4);
    grid_cfg_.hole_fill_require_opposite_support = declare_parameter<bool>(
        "grid.hole_fill_require_opposite_support", false);
    grid_cfg_.enable_overhang_detection =
        declare_parameter<bool>("grid.enable_overhang_detection", true);
    grid_cfg_.overhang_min_clearance = static_cast<float>(
        declare_parameter<double>("grid.overhang_min_clearance", 0.18));
    grid_cfg_.overhang_max_clearance = static_cast<float>(
        declare_parameter<double>("grid.overhang_max_clearance", 0.65));
    grid_cfg_.overhang_mid_band_margin = static_cast<float>(
        declare_parameter<double>("grid.overhang_mid_band_margin", 0.05));

    lidar_min_range_ =
        static_cast<float>(declare_parameter<double>("lidar.min_range", 0.25));
    lidar_max_range_ =
        static_cast<float>(declare_parameter<double>("lidar.max_range", 4.50));
    lidar_var_base_ =
        static_cast<float>(declare_parameter<double>("lidar.var_base", 0.018));
    lidar_var_range_coeff_ = static_cast<float>(
        declare_parameter<double>("lidar.var_range_coeff", 0.004));

    self_filter_cfg_.enable = declare_parameter<bool>("self_filter.enable", true);
    self_filter_cfg_.min_x = static_cast<float>(
        declare_parameter<double>("self_filter.min_x", -0.42));
    self_filter_cfg_.max_x = static_cast<float>(
        declare_parameter<double>("self_filter.max_x", 0.42));
    self_filter_cfg_.min_y = static_cast<float>(
        declare_parameter<double>("self_filter.min_y", -0.26));
    self_filter_cfg_.max_y = static_cast<float>(
        declare_parameter<double>("self_filter.max_y", 0.26));
    self_filter_cfg_.min_z = static_cast<float>(
        declare_parameter<double>("self_filter.min_z", -0.45));
    self_filter_cfg_.max_z = static_cast<float>(
        declare_parameter<double>("self_filter.max_z", 0.25));

    sampler_publish_hz_ = declare_parameter<double>("sampler.publish_hz", 50.0);
    sampler_cfg_.nx = declare_parameter<int>("sampler.nx", 17);
    sampler_cfg_.ny = declare_parameter<int>("sampler.ny", 11);
    sampler_cfg_.res_x = declare_parameter<double>("sampler.res_x", 0.10);
    sampler_cfg_.res_y = declare_parameter<double>("sampler.res_y", 0.10);
    sampler_cfg_.x_min = declare_parameter<double>("sampler.x_min", -0.80);
    sampler_cfg_.y_min = declare_parameter<double>("sampler.y_min", -0.50);
    sampler_cfg_.row_major = declare_parameter<bool>("sampler.row_major", true);
    sampler_cfg_.x_ascending =
        declare_parameter<bool>("sampler.x_ascending", true);
    sampler_cfg_.y_ascending =
        declare_parameter<bool>("sampler.y_ascending", true);
    sampler_cfg_.sample_mode = declare_parameter<std::string>(
        "sampler.sample_mode", "patch_percentile");
    sampler_cfg_.patch_radius_cells =
        declare_parameter<int>("sampler.patch_radius_cells", 1);
    sampler_cfg_.patch_percentile = static_cast<float>(
        declare_parameter<double>("sampler.patch_percentile", 0.75));
    sampler_cfg_.sign_convention = declare_parameter<std::string>(
        "sampler.sign_convention", "base_minus_map");
    sampler_cfg_.height_offset = static_cast<float>(
        declare_parameter<double>("sampler.height_offset", 0.50));
    sampler_cfg_.height_scale = static_cast<float>(
        declare_parameter<double>("sampler.height_scale", 1.0));
    sampler_cfg_.max_ray_dist = static_cast<float>(
        declare_parameter<double>("sampler.max_ray_dist", 5.0));
    sampler_cfg_.miss_value = static_cast<float>(
        declare_parameter<double>("sampler.miss_value", 1.0));
    sampler_cfg_.use_miss_value_on_unobserved = declare_parameter<bool>(
        "sampler.use_miss_value_on_unobserved", false);
    sampler_cfg_.clip_min =
        static_cast<float>(declare_parameter<double>("sampler.clip_min", -1.0));
    sampler_cfg_.clip_max =
        static_cast<float>(declare_parameter<double>("sampler.clip_max", 1.0));
    sampler_cfg_.default_fallback_rel_z = static_cast<float>(
        declare_parameter<double>("sampler.default_fallback_rel_z", -0.35));
    sampler_cfg_.fallback_search_radius_cells =
        declare_parameter<int>("sampler.fallback_search_radius_cells", 8);
    sampler_cfg_.overhang_check_half_x =
        declare_parameter<double>("sampler.overhang_check_half_x", 0.45);
    sampler_cfg_.overhang_check_half_y =
        declare_parameter<double>("sampler.overhang_check_half_y", 0.30);
    sampler_cfg_.overhang_alert_thresh = static_cast<float>(
        declare_parameter<double>("sampler.overhang_alert_thresh", 0.38));
    sampler_cfg_.T_body_base =
        parseTransformParam(declare_parameter<std::vector<double>>(
            "sampler.T_body_base", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}));

    enable_slalom_matcher_ = declare_parameter<bool>("slalom.enable", false);
    pole_det_cfg_.min_pole_height = static_cast<float>(
        declare_parameter<double>("slalom.min_pole_height", 0.045));
    pole_det_cfg_.max_pole_height = static_cast<float>(
        declare_parameter<double>("slalom.max_pole_height", 0.22));
    pole_det_cfg_.min_area_m2 =
        static_cast<float>(declare_parameter<double>("slalom.min_area_m2", 0.0020));
    pole_det_cfg_.max_area_m2 =
        static_cast<float>(declare_parameter<double>("slalom.max_area_m2", 0.0320));
    pole_det_cfg_.min_diameter_m = static_cast<float>(
        declare_parameter<double>("slalom.min_diameter_m", 0.04));
    pole_det_cfg_.max_diameter_m = static_cast<float>(
        declare_parameter<double>("slalom.max_diameter_m", 0.22));
    pole_det_cfg_.max_aspect_ratio = static_cast<float>(
        declare_parameter<double>("slalom.max_aspect_ratio", 2.5));
    pole_match_cfg_.pair_dist_tol =
        declare_parameter<double>("slalom.pair_dist_tol", 0.06);
    pole_match_cfg_.inlier_dist_thresh =
        declare_parameter<double>("slalom.inlier_dist_thresh", 0.05);
    pole_match_cfg_.max_pos_drift =
        declare_parameter<double>("slalom.max_pos_drift", 0.40);
    pole_match_cfg_.max_yaw_drift_rad =
        declare_parameter<double>("slalom.max_yaw_drift_deg", 17.0) * M_PI / 180.0;
    pole_match_cfg_.min_matched_poles =
        declare_parameter<int>("slalom.min_matched_poles", 2);
    const auto tpl_xy = declare_parameter<std::vector<double>>(
        "slalom.template_poles_xy",
        {10.25, 1.05, 11.15, 1.05, 12.05, 1.05, 12.95, 1.05, 12.95, 1.95, 12.95, 2.85});
    if (tpl_xy.size() >= 4 && tpl_xy.size() % 2 == 0) {
      pole_match_cfg_.template_poles.clear();
      for (std::size_t k = 0; k < tpl_xy.size(); k += 2) {
        pole_match_cfg_.template_poles.emplace_back(tpl_xy[k], tpl_xy[k + 1]);
      }
    }
    slalom_poles_topic_ = declare_parameter<std::string>(
        "output.slalom_poles_topic", "/rc_perception/slalom_poles");
    slalom_pose_topic_ = declare_parameter<std::string>(
        "output.slalom_pose_topic", "/rc_perception/slalom_pose_correction");

    height_scan_topic_ = declare_parameter<std::string>(
        "output.height_scan_topic", "/locomotion/height_scan");
    publish_float_array_ =
        declare_parameter<bool>("output.publish_float_array", false);
    height_scan_array_topic_ = declare_parameter<std::string>(
        "output.height_scan_array_topic", "/locomotion/height_scan_array");
    height_scan_points_topic_ = declare_parameter<std::string>(
        "output.height_scan_points_topic", "/locomotion/height_scan_points");
    grid_map_topic_ = declare_parameter<std::string>(
        "output.grid_map_topic", "/stair_elevation/grid_map");
    map_cloud_topic_ = declare_parameter<std::string>(
        "output.map_cloud_topic", "/stair_elevation/map_cloud");
    publish_grid_map_ =
        declare_parameter<bool>("output.publish_grid_map", true);
    publish_map_cloud_ =
        declare_parameter<bool>("output.publish_map_cloud", false);
    grid_map_hz_ = declare_parameter<double>("output.grid_map_hz", 10.0);
    scan_points_hz_ = declare_parameter<double>("output.scan_points_hz", 20.0);

    imu_enable_ = declare_parameter<bool>("imu.enable", false);
    imu_topic_ = declare_parameter<std::string>("imu.topic", "/livox/imu");
    imu_static_calib_sec_ =
        declare_parameter<double>("imu.static_calib_sec", 2.0);
    imu_gyro_lpf_hz_ = declare_parameter<double>("imu.gyro_lpf_hz", 0.0);
    imu_max_extrapolation_sec_ =
        declare_parameter<double>("imu.max_extrapolation_sec", 0.15);
    publish_base_imu_ =
        declare_parameter<bool>("imu.publish_base_imu", true);
    base_imu_topic_ = declare_parameter<std::string>(
        "output.base_imu_topic", "/locomotion/base_imu");

    publish_base_pose_ =
        declare_parameter<bool>("output.publish_base_pose", true);
    base_pose_topic_ = declare_parameter<std::string>(
        "output.base_pose_topic", "/locomotion/base_pose");

    floor_zero_enable_ = declare_parameter<bool>("floor_zero.enable", false);
    floor_zero_init_frames_ =
        declare_parameter<int>("floor_zero.init_frames", 10);
    floor_zero_ring_min_r_ =
        declare_parameter<double>("floor_zero.ring_min_r", 0.35);
    floor_zero_ring_max_r_ =
        declare_parameter<double>("floor_zero.ring_max_r", 1.20);
    floor_zero_seed_footprint_prior_ =
        declare_parameter<bool>("floor_zero.seed_footprint_prior", true);
    floor_zero_footprint_half_x_ =
        declare_parameter<double>("floor_zero.footprint_half_x", 0.45);
    floor_zero_footprint_half_y_ =
        declare_parameter<double>("floor_zero.footprint_half_y", 0.30);

    goal_topic_ = declare_parameter<std::string>(
        "goal.topic", "/locomotion/goal_pose");
    goal_flat_patch_half_size_ =
        declare_parameter<double>("goal.flat_patch_half_size", 0.20);
    goal_height_smooth_alpha_ =
        declare_parameter<double>("goal.height_smooth_alpha", 0.05);
    goal_use_ground_z_min_ =
        declare_parameter<bool>("goal.use_ground_z_min", false);
    goal_ground_z_min_ = static_cast<float>(
        declare_parameter<double>("goal.ground_z_min", 0.0));
    goal_local_override_dist_ =
        declare_parameter<double>("goal.local_override_dist", 1.60);
    target_ground_z_topic_ = declare_parameter<std::string>(
        "output.target_ground_z_topic", "/locomotion/target_ground_z");
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const double t = stampToSec(msg->header.stamp);
    const Eigen::Vector3d p(msg->pose.pose.position.x,
                            msg->pose.pose.position.y,
                            msg->pose.pose.position.z);
    const Eigen::Quaterniond q(msg->pose.pose.orientation.w,
                               msg->pose.pose.orientation.x,
                               msg->pose.pose.orientation.y,
                               msg->pose.pose.orientation.z);
    poses_.push(t, p, q);
    {
      std::lock_guard<std::mutex> lk(odom_stamp_mutex_);
      latest_odom_stamp_ = msg->header.stamp;
      has_odom_stamp_ = true;
    }
    if (imu_enable_) {
      std::lock_guard<std::mutex> lk(imu_mutex_);
      if (has_anchor_) {
        const double dt = t - anchor_stamp_;
        if (dt >= 0.02 && dt <= 0.50) {
          v_odom_ = (p - anchor_pos_) / dt;
        } else {
          v_odom_.setZero();
        }
      } else {
        v_odom_.setZero();
      }
      anchor_stamp_ = t;
      anchor_pos_ = p;
      anchor_q_ = q.normalized();
      has_anchor_ = true;

      live_q_ = anchor_q_;
      live_stamp_ = t;
      double prev_t = t;
      for (const auto& s : imu_buf_) {
        if (s.stamp_sec <= t) {
          continue;
        }
        const double dt_s = s.stamp_sec - prev_t;
        if (dt_s > 0.0 && dt_s < 0.05) {
          live_q_ = integrateOrientationStep(live_q_, s.gyro - gyro_bias_, dt_s);
        }
        prev_t = s.stamp_sec;
        live_stamp_ = s.stamp_sec;
      }
      const Eigen::Matrix3d R_body_base = sampler_cfg_.T_body_base.linear();
      latest_q_map_base_ = (live_q_ * Eigen::Quaterniond(R_body_base)).normalized();
      latest_proj_gravity_ =
          latest_q_map_base_.toRotationMatrix().transpose() *
          Eigen::Vector3d(0.0, 0.0, -1.0);
    }
    grid_->recenter(p.x(), p.y());
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const double t = stampToSec(msg->header.stamp);
    const Eigen::Vector3d gyro(msg->angular_velocity.x,
                               msg->angular_velocity.y,
                               msg->angular_velocity.z);
    const Eigen::Vector3d acc(msg->linear_acceleration.x,
                              msg->linear_acceleration.y,
                              msg->linear_acceleration.z);
    if (!std::isfinite(t) || !gyro.allFinite() || !acc.allFinite()) {
      return;
    }

    Eigen::Vector3d base_ang_vel = Eigen::Vector3d::Zero();
    Eigen::Vector3d proj_gravity(0.0, 0.0, -1.0);
    Eigen::Quaterniond q_map_base = Eigen::Quaterniond::Identity();
    Eigen::Vector3d base_acc = acc;

    {
      std::lock_guard<std::mutex> lk(imu_mutex_);
      if (!imu_buf_.empty() && t <= imu_buf_.back().stamp_sec) {
        return;
      }

      if (!imu_bias_locked_ && imu_static_calib_sec_ > 0.0) {
        if (imu_calib_start_sec_ <= 0.0) {
          imu_calib_start_sec_ = t;
        }
        if (gyro.norm() < 0.15) {
          imu_calib_gyro_sum_ += gyro;
          imu_calib_count_++;
        }
        if ((t - imu_calib_start_sec_) >= imu_static_calib_sec_) {
          if (imu_calib_count_ >= 50) {
            const Eigen::Vector3d cand_bias =
                imu_calib_gyro_sum_ / static_cast<double>(imu_calib_count_);
            if (cand_bias.norm() < 0.10) {
              gyro_bias_ = cand_bias;
              RCLCPP_INFO(
                  get_logger(),
                  "[imu] static gyro bias locked (%zu samples): [%.5f, %.5f, %.5f] rad/s",
                  imu_calib_count_, gyro_bias_.x(), gyro_bias_.y(), gyro_bias_.z());
            } else {
              RCLCPP_WARN(
                  get_logger(),
                  "[imu] candidate gyro bias norm %.4f too high, keeping zero bias",
                  cand_bias.norm());
            }
          }
          imu_bias_locked_ = true;
        }
      }

      const double prev_t = imu_buf_.empty() ? t : imu_buf_.back().stamp_sec;
      const double dt = t - prev_t;
      imu_buf_.push_back(ImuSample{t, gyro, acc});
      while (imu_buf_.size() > 128) {
        imu_buf_.pop_front();
      }

      Eigen::Vector3d gyro_corr = gyro - gyro_bias_;
      if (imu_gyro_lpf_hz_ > 0.0 && dt > 0.0 && dt < 0.05) {
        const double rc = 1.0 / (2.0 * M_PI * imu_gyro_lpf_hz_);
        const double alpha = dt / (dt + rc);
        if (!has_gyro_lpf_) {
          gyro_lpf_state_ = gyro_corr;
          has_gyro_lpf_ = true;
        } else {
          gyro_lpf_state_ += alpha * (gyro_corr - gyro_lpf_state_);
        }
        gyro_corr = gyro_lpf_state_;
      }

      const Eigen::Matrix3d R_body_base = sampler_cfg_.T_body_base.linear();
      const Eigen::Matrix3d R_base_body = R_body_base.transpose();
      base_ang_vel = R_base_body * gyro_corr;
      base_acc = R_base_body * acc;

      if (has_anchor_) {
        const double dt_int = t - std::max(live_stamp_, anchor_stamp_);
        if (dt_int > 0.0 && dt_int < 0.05) {
          live_q_ = integrateOrientationStep(live_q_, gyro_corr, dt_int);
          live_stamp_ = t;
        }
        q_map_base = (live_q_ * Eigen::Quaterniond(R_body_base)).normalized();
        proj_gravity =
            q_map_base.toRotationMatrix().transpose() *
            Eigen::Vector3d(0.0, 0.0, -1.0);
      } else {
        const double acc_n = base_acc.norm();
        if (acc_n > 1.0) {
          proj_gravity = -base_acc / acc_n;
        }
      }

      latest_base_ang_vel_ = base_ang_vel;
      latest_proj_gravity_ = proj_gravity;
      latest_q_map_base_ = q_map_base;
      has_imu_state_ = true;
    }

    if (publish_base_imu_ && base_imu_pub_) {
      sensor_msgs::msg::Imu imu_out;
      imu_out.header.stamp = msg->header.stamp;
      imu_out.header.frame_id = "base_link";
      imu_out.orientation.x = q_map_base.x();
      imu_out.orientation.y = q_map_base.y();
      imu_out.orientation.z = q_map_base.z();
      imu_out.orientation.w = q_map_base.w();
      imu_out.angular_velocity.x = base_ang_vel.x();
      imu_out.angular_velocity.y = base_ang_vel.y();
      imu_out.angular_velocity.z = base_ang_vel.z();
      imu_out.linear_acceleration.x = base_acc.x();
      imu_out.linear_acceleration.y = base_acc.y();
      imu_out.linear_acceleration.z = base_acc.z();
      base_imu_pub_->publish(imu_out);
    }
  }

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    if (!std::isfinite(msg->pose.position.x) ||
        !std::isfinite(msg->pose.position.y) ||
        !std::isfinite(msg->pose.position.z)) {
      return;
    }
    std::lock_guard<std::mutex> lk(goal_mutex_);
    goal_x_ = msg->pose.position.x;
    goal_y_ = msg->pose.position.y;
    goal_z_ = static_cast<float>(msg->pose.position.z);
    has_goal_ = true;
  }

  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    const double stamp_sec = stampToSec(msg->header.stamp);
    StampedPose pose;
    if (!poses_.interpolate(stamp_sec, pose, 0.10)) {
      if (!poses_.latest(pose)) {
        return;
      }
    }

    const auto t0 = std::chrono::steady_clock::now();
    Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
    T_map_body.translation() = pose.position;
    T_map_body.linear() = pose.orientation.toRotationMatrix();
    const Eigen::Isometry3f T_map_body_f = T_map_body.cast<float>();
    const Eigen::Isometry3f T_body_map_f = T_map_body_f.inverse();
    const Eigen::Vector3f sensor_origin = pose.position.cast<float>();

    lidar_obs_buf_.clear();
    lidar_obs_buf_.reserve(static_cast<std::size_t>(msg->width) * msg->height);

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

    const float min_r2 = lidar_min_range_ * lidar_min_range_;
    const float max_r2 = lidar_max_range_ * lidar_max_range_;

    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      const float px = *it_x;
      const float py = *it_y;
      const float pz = *it_z;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
        continue;
      }

      Eigen::Vector3f pw(px, py, pz);
      Eigen::Vector3f p_body;
      float r2 = 0.0f;
      if (lidar_in_map_frame_) {
        r2 = (pw - sensor_origin).squaredNorm();
        p_body = T_body_map_f * pw;
      } else {
        r2 = pw.squaredNorm();
        p_body = pw;
        pw = T_map_body_f * pw;
      }
      if (r2 < min_r2 || r2 > max_r2) {
        continue;
      }
      if (isPointInsideSelfFilter(p_body, self_filter_cfg_)) {
        continue;
      }
      const float r = std::sqrt(r2);
      const float sigma = lidar_var_base_ + lidar_var_range_coeff_ * r;
      lidar_obs_buf_.push_back(
          PointObservation{pw.x(), pw.y(), pw.z(), sigma * sigma, 1});
    }

    grid_->recenter(pose.position.x(), pose.position.y());
    grid_->integrateFrame(lidar_obs_buf_, sensor_origin, pose.position.z(),
                          stamp_sec);

    if (floor_zero_enable_ && !floor_zero_locked_.load()) {
      tryLockFloorZero(T_map_body, stamp_sec);
    }

    if (enable_depth_ && depth_defer_future_frames_) {
      flushDeferredDepthImages();
    }

    const double dt_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();
    {
      std::lock_guard<std::mutex> lk(stats_mutex_);
      last_map_update_stamp_ = stamp_sec;
      lidar_frames_++;
      lidar_ms_sum_ += dt_ms;
      lidar_ms_max_ = std::max(lidar_ms_max_, dt_ms);
    }
  }

  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    if (msg->k[0] > 1.0 && msg->k[4] > 1.0) {
      cam_K_.fx = static_cast<float>(msg->k[0]);
      cam_K_.fy = static_cast<float>(msg->k[4]);
      cam_K_.cx = static_cast<float>(msg->k[2]);
      cam_K_.cy = static_cast<float>(msg->k[5]);
      cam_K_.width = static_cast<int>(msg->width);
      cam_K_.height = static_cast<int>(msg->height);
      cam_K_.valid = true;
    }
  }

  void depthImageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (depth_defer_future_frames_) {
      flushDeferredDepthImages();
      StampedPose newest;
      const double stamp_sec =
          stampToSec(msg->header.stamp) + depth_cfg_.time_offset_sec;
      if (poses_.latest(newest) && stamp_sec > newest.stamp_sec + 0.005) {
        deferred_depth_imgs_.push_back(msg);
        const std::size_t max_q =
            static_cast<std::size_t>(std::max(1, depth_max_defer_queue_));
        while (deferred_depth_imgs_.size() > max_q) {
          deferred_depth_imgs_.pop_front();
        }
        return;
      }
    }
    processDepthImage(msg);
  }

  void flushDeferredDepthImages() {
    if (deferred_depth_imgs_.empty()) {
      return;
    }
    StampedPose newest;
    if (!poses_.latest(newest)) {
      return;
    }
    while (!deferred_depth_imgs_.empty()) {
      const auto& front = deferred_depth_imgs_.front();
      const double f_stamp =
          stampToSec(front->header.stamp) + depth_cfg_.time_offset_sec;
      if (f_stamp <= newest.stamp_sec + 0.005) {
        auto img_msg = front;
        deferred_depth_imgs_.pop_front();
        processDepthImage(img_msg);
      } else {
        break;
      }
    }
  }

  void tryLockFloorZero(const Eigen::Isometry3d& T_map_body, double stamp_sec) {
    const double cx = T_map_body.translation().x();
    const double cy = T_map_body.translation().y();
    const double sensor_z = T_map_body.translation().z();
    const double r_min = std::max(0.1, floor_zero_ring_min_r_);
    const double r_max = std::max(r_min + 0.1, floor_zero_ring_max_r_);
    const double r_min2 = r_min * r_min;
    const double r_max2 = r_max * r_max;

    std::vector<float> z_vals;
    z_vals.reserve(2048);
    {
      std::shared_lock<std::shared_mutex> glock(grid_->mutex());
      if (!grid_->initialized()) {
        return;
      }
      const double step = grid_->resolution();
      for (double wy = cy - r_max; wy <= cy + r_max; wy += step) {
        const double dy = wy - cy;
        for (double wx = cx - r_max; wx <= cx + r_max; wx += step) {
          const double dx = wx - cx;
          const double d2 = dx * dx + dy * dy;
          if (d2 < r_min2 || d2 > r_max2) {
            continue;
          }
          float gz = 0.0f, gvar = 0.0f;
          bool is_raw = false;
          if (grid_->queryRawOrFilledWorld(wx, wy, gz, gvar, is_raw) &&
              is_raw && std::isfinite(gz) &&
              gz < static_cast<float>(sensor_z - 0.05)) {
            z_vals.push_back(gz);
          }
        }
      }
    }

    if (z_vals.size() < 25) {
      return;
    }
    const std::size_t mid = z_vals.size() / 2;
    std::nth_element(z_vals.begin(), z_vals.begin() + mid, z_vals.end());
    floor_zero_samples_.push_back(z_vals[mid]);

    if (static_cast<int>(floor_zero_samples_.size()) <
        std::max(1, floor_zero_init_frames_)) {
      return;
    }
    const std::size_t fmid = floor_zero_samples_.size() / 2;
    std::nth_element(floor_zero_samples_.begin(),
                     floor_zero_samples_.begin() + fmid,
                     floor_zero_samples_.end());
    const float z_floor_init = floor_zero_samples_[fmid];
    z_zero_offset_.store(-z_floor_init);
    floor_zero_locked_.store(true);

    if (floor_zero_seed_footprint_prior_) {
      const Eigen::Isometry3d T_map_base = T_map_body * sampler_cfg_.T_body_base;
      grid_->seedFootprintPrior(
          T_map_base.translation().x(), T_map_base.translation().y(),
          floor_zero_footprint_half_x_, floor_zero_footprint_half_y_,
          z_floor_init, 0.02f, stamp_sec);
    }

    RCLCPP_INFO(
        get_logger(),
        "[floor_zero] locked z_floor=%.4f m -> z_zero_offset=%.4f m (footprint_prior=%s)",
        z_floor_init, -z_floor_init,
        floor_zero_seed_footprint_prior_ ? "ON" : "OFF");
  }

  void processDepthImage(const sensor_msgs::msg::Image::SharedPtr& msg) {
    const CameraIntrinsics& K = cam_K_.valid ? cam_K_ : fallback_K_;
    if (!K.valid) {
      return;
    }
    const double stamp_sec =
        stampToSec(msg->header.stamp) + depth_cfg_.time_offset_sec;
    StampedPose pose;
    if (!poses_.interpolate(stamp_sec, pose, 0.08)) {
      return;
    }

    const auto t0 = std::chrono::steady_clock::now();
    Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
    T_map_body.translation() = pose.position;
    T_map_body.linear() = pose.orientation.toRotationMatrix();

    DepthProjectionStats dstats;
    if (msg->encoding == "16UC1" || msg->encoding == "mono16") {
      const int row_elems = static_cast<int>(msg->step / sizeof(uint16_t));
      dstats = projectDepth16U(
          reinterpret_cast<const uint16_t*>(msg->data.data()),
          static_cast<int>(msg->width), static_cast<int>(msg->height),
          row_elems, K, T_map_body, depth_cfg_, depth_obs_buf_);
    } else if (msg->encoding == "32FC1") {
      const int row_elems = static_cast<int>(msg->step / sizeof(float));
      dstats = projectDepth32F(
          reinterpret_cast<const float*>(msg->data.data()),
          static_cast<int>(msg->width), static_cast<int>(msg->height),
          row_elems, K, T_map_body, depth_cfg_, depth_obs_buf_);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Unsupported depth encoding: %s",
                           msg->encoding.c_str());
      return;
    }

    if (!dstats.degraded && !depth_obs_buf_.empty()) {
      filterSelfFromMapObservations(depth_obs_buf_,
                                    T_map_body.inverse().cast<float>(),
                                    self_filter_cfg_);
    }
    if (!dstats.degraded && !depth_obs_buf_.empty()) {
      const Eigen::Vector3f cam_origin =
          (T_map_body * depth_cfg_.T_body_cam).translation().cast<float>();
      grid_->recenter(pose.position.x(), pose.position.y());
      grid_->integrateFrame(depth_obs_buf_, cam_origin, pose.position.z(),
                            stamp_sec);
    }

    const double dt_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();
    {
      std::lock_guard<std::mutex> lk(stats_mutex_);
      if (!dstats.degraded) {
        last_map_update_stamp_ = stamp_sec;
      } else {
        depth_degraded_frames_++;
      }
      depth_frames_++;
      depth_ms_sum_ += dt_ms;
      depth_ms_max_ = std::max(depth_ms_max_, dt_ms);
    }
  }

  void depthCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    const double stamp_sec =
        stampToSec(msg->header.stamp) + depth_cfg_.time_offset_sec;
    StampedPose pose;
    if (!poses_.interpolate(stamp_sec, pose, 0.08)) {
      return;
    }

    const auto t0 = std::chrono::steady_clock::now();
    Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
    T_map_body.translation() = pose.position;
    T_map_body.linear() = pose.orientation.toRotationMatrix();

    depth_cloud_pts_.clear();
    depth_cloud_pts_.reserve(static_cast<std::size_t>(msg->width) * msg->height);
    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      depth_cloud_pts_.emplace_back(*it_x, *it_y, *it_z);
    }

    auto dstats =
        projectDepthPointList(depth_cloud_pts_, depth_cloud_in_map_frame_,
                              T_map_body, depth_cfg_, depth_obs_buf_);
    if (!dstats.degraded && !depth_obs_buf_.empty()) {
      filterSelfFromMapObservations(depth_obs_buf_,
                                    T_map_body.inverse().cast<float>(),
                                    self_filter_cfg_);
    }
    if (!dstats.degraded && !depth_obs_buf_.empty()) {
      const Eigen::Vector3f cam_origin =
          (T_map_body * depth_cfg_.T_body_cam).translation().cast<float>();
      grid_->recenter(pose.position.x(), pose.position.y());
      grid_->integrateFrame(depth_obs_buf_, cam_origin, pose.position.z(),
                            stamp_sec);
    }

    const double dt_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();
    {
      std::lock_guard<std::mutex> lk(stats_mutex_);
      if (!dstats.degraded) {
        last_map_update_stamp_ = stamp_sec;
      } else {
        depth_degraded_frames_++;
      }
      depth_frames_++;
      depth_ms_sum_ += dt_ms;
      depth_ms_max_ = std::max(depth_ms_max_, dt_ms);
    }
  }

  void samplerTimerCallback() {
    StampedPose pose;
    if (!poses_.latest(pose)) {
      return;
    }

    Eigen::Vector3d base_ang_vel = Eigen::Vector3d::Zero();
    Eigen::Vector3d proj_gravity(0.0, 0.0, -1.0);
    Eigen::Quaterniond q_map_base =
        (pose.orientation * Eigen::Quaterniond(sampler_cfg_.T_body_base.linear()))
            .normalized();
    if (imu_enable_) {
      std::lock_guard<std::mutex> lk(imu_mutex_);
      if (has_anchor_) {
        const double dt_ext =
            std::clamp(live_stamp_ - anchor_stamp_, 0.0, imu_max_extrapolation_sec_);
        pose.position = anchor_pos_ + v_odom_ * dt_ext;
        pose.orientation = live_q_;
        pose.stamp_sec = std::max(anchor_stamp_, live_stamp_);
        q_map_base =
            (live_q_ * Eigen::Quaterniond(sampler_cfg_.T_body_base.linear()))
                .normalized();
      }
      if (has_imu_state_) {
        base_ang_vel = latest_base_ang_vel_;
        proj_gravity = has_anchor_
            ? (q_map_base.toRotationMatrix().transpose() *
               Eigen::Vector3d(0.0, 0.0, -1.0))
            : latest_proj_gravity_;
      } else {
        proj_gravity = q_map_base.toRotationMatrix().transpose() *
                       Eigen::Vector3d(0.0, 0.0, -1.0);
      }
    } else {
      proj_gravity = q_map_base.toRotationMatrix().transpose() *
                     Eigen::Vector3d(0.0, 0.0, -1.0);
    }

    builtin_interfaces::msg::Time exact_stamp;
    bool has_exact_stamp = false;
    {
      std::lock_guard<std::mutex> lk(odom_stamp_mutex_);
      exact_stamp = latest_odom_stamp_;
      has_exact_stamp = has_odom_stamp_;
    }

    const auto t0 = std::chrono::steady_clock::now();
    HeightScanResult res;
    HeightScanSampler::sample(*grid_, pose, sampler_cfg_, res);
    const double dt_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();

    {
      std::lock_guard<std::mutex> lk(last_scan_mutex_);
      last_scan_ = res;
      last_scan_stamp_sec_ = pose.stamp_sec;
      has_last_scan_ = true;
    }

    const float z_off = floor_zero_enable_ ? z_zero_offset_.load() : 0.0f;
    const float base_z_out = res.base_z + z_off;

    float target_gz_out = 0.0f;
    bool target_gz_valid = false;
    {
      std::lock_guard<std::mutex> glk(goal_mutex_);
      if (has_goal_) {
        const double dist_xy =
            std::hypot(goal_x_ - res.base_x, goal_y_ - res.base_y);
        float raw_target_z = goal_z_;
        float patch_z = 0.0f;
        if (dist_xy < goal_local_override_dist_ &&
            HeightScanSampler::sampleGoalFlatPatch(
                *grid_, goal_x_, goal_y_, goal_flat_patch_half_size_, patch_z)) {
          raw_target_z = patch_z + z_off;
        }
        if (goal_use_ground_z_min_) {
          raw_target_z = std::max(raw_target_z, goal_ground_z_min_);
        }
        const float alpha =
            static_cast<float>(std::clamp(goal_height_smooth_alpha_, 0.0, 1.0));
        if (!has_smoothed_target_z_) {
          smoothed_target_z_ = raw_target_z;
          has_smoothed_target_z_ = true;
        } else {
          smoothed_target_z_ =
              (1.0f - alpha) * smoothed_target_z_ + alpha * raw_target_z;
        }
        target_gz_out = smoothed_target_z_;
        target_gz_valid = true;
      }
    }

    stair_elevation_msgs::msg::HeightScan17x11 msg;
    if (imu_enable_ && has_anchor_) {
      msg.header.stamp = now();
    } else if (has_exact_stamp) {
      msg.header.stamp = exact_stamp;
    } else {
      const int64_t sec_part = static_cast<int64_t>(std::floor(pose.stamp_sec));
      const uint32_t nsec_part = static_cast<uint32_t>(
          std::max(0.0, (pose.stamp_sec - sec_part) * 1e9));
      msg.header.stamp.sec = static_cast<int32_t>(sec_part);
      msg.header.stamp.nanosec = nsec_part;
    }
    msg.header.frame_id = body_frame_;
    msg.nx = static_cast<uint16_t>(sampler_cfg_.nx);
    msg.ny = static_cast<uint16_t>(sampler_cfg_.ny);
    msg.resolution_x = static_cast<float>(sampler_cfg_.res_x);
    msg.resolution_y = static_cast<float>(sampler_cfg_.res_y);
    msg.x_min = static_cast<float>(sampler_cfg_.x_min);
    msg.y_min = static_cast<float>(sampler_cfg_.y_min);
    msg.row_major = sampler_cfg_.row_major;
    msg.sign_convention = sampler_cfg_.sign_convention;
    std::copy(res.heights.begin(), res.heights.end(), msg.heights.begin());
    std::copy(res.validity.begin(), res.validity.end(), msg.validity.begin());
    msg.valid_ratio = res.valid_ratio;
    msg.base_z = base_z_out;
    msg.min_overhang_clearance = res.min_overhang_clearance;
    msg.overhang_detected = res.overhang_detected;
    msg.height_scale = sampler_cfg_.height_scale;
    msg.miss_value = sampler_cfg_.miss_value;
    msg.base_x = res.base_x;
    msg.base_y = res.base_y;
    msg.base_yaw = res.base_yaw;
    msg.base_ang_vel[0] = static_cast<float>(base_ang_vel.x());
    msg.base_ang_vel[1] = static_cast<float>(base_ang_vel.y());
    msg.base_ang_vel[2] = static_cast<float>(base_ang_vel.z());
    msg.projected_gravity[0] = static_cast<float>(proj_gravity.x());
    msg.projected_gravity[1] = static_cast<float>(proj_gravity.y());
    msg.projected_gravity[2] = static_cast<float>(proj_gravity.z());
    msg.target_ground_z = target_gz_out;
    msg.target_ground_valid = target_gz_valid;
    {
      std::lock_guard<std::mutex> lk(stats_mutex_);
      msg.map_latency_ms =
          (last_map_update_stamp_ > 0.0)
              ? static_cast<float>(
                    std::max(0.0, (pose.stamp_sec - last_map_update_stamp_) * 1000.0))
              : -1.0f;
      sampler_frames_++;
      sampler_ms_sum_ += dt_ms;
      sampler_ms_max_ = std::max(sampler_ms_max_, dt_ms);
      last_valid_ratio_ = res.valid_ratio;
    }
    height_scan_pub_->publish(msg);

    if (publish_float_array_ && height_array_pub_) {
      std_msgs::msg::Float32MultiArray arr;
      arr.layout.dim.resize(2);
      if (sampler_cfg_.row_major) {
        arr.layout.dim[0].label = "x";
        arr.layout.dim[0].size = static_cast<uint32_t>(sampler_cfg_.nx);
        arr.layout.dim[0].stride = SamplerConfig::kNumPoints;
        arr.layout.dim[1].label = "y";
        arr.layout.dim[1].size = static_cast<uint32_t>(sampler_cfg_.ny);
        arr.layout.dim[1].stride = static_cast<uint32_t>(sampler_cfg_.ny);
      } else {
        arr.layout.dim[0].label = "y";
        arr.layout.dim[0].size = static_cast<uint32_t>(sampler_cfg_.ny);
        arr.layout.dim[0].stride = SamplerConfig::kNumPoints;
        arr.layout.dim[1].label = "x";
        arr.layout.dim[1].size = static_cast<uint32_t>(sampler_cfg_.nx);
        arr.layout.dim[1].stride = static_cast<uint32_t>(sampler_cfg_.nx);
      }
      arr.data.assign(res.heights.begin(), res.heights.end());
      height_array_pub_->publish(arr);
    }

    if (publish_base_pose_ && base_pose_pub_) {
      nav_msgs::msg::Odometry bp;
      bp.header.stamp = msg.header.stamp;
      bp.header.frame_id = map_frame_;
      bp.child_frame_id = "base_link";
      bp.pose.pose.position.x = res.base_x;
      bp.pose.pose.position.y = res.base_y;
      bp.pose.pose.position.z = base_z_out;
      bp.pose.pose.orientation.x = q_map_base.x();
      bp.pose.pose.orientation.y = q_map_base.y();
      bp.pose.pose.orientation.z = q_map_base.z();
      bp.pose.pose.orientation.w = q_map_base.w();
      bp.twist.twist.angular.x = base_ang_vel.x();
      bp.twist.twist.angular.y = base_ang_vel.y();
      bp.twist.twist.angular.z = base_ang_vel.z();
      base_pose_pub_->publish(bp);
    }

    if (target_gz_valid && target_ground_z_pub_) {
      std_msgs::msg::Float32 tz_msg;
      tz_msg.data = target_gz_out;
      target_ground_z_pub_->publish(tz_msg);
    }
  }

  void scanVizTimerCallback() {
    HeightScanResult scan;
    double stamp_sec = 0.0;
    {
      std::lock_guard<std::mutex> lk(last_scan_mutex_);
      if (!has_last_scan_) {
        return;
      }
      scan = last_scan_;
      stamp_sec = last_scan_stamp_sec_;
    }

    std::vector<float> xs(SamplerConfig::kNumPoints);
    std::vector<float> ys(SamplerConfig::kNumPoints);
    std::vector<float> zs(SamplerConfig::kNumPoints);
    std::vector<float> vals(SamplerConfig::kNumPoints);
    for (int i = 0; i < SamplerConfig::kNumPoints; ++i) {
      xs[i] = scan.world_x[i];
      ys[i] = scan.world_y[i];
      zs[i] = scan.world_z[i];
      vals[i] = static_cast<float>(scan.validity[i]);
    }
    rclcpp::Time stamp(static_cast<int64_t>(stamp_sec * 1e9));
    scan_points_pub_->publish(
        buildXYZICloud(map_frame_, stamp, xs, ys, zs, vals));
  }

  void gridVizTimerCallback() {
    if ((!publish_grid_map_ || !grid_map_pub_) &&
        (!publish_map_cloud_ || !map_cloud_pub_) &&
        !enable_slalom_matcher_) {
      return;
    }

    GridSnapshot snap;
    grid_->snapshot(snap);
    if (snap.nx <= 0 || snap.ny <= 0) {
      return;
    }

    StampedPose latest_pose;
    const bool has_pose = poses_.latest(latest_pose);
    builtin_interfaces::msg::Time odom_stamp;
    bool has_odom_stamp = false;
    {
      std::lock_guard<std::mutex> lk(odom_stamp_mutex_);
      odom_stamp = latest_odom_stamp_;
      has_odom_stamp = has_odom_stamp_;
    }
    if (!has_pose || !has_odom_stamp) {
      return;
    }
    const uint64_t stamp_ns =
        static_cast<uint64_t>(odom_stamp.sec) * 1000000000ULL +
        static_cast<uint64_t>(odom_stamp.nanosec);
    const rclcpp::Time stamp(odom_stamp);

    const double x0 = snap.center_x - 0.5 * snap.nx * snap.resolution +
                      0.5 * snap.resolution;
    const double y0 = snap.center_y - 0.5 * snap.ny * snap.resolution +
                      0.5 * snap.resolution;

    if (publish_grid_map_ && grid_map_pub_) {
      const std::size_t total = static_cast<std::size_t>(snap.nx) * snap.ny;
      std::vector<float> trav_buf(total, std::numeric_limits<float>::quiet_NaN());
      std::vector<float> env_buf(total, std::numeric_limits<float>::quiet_NaN());
      std::vector<float> env_tmp(total, std::numeric_limits<float>::quiet_NaN());

      const float inv_2res = static_cast<float>(0.5 / std::max(1e-4, snap.resolution));
      auto isValidCell = [&](int x, int y) -> bool {
        if (x < 0 || x >= snap.nx || y < 0 || y >= snap.ny) {
          return false;
        }
        const std::size_t idx = static_cast<std::size_t>(y) * snap.nx + x;
        return snap.validity[idx] > 0 && std::isfinite(snap.elevation[idx]);
      };

      // Pass 1: traversability (slope + step height in +/-2 cell window) & 5x5 max dilation.
      for (int ly = 0; ly < snap.ny; ++ly) {
        for (int lx = 0; lx < snap.nx; ++lx) {
          const std::size_t idx = static_cast<std::size_t>(ly) * snap.nx + lx;
          if (!isValidCell(lx, ly)) {
            continue;
          }
          const float zc = snap.elevation[idx];
          float z_min = zc;
          float z_max = zc;
          for (int dy = -2; dy <= 2; ++dy) {
            for (int dx = -2; dx <= 2; ++dx) {
              const int nx_i = lx + dx;
              const int ny_i = ly + dy;
              if (isValidCell(nx_i, ny_i)) {
                const float zv = snap.elevation[static_cast<std::size_t>(ny_i) * snap.nx + nx_i];
                z_min = std::min(z_min, zv);
                z_max = std::max(z_max, zv);
              }
            }
          }
          env_buf[idx] = z_max;

          const float z_xm = isValidCell(lx - 1, ly)
                                 ? snap.elevation[static_cast<std::size_t>(ly) * snap.nx + (lx - 1)]
                                 : zc;
          const float z_xp = isValidCell(lx + 1, ly)
                                 ? snap.elevation[static_cast<std::size_t>(ly) * snap.nx + (lx + 1)]
                                 : zc;
          const float z_ym = isValidCell(lx, ly - 1)
                                 ? snap.elevation[static_cast<std::size_t>(ly - 1) * snap.nx + lx]
                                 : zc;
          const float z_yp = isValidCell(lx, ly + 1)
                                 ? snap.elevation[static_cast<std::size_t>(ly + 1) * snap.nx + lx]
                                 : zc;
          const float gx = (z_xp - z_xm) * inv_2res;
          const float gy = (z_yp - z_ym) * inv_2res;
          const float grad = std::hypot(gx, gy);
          const float dh = z_max - z_min;
          const float cost = std::max(dh / 0.14f, grad / 0.70f);
          trav_buf[idx] = std::clamp(1.0f - cost, 0.0f, 1.0f);
        }
      }

      // Pass 2: 2-pass 5x5 box smoothing for smooth ETH-style draped envelope layer.
      for (int pass = 0; pass < 2; ++pass) {
        env_tmp = env_buf;
        for (int ly = 0; ly < snap.ny; ++ly) {
          for (int lx = 0; lx < snap.nx; ++lx) {
            const std::size_t idx = static_cast<std::size_t>(ly) * snap.nx + lx;
            if (!std::isfinite(env_buf[idx])) {
              continue;
            }
            float sum = 0.0f;
            int cnt = 0;
            for (int dy = -2; dy <= 2; ++dy) {
              const int yy = ly + dy;
              if (yy < 0 || yy >= snap.ny) {
                continue;
              }
              for (int dx = -2; dx <= 2; ++dx) {
                const int xx = lx + dx;
                if (xx < 0 || xx >= snap.nx) {
                  continue;
                }
                const float v = env_buf[static_cast<std::size_t>(yy) * snap.nx + xx];
                if (std::isfinite(v)) {
                  sum += v;
                  ++cnt;
                }
              }
            }
            if (cnt > 0) {
              env_tmp[idx] = (sum / static_cast<float>(cnt)) + (pass == 1 ? 0.01f : 0.0f);
            }
          }
        }
        env_buf.swap(env_tmp);
      }

      grid_map::GridMap gm(
          {"elevation", "elevation_smooth", "traversability", "variance",
           "valid_mask", "validity", "overhang_clearance"});
      gm.setFrameId(map_frame_);
      gm.setTimestamp(stamp_ns);
      gm.setGeometry(
          grid_map::Length(snap.nx * snap.resolution, snap.ny * snap.resolution),
          snap.resolution, grid_map::Position(snap.center_x, snap.center_y));

      auto& elev = gm["elevation"];
      auto& elev_sm = gm["elevation_smooth"];
      auto& trav = gm["traversability"];
      auto& var = gm["variance"];
      auto& vmask = gm["valid_mask"];
      auto& val = gm["validity"];
      auto& ovh = gm["overhang_clearance"];
      elev.setConstant(std::numeric_limits<float>::quiet_NaN());
      elev_sm.setConstant(std::numeric_limits<float>::quiet_NaN());
      trav.setConstant(std::numeric_limits<float>::quiet_NaN());
      var.setConstant(std::numeric_limits<float>::quiet_NaN());
      vmask.setConstant(0.0f);
      val.setConstant(0.0f);

      for (int ly = 0; ly < snap.ny; ++ly) {
        const double wy = y0 + ly * snap.resolution;
        for (int lx = 0; lx < snap.nx; ++lx) {
          const std::size_t idx = static_cast<std::size_t>(ly) * snap.nx + lx;
          const double wx = x0 + lx * snap.resolution;
          grid_map::Index gm_idx;
          if (!gm.getIndex(grid_map::Position(wx, wy), gm_idx)) {
            continue;
          }
          if (snap.validity[idx] == 0 || !std::isfinite(snap.elevation[idx])) {
            elev(gm_idx(0), gm_idx(1)) = std::numeric_limits<float>::quiet_NaN();
            elev_sm(gm_idx(0), gm_idx(1)) = std::numeric_limits<float>::quiet_NaN();
            trav(gm_idx(0), gm_idx(1)) = std::numeric_limits<float>::quiet_NaN();
            var(gm_idx(0), gm_idx(1)) = std::numeric_limits<float>::quiet_NaN();
            vmask(gm_idx(0), gm_idx(1)) = 0.0f;
            val(gm_idx(0), gm_idx(1)) = 0.0f;
            continue;
          }
          elev(gm_idx(0), gm_idx(1)) = snap.elevation[idx];
          elev_sm(gm_idx(0), gm_idx(1)) = env_buf[idx];
          trav(gm_idx(0), gm_idx(1)) = trav_buf[idx];
          var(gm_idx(0), gm_idx(1)) = snap.variance[idx];
          vmask(gm_idx(0), gm_idx(1)) = 1.0f;
          val(gm_idx(0), gm_idx(1)) = static_cast<float>(snap.validity[idx]);
          if (idx < snap.overhang_clearance.size() &&
              std::isfinite(snap.overhang_clearance[idx])) {
            ovh(gm_idx(0), gm_idx(1)) = snap.overhang_clearance[idx];
          }
        }
      }
      auto msg = grid_map::GridMapRosConverter::toMessage(gm);
      grid_map_pub_->publish(*msg);
    }

    if (enable_slalom_matcher_ && slalom_poles_pub_) {
      float ground_z = 0.0f;
      auto det_poles =
          SlalomPoleMatcher::detectPoles(snap, pole_det_cfg_, &ground_z);
      geometry_msgs::msg::PoseArray pa;
      pa.header.frame_id = map_frame_;
      pa.header.stamp = stamp;
      for (const auto& dp : det_poles) {
        geometry_msgs::msg::Pose p;
        p.position.x = dp.x;
        p.position.y = dp.y;
        p.position.z = ground_z + dp.peak_height;
        p.orientation.w = 1.0;
        pa.poses.push_back(p);
      }
      slalom_poles_pub_->publish(pa);

      if (has_pose && slalom_pose_pub_) {
        auto match = SlalomPoleMatcher::matchToTemplate(det_poles, pole_match_cfg_);
        if (match.valid) {
          const Eigen::Vector2d p_corr =
              match.T_map_odom *
              Eigen::Vector2d(latest_pose.position.x(), latest_pose.position.y());
          const double yaw_corr =
              extractYaw(latest_pose.orientation) + match.dyaw;
          const Eigen::Quaterniond q_corr(
              Eigen::AngleAxisd(yaw_corr, Eigen::Vector3d::UnitZ()));

          geometry_msgs::msg::PoseStamped ps;
          ps.header.frame_id = "map";
          ps.header.stamp = stamp;
          ps.pose.position.x = p_corr.x();
          ps.pose.position.y = p_corr.y();
          ps.pose.position.z = latest_pose.position.z();
          ps.pose.orientation.x = q_corr.x();
          ps.pose.orientation.y = q_corr.y();
          ps.pose.orientation.z = q_corr.z();
          ps.pose.orientation.w = q_corr.w();
          slalom_pose_pub_->publish(ps);
        }
      }
    }

    if (publish_map_cloud_ && map_cloud_pub_) {
      std::vector<float> xs, ys, zs, vals;
      xs.reserve(snap.elevation.size() / 2);
      ys.reserve(snap.elevation.size() / 2);
      zs.reserve(snap.elevation.size() / 2);
      vals.reserve(snap.elevation.size() / 2);
      for (int ly = 0; ly < snap.ny; ++ly) {
        const float wy = static_cast<float>(y0 + ly * snap.resolution);
        for (int lx = 0; lx < snap.nx; ++lx) {
          const std::size_t idx = static_cast<std::size_t>(ly) * snap.nx + lx;
          if (snap.validity[idx] > 0 && std::isfinite(snap.elevation[idx])) {
            xs.push_back(static_cast<float>(x0 + lx * snap.resolution));
            ys.push_back(wy);
            zs.push_back(snap.elevation[idx]);
            vals.push_back(static_cast<float>(snap.validity[idx]));
          }
        }
      }
      map_cloud_pub_->publish(
          buildXYZICloud(map_frame_, stamp, xs, ys, zs, vals));
    }
  }

  void diagTimerCallback() {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    if (lidar_frames_ == 0 && depth_frames_ == 0 && sampler_frames_ == 0) {
      return;
    }
    const double l_avg =
        lidar_frames_ ? (lidar_ms_sum_ / lidar_frames_) : 0.0;
    const double d_avg =
        depth_frames_ ? (depth_ms_sum_ / depth_frames_) : 0.0;
    const double s_avg =
        sampler_frames_ ? (sampler_ms_sum_ / sampler_frames_) : 0.0;

    RCLCPP_INFO(
        get_logger(),
        "[diag 5s] lidar: %lu (avg %.2fms, max %.2fms) | depth: %lu (degraded %lu, "
        "avg %.2fms, max %.2fms) | 50Hz scan: %lu (avg %.3fms, max %.3fms) | "
        "valid_ratio: %.1f%%",
        static_cast<unsigned long>(lidar_frames_), l_avg, lidar_ms_max_,
        static_cast<unsigned long>(depth_frames_),
        static_cast<unsigned long>(depth_degraded_frames_), d_avg, depth_ms_max_,
        static_cast<unsigned long>(sampler_frames_), s_avg, sampler_ms_max_,
        last_valid_ratio_ * 100.0f);

    lidar_frames_ = 0;
    lidar_ms_sum_ = 0.0;
    lidar_ms_max_ = 0.0;
    depth_frames_ = 0;
    depth_degraded_frames_ = 0;
    depth_ms_sum_ = 0.0;
    depth_ms_max_ = 0.0;
    sampler_frames_ = 0;
    sampler_ms_sum_ = 0.0;
    sampler_ms_max_ = 0.0;
  }

  // Parameters
  std::string map_frame_, body_frame_, odom_topic_, lidar_topic_;
  bool lidar_in_map_frame_ = true;
  bool odom_qos_best_effort_ = false;
  bool enable_depth_ = false;
  std::string depth_input_mode_;
  std::string depth_image_topic_, depth_info_topic_, depth_cloud_topic_;
  bool depth_cloud_in_map_frame_ = false;
  bool depth_defer_future_frames_ = true;
  int depth_max_defer_queue_ = 4;

  float lidar_min_range_ = 0.25f;
  float lidar_max_range_ = 4.50f;
  float lidar_var_base_ = 0.018f;
  float lidar_var_range_coeff_ = 0.004f;

  double sampler_publish_hz_ = 50.0;
  double grid_map_hz_ = 10.0;
  double scan_points_hz_ = 20.0;
  bool publish_float_array_ = false;
  bool publish_base_pose_ = true;
  bool publish_base_imu_ = true;
  bool publish_grid_map_ = true;
  bool publish_map_cloud_ = false;
  std::string height_scan_topic_, height_scan_array_topic_,
      height_scan_points_topic_, base_pose_topic_, base_imu_topic_,
      target_ground_z_topic_, grid_map_topic_, map_cloud_topic_,
      slalom_poles_topic_, slalom_pose_topic_;
  bool enable_slalom_matcher_ = false;

  bool imu_enable_ = false;
  std::string imu_topic_;
  double imu_static_calib_sec_ = 2.0;
  double imu_gyro_lpf_hz_ = 0.0;
  double imu_max_extrapolation_sec_ = 0.15;

  bool floor_zero_enable_ = false;
  int floor_zero_init_frames_ = 10;
  double floor_zero_ring_min_r_ = 0.35;
  double floor_zero_ring_max_r_ = 1.20;
  bool floor_zero_seed_footprint_prior_ = true;
  double floor_zero_footprint_half_x_ = 0.45;
  double floor_zero_footprint_half_y_ = 0.30;

  std::string goal_topic_;
  double goal_flat_patch_half_size_ = 0.20;
  double goal_height_smooth_alpha_ = 0.05;
  bool goal_use_ground_z_min_ = false;
  float goal_ground_z_min_ = 0.0f;
  double goal_local_override_dist_ = 1.60;

  GridConfig grid_cfg_;
  SelfFilterConfig self_filter_cfg_;
  DepthConfig depth_cfg_;
  SamplerConfig sampler_cfg_;
  PoleDetectorConfig pole_det_cfg_;
  PoleMatcherConfig pole_match_cfg_;
  CameraIntrinsics cam_K_;
  CameraIntrinsics fallback_K_;

  struct ImuSample {
    double stamp_sec = 0.0;
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
    Eigen::Vector3d acc = Eigen::Vector3d::Zero();
  };

  // Core state
  PoseRingBuffer poses_;
  std::unique_ptr<RollingElevationGrid> grid_;
  std::vector<PointObservation> lidar_obs_buf_;
  std::vector<PointObservation> depth_obs_buf_;
  std::vector<Eigen::Vector3f> depth_cloud_pts_;
  std::deque<sensor_msgs::msg::Image::SharedPtr> deferred_depth_imgs_;

  std::mutex imu_mutex_;
  std::deque<ImuSample> imu_buf_;
  double imu_calib_start_sec_ = 0.0;
  Eigen::Vector3d imu_calib_gyro_sum_ = Eigen::Vector3d::Zero();
  std::size_t imu_calib_count_ = 0;
  bool imu_bias_locked_ = false;
  Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
  bool has_gyro_lpf_ = false;
  Eigen::Vector3d gyro_lpf_state_ = Eigen::Vector3d::Zero();
  bool has_anchor_ = false;
  double anchor_stamp_ = 0.0;
  Eigen::Vector3d anchor_pos_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond anchor_q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d v_odom_ = Eigen::Vector3d::Zero();
  double live_stamp_ = 0.0;
  Eigen::Quaterniond live_q_ = Eigen::Quaterniond::Identity();
  bool has_imu_state_ = false;
  Eigen::Vector3d latest_base_ang_vel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d latest_proj_gravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
  Eigen::Quaterniond latest_q_map_base_ = Eigen::Quaterniond::Identity();

  std::atomic<bool> floor_zero_locked_{false};
  std::atomic<float> z_zero_offset_{0.0f};
  std::vector<float> floor_zero_samples_;

  std::mutex goal_mutex_;
  bool has_goal_ = false;
  double goal_x_ = 0.0;
  double goal_y_ = 0.0;
  float goal_z_ = 0.0f;
  bool has_smoothed_target_z_ = false;
  float smoothed_target_z_ = 0.0f;

  std::mutex odom_stamp_mutex_;
  builtin_interfaces::msg::Time latest_odom_stamp_;
  bool has_odom_stamp_ = false;

  std::mutex last_scan_mutex_;
  HeightScanResult last_scan_;
  double last_scan_stamp_sec_ = 0.0;
  bool has_last_scan_ = false;

  std::mutex stats_mutex_;
  double last_map_update_stamp_ = 0.0;
  uint64_t lidar_frames_ = 0;
  double lidar_ms_sum_ = 0.0, lidar_ms_max_ = 0.0;
  uint64_t depth_frames_ = 0, depth_degraded_frames_ = 0;
  double depth_ms_sum_ = 0.0, depth_ms_max_ = 0.0;
  uint64_t sampler_frames_ = 0;
  double sampler_ms_sum_ = 0.0, sampler_ms_max_ = 0.0;
  float last_valid_ratio_ = 0.0f;

  // ROS 2 handles
  rclcpp::CallbackGroup::SharedPtr odom_cbg_, imu_cbg_, sensor_cbg_, sampler_cbg_, viz_cbg_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr depth_cloud_sub_;

  rclcpp::Publisher<stair_elevation_msgs::msg::HeightScan17x11>::SharedPtr
      height_scan_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr height_array_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr base_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr base_imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr target_ground_z_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_points_pub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr slalom_poles_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr slalom_pose_pub_;

  rclcpp::TimerBase::SharedPtr sampler_timer_, grid_viz_timer_, scan_viz_timer_,
      diag_timer_;
};

}  // namespace stair_elevation_mapper

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<stair_elevation_mapper::StairElevationNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
