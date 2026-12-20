#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#include "stair_elevation_mapper/depth_projector.hpp"
#include "stair_elevation_mapper/height_scan_sampler.hpp"
#include "stair_elevation_mapper/pose_ring_buffer.hpp"
#include "stair_elevation_mapper/rolling_elevation_grid.hpp"
#include "stair_elevation_mapper/slalom_pole_matcher.hpp"

using namespace stair_elevation_mapper;

namespace {

// Piecewise staircase ground truth: 5 steps starting at x = 0.2m,
// tread = 0.28m, riser = 0.16m.
double stairGroundTruthZ(double wx) {
  if (wx < 0.20) {
    return 0.0;
  }
  const int step = static_cast<int>(std::floor((wx - 0.20) / 0.28)) + 1;
  return static_cast<double>(std::min(step, 5)) * 0.16;
}

}  // namespace

TEST(StairElevationCoreTest, PoseRingBufferInterpolation) {
  PoseRingBuffer buf(64);
  const Eigen::Quaterniond q0 = Eigen::Quaterniond::Identity();
  const Eigen::Quaterniond q1(
      Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()));

  buf.push(1.0, Eigen::Vector3d(0.0, 0.0, 0.5), q0);
  buf.push(1.1, Eigen::Vector3d(1.0, -0.5, 0.7), q1);

  StampedPose mid;
  ASSERT_TRUE(buf.interpolate(1.05, mid));
  EXPECT_NEAR(mid.position.x(), 0.5, 1e-6);
  EXPECT_NEAR(mid.position.y(), -0.25, 1e-6);
  EXPECT_NEAR(mid.position.z(), 0.6, 1e-6);

  const Eigen::Quaterniond expected_q = q0.slerp(0.5, q1).normalized();
  EXPECT_NEAR(std::abs(mid.orientation.dot(expected_q)), 1.0, 1e-6);

  // Small extrapolation within tolerance succeeds; large gap fails safely.
  StampedPose clamped;
  EXPECT_TRUE(buf.interpolate(1.12, clamped, 0.05));
  EXPECT_NEAR(clamped.position.x(), 1.0, 1e-6);
  EXPECT_FALSE(buf.interpolate(1.50, clamped, 0.05));
}

TEST(StairElevationCoreTest, RingBufferRecenterPreservesOverlap) {
  GridConfig cfg;
  cfg.length_x = 2.0;
  cfg.length_y = 2.0;
  cfg.resolution = 0.02;
  cfg.enable_ray_cleanup = false;
  cfg.enable_spike_filter = false;
  cfg.enable_hole_fill = false;

  RollingElevationGrid grid(cfg);
  grid.recenter(0.0, 0.0);

  std::vector<PointObservation> obs;
  obs.push_back(PointObservation{0.25f, 0.15f, 0.32f, 0.001f, 2});   // overlaps
  obs.push_back(PointObservation{-0.85f, 0.15f, 0.99f, 0.001f, 2});  // shifts out

  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 1.0);
  grid.recenter(0.50, -0.30);

  float z = 0.0f, var = 0.0f;
  bool is_raw = false;
  {
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    ASSERT_TRUE(grid.queryRawOrFilledWorld(0.25, 0.15, z, var, is_raw));
    EXPECT_NEAR(z, 0.32f, 1e-4f);
    EXPECT_TRUE(is_raw);
    EXPECT_FALSE(grid.queryRawOrFilledWorld(-0.85, 0.15, z, var, is_raw));
  }
}

TEST(StairElevationCoreTest, SyntheticStairsAccuracyAndFlyingPixelRejection) {
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = true;

  RollingElevationGrid grid(gcfg);
  grid.recenter(0.6, 0.0);

  DepthConfig dcfg;
  dcfg.stride = 1;
  dcfg.min_range = 0.30f;
  dcfg.max_range = 2.50f;
  dcfg.flying_pixel_jump_thresh = 0.04f;
  // Camera pitched down toward stairs: optical Z -> (+cos35 X, -sin35 Z)
  // Optical X -> -Y_body, Optical Y -> (-sin35 X, -cos35 Z)
  Eigen::Matrix3d R_bc;
  const double pitch = 35.0 * M_PI / 180.0;
  const Eigen::Vector3d z_cam(std::cos(pitch), 0.0, -std::sin(pitch));
  const Eigen::Vector3d x_cam(0.0, -1.0, 0.0);
  const Eigen::Vector3d y_cam = z_cam.cross(x_cam).normalized();
  R_bc.col(0) = x_cam;
  R_bc.col(1) = y_cam;
  R_bc.col(2) = z_cam;
  dcfg.T_body_cam.linear() = R_bc;
  dcfg.T_body_cam.translation() = Eigen::Vector3d(0.20, 0.0, 0.35);

  CameraIntrinsics K;
  K.width = 160;
  K.height = 100;
  K.fx = 120.0f;
  K.fy = 120.0f;
  K.cx = 80.0f;
  K.cy = 50.0f;
  K.valid = true;

  Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
  T_map_body.translation() = Eigen::Vector3d(0.0, 0.0, 0.50);
  const Eigen::Isometry3d T_map_cam = T_map_body * dcfg.T_body_cam;
  const Eigen::Isometry3d T_cam_map = T_map_cam.inverse();

  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.0, 0.002);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  std::uniform_real_distribution<double> spike_h(0.15, 0.35);

  std::vector<uint16_t> depth_mm(K.width * K.height, 0);
  std::vector<PointObservation> obs;

  // Raycast synthetic staircase into 160x100 16-bit depth image across 5 frames.
  for (int frame = 0; frame < 5; ++frame) {
    std::fill(depth_mm.begin(), depth_mm.end(), 0);
    for (int v = 0; v < K.height; ++v) {
      for (int u = 0; u < K.width; ++u) {
        Eigen::Vector3d ray_cam((u - K.cx) / K.fx, (v - K.cy) / K.fy, 1.0);
        ray_cam.normalize();
        const Eigen::Vector3d ray_map = T_map_cam.linear() * ray_cam;
        const Eigen::Vector3d orig = T_map_cam.translation();
        if (ray_map.z() >= -0.05) {
          continue;
        }
        // March along ray to intersect synthetic stair mesh.
        double hit_d = -1.0;
        for (double s = 0.30; s <= 2.40; s += 0.005) {
          const Eigen::Vector3d p = orig + s * ray_map;
          if (p.z() <= stairGroundTruthZ(p.x())) {
            hit_d = (T_cam_map * p).z();
            break;
          }
        }
        if (hit_d > 0.30 && hit_d < 2.40) {
          double noisy_d = hit_d + noise(rng);
          // Inject 5% large flying-pixel spikes (closer to camera -> higher z).
          if (uni(rng) < 0.05) {
            noisy_d = std::max(0.32, noisy_d - spike_h(rng));
          }
          depth_mm[v * K.width + u] =
              static_cast<uint16_t>(std::lround(noisy_d * 1000.0));
        }
      }
    }

    auto stats = projectDepth16U(depth_mm.data(), K.width, K.height, K.width, K,
                                 T_map_body, dcfg, obs);
    EXPECT_FALSE(stats.degraded);
    EXPECT_GT(stats.rejected_flying_pixels, 0u);
    grid.integrateFrame(obs, T_map_cam.translation().cast<float>(),
                        T_map_body.translation().z(), 1.0 + 0.033 * frame);
  }

  // Evaluate accuracy away from exact 2cm transition boundaries on treads.
  double sq_err_sum = 0.0;
  int eval_cnt = 0;
  double max_pos_err = 0.0;
  {
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    for (int step = 1; step <= 4; ++step) {
      const double x_start = 0.20 + (step - 1) * 0.28 + 0.04;
      const double x_end = 0.20 + step * 0.28 - 0.04;
      const double z_gt = stairGroundTruthZ(0.5 * (x_start + x_end));
      for (double wx = x_start; wx <= x_end; wx += 0.02) {
        for (double wy = -0.30; wy <= 0.30; wy += 0.02) {
          float z_est = 0.0f, var_est = 0.0f;
          bool is_raw = false;
          if (grid.queryRawOrFilledWorld(wx, wy, z_est, var_est, is_raw)) {
            const double err = static_cast<double>(z_est) - z_gt;
            sq_err_sum += err * err;
            max_pos_err = std::max(max_pos_err, err);
            ++eval_cnt;
          }
        }
      }
    }
  }

  ASSERT_GT(eval_cnt, 100);
  const double rmse = std::sqrt(sq_err_sum / eval_cnt);
  EXPECT_LT(rmse, 0.010) << "Tread RMSE exceeded 1.0 cm: " << rmse;
  EXPECT_LT(max_pos_err, 0.015)
      << "Positive spike leaked onto tread: " << max_pos_err;
}

TEST(StairElevationCoreTest, YawOnlySamplerGeometryUnderSteepPitchRoll) {
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  RollingElevationGrid grid(gcfg);
  grid.recenter(1.2, -0.4);

  // Fill entire grid at exact 2cm cell centers with tilted ramp z = 0.15 * wx - 0.10 * wy.
  std::vector<PointObservation> obs;
  for (int cx = 0; cx < 190; ++cx) {
    const double wx = -0.69 + cx * 0.02;
    for (int cy = 0; cy < 190; ++cy) {
      const double wy = -2.29 + cy * 0.02;
      const float z = static_cast<float>(0.15 * wx - 0.10 * wy);
      obs.push_back(PointObservation{static_cast<float>(wx),
                                     static_cast<float>(wy), z, 1e-4f, 1});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(1.2f, -0.4f, 0.55f), 0.55, 1.0);

  const double yaw = 37.0 * M_PI / 180.0;
  const double pitch = 25.0 * M_PI / 180.0;
  const double roll = -10.0 * M_PI / 180.0;
  StampedPose pose;
  pose.stamp_sec = 1.0;
  pose.position = Eigen::Vector3d(1.2, -0.4, 0.55);
  pose.orientation =
      (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));

  SamplerConfig scfg;
  scfg.sample_mode = "nearest";
  scfg.sign_convention = "map_minus_base";
  HeightScanResult res;
  HeightScanSampler::sample(grid, pose, scfg, res);

  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  for (int ix = 0; ix < 17; ++ix) {
    const double lx = -0.80 + ix * 0.10;
    for (int iy = 0; iy < 11; ++iy) {
      const double ly = -0.50 + iy * 0.10;
      const int idx = ix * 11 + iy;
      const double exp_wx = 1.2 + cy * lx - sy * ly;
      const double exp_wy = -0.4 + sy * lx + cy * ly;
      EXPECT_NEAR(res.world_x[idx], exp_wx, 1e-4);
      EXPECT_NEAR(res.world_y[idx], exp_wy, 1e-4);
      EXPECT_EQ(res.validity[idx], 2);
      const double exp_z = 0.15 * exp_wx - 0.10 * exp_wy;
      EXPECT_NEAR(res.heights[idx], exp_z - 0.55, 0.015);
    }
  }

  // Test forward-biased x_min = -0.50 + base_minus_map convention.
  scfg.x_min = -0.50;
  scfg.sign_convention = "base_minus_map";
  scfg.height_offset = 0.50f;
  HeightScanSampler::sample(grid, pose, scfg, res);
  EXPECT_NEAR(res.world_x[0], 1.2 + cy * (-0.50) - sy * (-0.50), 1e-4);
  EXPECT_NEAR(res.world_x[16 * 11], 1.2 + cy * (1.10) - sy * (-0.50), 1e-4);
  const float expected_h0 = static_cast<float>(
      std::max(-1.0, std::min(1.0, 0.55 - res.world_z[0] - 0.50)));
  EXPECT_NEAR(res.heights[0], expected_h0, 1e-4);
}

TEST(StairElevationCoreTest, OcclusionNaNFreeFallback) {
  RollingElevationGrid grid;
  grid.recenter(0.0, 0.0);
  // Populate only x <= 0.2, leaving front ~37% completely unobserved.
  std::vector<PointObservation> obs;
  for (double wx = -1.2; wx <= 0.2; wx += 0.02) {
    for (double wy = -0.8; wy <= 0.8; wy += 0.02) {
      obs.push_back(PointObservation{static_cast<float>(wx),
                                     static_cast<float>(wy), 0.1f, 1e-3f, 1});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 1.0);

  StampedPose pose;
  pose.position = Eigen::Vector3d(0.0, 0.0, 0.5);
  SamplerConfig scfg;
  HeightScanResult res;
  HeightScanSampler::sample(grid, pose, scfg, res);

  int blind_cnt = 0;
  for (int i = 0; i < SamplerConfig::kNumPoints; ++i) {
    EXPECT_TRUE(std::isfinite(res.heights[i]));
    if (res.validity[i] == 0) {
      ++blind_cnt;
    }
  }
  EXPECT_GT(blind_cnt, 0);
  EXPECT_LT(res.valid_ratio, 0.85f);
  EXPECT_GT(res.valid_ratio, 0.40f);
}

TEST(StairElevationCoreTest, DepthSunlightDegradationFallback) {
  CameraIntrinsics K{120.f, 120.f, 80.f, 50.f, 160, 100, true};
  std::vector<uint16_t> empty_depth(160 * 100, 0);
  std::vector<PointObservation> obs;
  DepthConfig dcfg;
  auto stats = projectDepth16U(empty_depth.data(), K.width, K.height, K.width,
                               K, Eigen::Isometry3d::Identity(), dcfg, obs);
  EXPECT_TRUE(stats.degraded);
  EXPECT_TRUE(obs.empty());
}

TEST(StairElevationCoreTest, MultiPassEdgePreservingHoleFill) {
  GridConfig cfg;
  cfg.length_x = 2.0;
  cfg.length_y = 2.0;
  cfg.resolution = 0.02;
  cfg.enable_ray_cleanup = false;
  cfg.enable_spike_filter = false;
  cfg.enable_hole_fill = true;
  cfg.hole_fill_min_neighbors = 3;
  cfg.hole_fill_iterations = 4;

  RollingElevationGrid grid(cfg);
  grid.recenter(0.0, 0.0);

  // Two-step staircase: x < 0.10 -> z = 0.0m; x >= 0.10 -> z = 0.16m.
  // Carve a 5x5 cell (10cm x 10cm) hole on the lower tread: wx in [-0.04, 0.04], wy in [-0.04, 0.04].
  std::vector<PointObservation> obs;
  for (int cx = -40; cx <= 40; ++cx) {
    const double wx = (cx + 0.5) * 0.02;
    for (int cy = -40; cy <= 40; ++cy) {
      const double wy = (cy + 0.5) * 0.02;
      if (wx >= -0.05 && wx <= 0.05 && wy >= -0.05 && wy <= 0.05) {
        continue;  // 5x5 hole on lower tread adjacent to riser
      }
      const float z = (wx >= 0.10) ? 0.16f : 0.0f;
      obs.push_back(PointObservation{static_cast<float>(wx),
                                     static_cast<float>(wy), z, 1e-4f, 1});
    }
  }

  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 1.0);

  std::shared_lock<std::shared_mutex> lock(grid.mutex());
  double sq_err = 0.0;
  int filled_cnt = 0;
  for (double wx = -0.04; wx <= 0.041; wx += 0.02) {
    for (double wy = -0.04; wy <= 0.041; wy += 0.02) {
      float z = 0.0f, var = 0.0f;
      bool is_raw = false;
      ASSERT_TRUE(grid.queryRawOrFilledWorld(wx, wy, z, var, is_raw));
      EXPECT_FALSE(is_raw);
      sq_err += z * z;
      ++filled_cnt;
    }
  }
  EXPECT_EQ(filled_cnt, 25);
  EXPECT_LT(std::sqrt(sq_err / filled_cnt), 0.01);

  // Exterior beyond observed region should NOT leak endlessly.
  float z_ext = 0.0f, var_ext = 0.0f;
  bool raw_ext = false;
  EXPECT_FALSE(grid.queryRawOrFilledWorld(0.95, 0.95, z_ext, var_ext, raw_ext));
}

TEST(StairElevationCoreTest, SlalomPoleDetectionAndDriftRecovery) {
  GridConfig cfg;
  cfg.length_x = 4.0;
  cfg.length_y = 4.0;
  cfg.resolution = 0.02;
  cfg.enable_ray_cleanup = false;
  cfg.spike_max_support_neighbors = 0;

  RollingElevationGrid grid(cfg);
  const auto true_poles = PoleMatcherConfig::defaultRc2027SlalomPoles();
  const double drift_dx = 0.08;
  const double drift_dy = -0.06;
  const double drift_dyaw = 4.0 * M_PI / 180.0;
  Eigen::Isometry2d T_odom_map = Eigen::Isometry2d::Identity();
  T_odom_map.linear() = Eigen::Rotation2Dd(drift_dyaw).toRotationMatrix();
  T_odom_map.translation() = Eigen::Vector2d(drift_dx, drift_dy);

  const Eigen::Vector2d true_robot(12.25, 1.35);
  const Eigen::Vector2d odom_robot = T_odom_map * true_robot;
  grid.recenter(odom_robot.x(), odom_robot.y());

  std::vector<PointObservation> obs;
  for (double x = 10.0; x <= 13.4; x += 0.02) {
    for (double y = 0.6; y <= 3.1; y += 0.02) {
      float z = 0.0f;
      for (const auto& tp : true_poles) {
        if ((Eigen::Vector2d(x, y) - tp).norm() <= 0.05) {
          z = 0.10f;
          break;
        }
      }
      const Eigen::Vector2d po = T_odom_map * Eigen::Vector2d(x, y);
      obs.push_back(PointObservation{static_cast<float>(po.x()),
                                     static_cast<float>(po.y()), z, 1e-4f, 2});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(odom_robot.x(), odom_robot.y(), 0.35f),
                      0.35, 1.0);

  GridSnapshot snap;
  grid.snapshot(snap);
  auto det = SlalomPoleMatcher::detectPoles(snap, PoleDetectorConfig{});
  ASSERT_EQ(det.size(), 6u);

  PoleMatcherConfig mcfg;
  mcfg.max_pos_drift = 1.50;
  auto match = SlalomPoleMatcher::matchToTemplate(det, mcfg);
  ASSERT_TRUE(match.valid);
  EXPECT_EQ(match.matched_poles, 6);

  const Eigen::Vector2d recovered_robot = match.T_map_odom * odom_robot;
  EXPECT_LT((recovered_robot - true_robot).norm(), 0.015);
  EXPECT_LT(std::abs(match.dyaw + drift_dyaw) * 180.0 / M_PI, 0.5);
}

TEST(StairElevationCoreTest, HeightLimitFrameOverhangVsSolidWall) {
  GridConfig cfg;
  cfg.length_x = 4.0;
  cfg.length_y = 4.0;
  cfg.resolution = 0.02;
  cfg.enable_ray_cleanup = false;
  cfg.enable_overhang_detection = true;

  RollingElevationGrid grid(cfg);
  grid.recenter(8.5, 1.15);
  std::vector<PointObservation> obs;
  for (double x = 7.5; x <= 9.6; x += 0.02) {
    for (double y = 0.5; y <= 1.8; y += 0.02) {
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), 0.0f, 1e-4f, 2});
    }
  }
  // Overhead 29cm height-limit crossbar at x in [8.44, 8.48], y in [0.75, 1.55]
  // with NO mid-band points (open air underneath).
  for (double x = 8.44; x <= 8.48; x += 0.02) {
    for (double y = 0.75; y <= 1.55; y += 0.02) {
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), 0.29f, 1e-4f, 2});
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), 0.33f, 1e-4f, 2});
    }
  }
  // Solid 8cm-thick, 30cm-tall wall at x in [9.31, 9.39] (has mid-band hits!).
  for (double x = 9.31; x <= 9.39; x += 0.02) {
    for (double y = 0.75; y <= 1.55; y += 0.02) {
      for (double z = 0.05; z <= 0.30; z += 0.04) {
        obs.push_back(PointObservation{static_cast<float>(x),
                                       static_cast<float>(y),
                                       static_cast<float>(z), 1e-4f, 2});
      }
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(8.5f, 1.15f, 0.35f), 0.35, 1.0);

  SamplerConfig scfg;
  scfg.sample_mode = "patch_max";
  scfg.patch_radius_cells = 2;
  scfg.sign_convention = "map_minus_base";

  // Robot directly under 29cm frame: ground stays 0.0m, overhang_detected=true!
  StampedPose p_under;
  p_under.position = Eigen::Vector3d(8.46, 1.15, 0.35);
  HeightScanResult res_under;
  HeightScanSampler::sample(grid, p_under, scfg, res_under);
  EXPECT_TRUE(res_under.overhang_detected);
  EXPECT_NEAR(res_under.min_overhang_clearance, 0.29f, 0.02f);
  EXPECT_NEAR(res_under.world_z[8 * 11 + 5], 0.0f, 0.02f);

  // Solid 8cm wall at x=9.35 must stay in elevation (~0.30m) and NOT trigger overhang!
  float z_wall = 0.0f, var_wall = 0.0f;
  bool is_raw = false;
  {
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    ASSERT_TRUE(grid.queryRawOrFilledWorld(9.35, 1.15, z_wall, var_wall, is_raw));
    EXPECT_GE(z_wall, 0.25f);
    int gx = 0, gy = 0, lx = 0, ly = 0;
    grid.worldToGlobalCell(9.35, 1.15, gx, gy);
    grid.globalCellToLogical(gx, gy, lx, ly);
    float cl = 0.0f;
    EXPECT_FALSE(grid.queryOverhangLogical(lx, ly, cl));
  }
}

TEST(StairElevationCoreTest, SeamlessPatchMaxPreserves10cmPole) {
  GridConfig cfg;
  cfg.length_x = 4.0;
  cfg.length_y = 4.0;
  cfg.resolution = 0.02;
  cfg.enable_ray_cleanup = false;
  cfg.spike_max_support_neighbors = 0;
  RollingElevationGrid grid(cfg);
  grid.recenter(0.0, 0.0);

  // Place a phi 10cm pole right in the dead center between 4 sample grid points (0.25, 0.15).
  std::vector<PointObservation> obs;
  for (double x = -1.0; x <= 1.0; x += 0.02) {
    for (double y = -0.7; y <= 0.7; y += 0.02) {
      const float z =
          (std::hypot(x - 0.25, y - 0.15) <= 0.05) ? 0.10f : 0.0f;
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), z, 1e-4f, 2});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.35f), 0.35, 1.0);

  StampedPose pose;
  pose.position = Eigen::Vector3d(0.0, 0.0, 0.35);
  SamplerConfig scfg;
  scfg.sample_mode = "patch_max";
  scfg.patch_radius_cells = 2;  // 5x5 = 10cm x 10cm seamless tiling
  scfg.sign_convention = "map_minus_base";

  HeightScanResult res;
  HeightScanSampler::sample(grid, pose, scfg, res);
  float max_h = -9.9f;
  for (float wz : res.world_z) {
    max_h = std::max(max_h, wz);
  }
  EXPECT_GE(max_h, 0.08f);
}

TEST(StairElevationCoreTest, PerformanceAndMemoryBenchmark) {
  RollingElevationGrid grid;
  grid.recenter(0.0, 0.0);

  CameraIntrinsics K{200.f, 200.f, 160.f, 100.f, 320, 200, true};
  DepthConfig dcfg;
  dcfg.stride = 2;  // 160x100 = 16,000 sampled pixels
  std::vector<uint16_t> depth_mm(320 * 200, 1200);
  std::vector<PointObservation> obs;

  StampedPose pose;
  pose.position = Eigen::Vector3d(0.0, 0.0, 0.5);
  SamplerConfig scfg;
  HeightScanResult res;

  double total_depth_ms = 0.0;
  double total_sample_ms = 0.0;
  constexpr int kIters = 50;

  for (int k = 0; k < kIters; ++k) {
    const auto t0 = std::chrono::steady_clock::now();
    projectDepth16U(depth_mm.data(), K.width, K.height, K.width, K,
                    Eigen::Isometry3d::Identity(), dcfg, obs);
    grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5,
                        1.0 + 0.02 * k);
    const auto t1 = std::chrono::steady_clock::now();
    HeightScanSampler::sample(grid, pose, scfg, res);
    const auto t2 = std::chrono::steady_clock::now();

    total_depth_ms +=
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    total_sample_ms +=
        std::chrono::duration<double, std::milli>(t2 - t1).count();
  }

  const double avg_depth_ms = total_depth_ms / kIters;
  const double avg_sample_ms = total_sample_ms / kIters;
  std::cout << "[BENCHMARK] avg depth+integrate: " << avg_depth_ms
            << " ms, avg 17x11 sample: " << avg_sample_ms
            << " ms, Cell sizeof: " << sizeof(Cell) << " bytes\n";

  EXPECT_LT(avg_depth_ms, 5.0);
  EXPECT_LT(avg_sample_ms, 0.5);
}

TEST(StairElevationCoreTest, SelfFilterRejectsBodyAndLegsPreservesTerrainAndPoles) {
  SelfFilterConfig sfc;
  sfc.enable = true;
  sfc.min_x = -0.42f;
  sfc.max_x = 0.42f;
  sfc.min_y = -0.26f;
  sfc.max_y = 0.26f;
  sfc.min_z = -0.45f;
  sfc.max_z = 0.25f;

  // Points on torso and swinging legs must be rejected.
  EXPECT_TRUE(isPointInsideSelfFilter(Eigen::Vector3f(0.0f, 0.0f, 0.05f), sfc));
  EXPECT_TRUE(isPointInsideSelfFilter(Eigen::Vector3f(0.28f, 0.18f, -0.32f), sfc));
  EXPECT_TRUE(isPointInsideSelfFilter(Eigen::Vector3f(-0.35f, -0.20f, -0.40f), sfc));

  // Stair tread / pole points outside robot footprint must be kept.
  EXPECT_FALSE(isPointInsideSelfFilter(Eigen::Vector3f(0.65f, 0.0f, -0.20f), sfc));
  EXPECT_FALSE(isPointInsideSelfFilter(Eigen::Vector3f(0.10f, 0.40f, -0.10f), sfc));
  EXPECT_FALSE(isPointInsideSelfFilter(Eigen::Vector3f(-0.60f, 0.0f, -0.30f), sfc));

  // Verify disabling self filter keeps all points.
  sfc.enable = false;
  EXPECT_FALSE(isPointInsideSelfFilter(Eigen::Vector3f(0.0f, 0.0f, 0.05f), sfc));
}

TEST(StairElevationCoreTest, StudentContractIndexScaleAndMiss) {
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = false;
  gcfg.enable_hole_fill = false;
  RollingElevationGrid grid(gcfg);
  grid.recenter(0.0, 0.0);

  // Build flat floor at z=0.0 across [-0.9..+0.9] x [-0.6..+0.6], EXCEPT:
  // - leave [0.0..0.1] x [0.0..0.1] unobserved? Instead test >5m miss and outer unobserved cell:
  // - place a raised 0.40m box (above base_z=0.28 -> negative scan!) at (x=+0.50, y=+0.30).
  std::vector<PointObservation> obs;
  for (double x = -0.85; x <= 0.85; x += 0.02) {
    for (double y = -0.55; y <= 0.55; y += 0.02) {
      // Leave x in [-0.82,-0.78], y in [-0.52,-0.48] unobserved (idx 0 at (-0.8,-0.5)).
      if (x < -0.75 && y < -0.45) {
        continue;
      }
      float z = 0.0f;
      if (std::abs(x - 0.50) <= 0.06 && std::abs(y - 0.30) <= 0.06) {
        z = 0.40f;  // higher than base_z=0.28 -> raw_h = -0.12 -> scan = -0.024
      }
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), z, 1e-4f, 1});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.28f), 0.28, 1.0);

  StampedPose pose;
  pose.position = Eigen::Vector3d(0.0, 0.0, 0.28);

  SamplerConfig scfg;
  scfg.row_major = false;  // iy * 17 + ix
  scfg.sample_mode = "bilinear";
  scfg.sign_convention = "base_minus_map";
  scfg.height_offset = 0.0f;
  scfg.height_scale = 0.2f;
  scfg.max_ray_dist = 5.0f;
  scfg.miss_value = 1.0f;
  scfg.use_miss_value_on_unobserved = true;
  scfg.fallback_search_radius_cells = 0;

  HeightScanResult res;
  HeightScanSampler::sample(grid, pose, scfg, res);

  // Unobserved corner (ix=0, iy=0) -> idx 0 must be miss_value = 1.0
  EXPECT_EQ(res.validity[0], 0);
  EXPECT_NEAR(res.heights[0], 1.0f, 1e-5f);

  // Center flat floor (x=0.0 -> ix=8, y=0.0 -> iy=5) -> idx = 5*17 + 8 = 93 -> +0.28 * 0.2 = +0.056
  const int idx_center = 5 * 17 + 8;
  EXPECT_EQ(res.validity[idx_center], 2);
  EXPECT_NEAR(res.heights[idx_center], 0.056f, 1e-4f);

  // Raised obstacle at (x=+0.5 -> ix=13, y=+0.3 -> iy=8) -> idx = 8*17 + 13 = 149 -> -0.12 * 0.2 = -0.024
  const int idx_box = 8 * 17 + 13;
  EXPECT_NEAR(res.heights[idx_box], -0.024f, 2e-3f);
  EXPECT_NEAR(res.world_x[idx_box], 0.50f, 1e-4f);
  EXPECT_NEAR(res.world_y[idx_box], 0.30f, 1e-4f);
}

TEST(StairElevationCoreTest, GoalFlatPatchHeightSampling) {
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = false;
  RollingElevationGrid grid(gcfg);
  grid.recenter(0.0, 0.0);

  std::vector<PointObservation> obs;
  for (double x = 0.70; x <= 1.30; x += 0.02) {
    for (double y = -0.30; y <= 0.30; y += 0.02) {
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), 0.36f, 1e-4f, 1});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.35f), 0.35, 1.0);

  float patch_z = 0.0f;
  EXPECT_TRUE(HeightScanSampler::sampleGoalFlatPatch(grid, 1.0, 0.0, 0.20, patch_z));
  EXPECT_NEAR(patch_z, 0.36f, 1e-3f);

  EXPECT_FALSE(HeightScanSampler::sampleGoalFlatPatch(grid, -1.5, 1.5, 0.20, patch_z));
}

TEST(StairElevationCoreTest, FootprintPriorSeedsOnlyInvalidCells) {
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = false;
  gcfg.enable_hole_fill = false;
  RollingElevationGrid grid(gcfg);
  grid.recenter(0.0, 0.0);

  // Place a real 4cm x 4cm obstacle patch inside the footprint around (0.11, 0.01)..(0.13, 0.03).
  std::vector<PointObservation> obs{
      PointObservation{0.11f, 0.01f, 0.12f, 1e-4f, 1},
      PointObservation{0.13f, 0.01f, 0.12f, 1e-4f, 1},
      PointObservation{0.11f, 0.03f, 0.12f, 1e-4f, 1},
      PointObservation{0.13f, 0.03f, 0.12f, 1e-4f, 1},
  };
  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.35f), 0.35, 1.0);
  grid.seedFootprintPrior(0.0, 0.0, 0.40, 0.25, 0.0f, 0.02f, 1.1);

  float z = 0.0f, var = 0.0f;
  bool is_raw = false;
  std::shared_lock<std::shared_mutex> lock(grid.mutex());
  ASSERT_TRUE(grid.queryRawOrFilledWorld(0.11, 0.01, z, var, is_raw));
  EXPECT_NEAR(z, 0.12f, 1e-3f);  // Existing hit preserved!
  ASSERT_TRUE(grid.queryRawOrFilledWorld(0.01, 0.01, z, var, is_raw));
  EXPECT_NEAR(z, 0.00f, 1e-3f);  // Blind footprint cell seeded to floor prior
}

TEST(StairElevationCoreTest, GullyEdgeNoBridgeOnHoleFill) {
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = false;
  gcfg.enable_spike_filter = false;
  gcfg.enable_hole_fill = true;
  gcfg.hole_fill_min_neighbors = 3;
  gcfg.hole_fill_iterations = 2;
  gcfg.hole_fill_require_opposite_support = true;
  RollingElevationGrid grid(gcfg);
  grid.recenter(0.0, 0.0);

  // Two 0.36m platforms separated by a 0.36m unobserved gully x in [0.0, 0.36].
  std::vector<PointObservation> obs;
  for (double y = -0.50; y <= 0.50; y += 0.02) {
    for (double x = -0.60; x < 0.00; x += 0.02) {
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), 0.36f, 1e-4f, 1});
    }
    for (double x = 0.36; x <= 0.90; x += 0.02) {
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), 0.36f, 1e-4f, 1});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.70f), 0.70, 1.0);

  float z = 0.0f, var = 0.0f;
  bool is_raw = false;
  std::shared_lock<std::shared_mutex> lock(grid.mutex());
  // Cell just outside platform edge inside gully (x=0.03) must stay invalid!
  EXPECT_FALSE(grid.queryRawOrFilledWorld(0.03, 0.0, z, var, is_raw));
  EXPECT_FALSE(grid.queryRawOrFilledWorld(0.33, 0.0, z, var, is_raw));
}

TEST(StairElevationCoreTest, PlumPileNoInflationBilinear) {
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = false;
  gcfg.enable_hole_fill = false;
  RollingElevationGrid grid(gcfg);
  grid.recenter(0.0, 0.0);

  // 20cm x 20cm plum pile (height 0.25m) centered at (0.40, 0.0) surrounded by floor 0.0m.
  std::vector<PointObservation> obs;
  for (double x = -0.90; x <= 0.90; x += 0.02) {
    for (double y = -0.60; y <= 0.60; y += 0.02) {
      const float z =
          (std::abs(x - 0.40) <= 0.10 && std::abs(y) <= 0.10) ? 0.25f : 0.0f;
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), z, 1e-4f, 1});
    }
  }
  grid.integrateFrame(obs, Eigen::Vector3f(0.0f, 0.0f, 0.50f), 0.50, 1.0);

  StampedPose pose;
  pose.position = Eigen::Vector3d(0.0, 0.0, 0.50);
  SamplerConfig scfg;
  scfg.row_major = false;
  scfg.sample_mode = "bilinear";
  scfg.sign_convention = "map_minus_base";

  HeightScanResult res;
  HeightScanSampler::sample(grid, pose, scfg, res);

  // At x=0.40 -> ix=12, y=0.0 -> iy=5 (on pile) => ~0.25m
  EXPECT_NEAR(res.world_z[5 * 17 + 12], 0.25f, 0.02f);
  // Neighboring sample at x=0.20 -> ix=10, y=0.0 -> iy=5 (floor gap 10cm from pile edge) => ~0.0m
  EXPECT_NEAR(res.world_z[5 * 17 + 10], 0.0f, 0.02f);
  // Diagonal sample at x=0.60 -> ix=14, y=0.2 -> iy=6 => ~0.0m
  EXPECT_NEAR(res.world_z[6 * 17 + 14], 0.0f, 0.02f);
}

TEST(StairElevationCoreTest, DepthSingleFrameCannotOverwriteLidarAndNeedsConfirm) {
  GridConfig gcfg;
  gcfg.length_x = 2.0;
  gcfg.length_y = 2.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = false;
  gcfg.enable_hole_fill = false;
  gcfg.candidate_confirm_hits = 2;
  gcfg.single_frame_confirm_points = 3;
  gcfg.single_frame_lidar_only = true;
  gcfg.depth_init_confirm_hits = 2;
  RollingElevationGrid grid(gcfg);
  grid.recenter(0.0, 0.0);

  // Frame 1: LiDAR observes valid cell A=(0.21, 0.01) at z=0.00.
  std::vector<PointObservation> lidar_obs{
      PointObservation{0.21f, 0.01f, 0.00f, 0.0002f, 1},
  };
  grid.integrateFrame(lidar_obs, Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 1.0);

  // Frame 2: Single noisy depth frame tries 4 points at z=0.25 on cell A AND 1 point at unobserved B=(0.31, 0.01).
  std::vector<PointObservation> depth_noise{
      PointObservation{0.21f, 0.01f, 0.25f, 0.0001f, 2},
      PointObservation{0.21f, 0.01f, 0.25f, 0.0001f, 2},
      PointObservation{0.21f, 0.01f, 0.25f, 0.0001f, 2},
      PointObservation{0.21f, 0.01f, 0.25f, 0.0001f, 2},
      PointObservation{0.31f, 0.01f, 0.18f, 0.0001f, 2},
  };
  grid.integrateFrame(depth_noise, Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 1.03);

  float z = 0.0f, var = 0.0f;
  bool is_raw = false;
  {
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    ASSERT_TRUE(grid.queryRawOrFilledWorld(0.21, 0.01, z, var, is_raw));
    EXPECT_NEAR(z, 0.00f, 1e-3f);  // Not overwritten by single depth frame!
    EXPECT_FALSE(grid.queryRawOrFilledWorld(0.31, 0.01, z, var, is_raw));  // Needs 2nd confirm
  }

  // Frame 3: Consistent 2nd depth hit on B confirms B.
  std::vector<PointObservation> depth_confirm{
      PointObservation{0.31f, 0.01f, 0.18f, 0.0001f, 2},
  };
  grid.integrateFrame(depth_confirm, Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 1.06);
  {
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    ASSERT_TRUE(grid.queryRawOrFilledWorld(0.31, 0.01, z, var, is_raw));
    EXPECT_NEAR(z, 0.18f, 1e-3f);
  }
}

TEST(StairElevationCoreTest, KalmanProcessNoiseRecoversZDriftAndDepthZeroBorderErosion) {
  GridConfig gcfg;
  gcfg.length_x = 2.0;
  gcfg.length_y = 2.0;
  gcfg.resolution = 0.02;
  gcfg.min_variance = 1e-4f;
  gcfg.max_variance = 0.05f;
  gcfg.process_noise_per_sec = 0.0005f;
  gcfg.enable_ray_cleanup = false;
  gcfg.enable_hole_fill = false;
  RollingElevationGrid grid(gcfg);
  grid.recenter(0.0, 0.0);

  // Lock cell tightly at z=0.00 around t=1.0s.
  for (int i = 0; i < 10; ++i) {
    grid.integrateFrame({PointObservation{0.21f, 0.01f, 0.00f, 1e-4f, 1}},
                        Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 1.0 + 0.05 * i);
  }
  // 2 seconds later, Z drifted smoothly by 2cm -> process noise should allow tracking.
  grid.integrateFrame({PointObservation{0.21f, 0.01f, 0.02f, 2e-4f, 1}},
                      Eigen::Vector3f(0.0f, 0.0f, 0.5f), 0.5, 3.5);
  {
    float z = 0.0f, var = 0.0f;
    bool is_raw = false;
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    ASSERT_TRUE(grid.queryRawOrFilledWorld(0.21, 0.01, z, var, is_raw));
    EXPECT_GT(z, 0.014f);
  }

  // Depth zero-border erosion: 10x10 depth image with a zero hole in the middle.
  CameraIntrinsics K{200.f, 200.f, 5.f, 5.f, 10, 10, true};
  std::vector<uint16_t> img(100, 1000);
  img[4 * 10 + 4] = 0;  // zero hole at (u=4, v=4)
  DepthConfig dcfg;
  dcfg.stride = 1;
  dcfg.erode_invalid_border = true;
  dcfg.min_valid_pixel_ratio = 0.01f;
  std::vector<PointObservation> obs;
  auto stats = projectDepth16U(img.data(), 10, 10, 10, K,
                               Eigen::Isometry3d::Identity(), dcfg, obs);
  EXPECT_FALSE(stats.degraded);
  // 1 zero pixel + its 4 valid neighbors eroded = 5 pixels removed from 100 -> 95 remaining.
  EXPECT_EQ(stats.output_points, 95u);
}

TEST(StairElevationCoreTest, StaleOverhangClearedWhenGroundRises) {
  GridConfig cfg;
  cfg.length_x = 4.0;
  cfg.length_y = 4.0;
  cfg.resolution = 0.02;
  cfg.enable_ray_cleanup = false;
  cfg.enable_hole_fill = false;
  cfg.enable_overhang_detection = true;
  cfg.overhang_min_clearance = 0.18f;
  cfg.overhang_max_clearance = 0.65f;
  cfg.single_frame_confirm_points = 4;
  cfg.single_frame_lidar_only = true;

  RollingElevationGrid grid(cfg);
  grid.recenter(0.0, 0.0);

  // Frame 1: ground at z=0.00 and overhang crossbar at z=0.30 in cell (0.21, 0.01).
  std::vector<PointObservation> frame1{
      PointObservation{0.21f, 0.01f, 0.00f, 1e-4f, 1},
      PointObservation{0.21f, 0.01f, 0.30f, 1e-4f, 1},
  };
  grid.integrateFrame(frame1, Eigen::Vector3f(0.0f, 0.0f, 0.35f), 0.35, 1.0);

  int gx = 0, gy = 0, lx = 0, ly = 0;
  float cl = 0.0f;
  {
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    ASSERT_TRUE(grid.worldToGlobalCell(0.21, 0.01, gx, gy));
    ASSERT_TRUE(grid.globalCellToLogical(gx, gy, lx, ly));
    ASSERT_TRUE(grid.queryOverhangLogical(lx, ly, cl));
    EXPECT_NEAR(cl, 0.30f, 0.01f);
  }

  // Subsequent frames: ground rises smoothly in 4cm steps (below 5cm mid_band_margin,
  // e.g. Z drift / ramp) until c.z exceeds the old overhang_z=0.30 -> stale overhang must clear!
  for (int step = 1; step <= 8; ++step) {
    const float gz = 0.04f * static_cast<float>(step);
    std::vector<PointObservation> ramp{
        PointObservation{0.21f, 0.01f, gz, 1e-4f, 1},
        PointObservation{0.21f, 0.01f, gz, 1e-4f, 1},
        PointObservation{0.21f, 0.01f, gz, 1e-4f, 1},
        PointObservation{0.21f, 0.01f, gz, 1e-4f, 1},
    };
    grid.integrateFrame(ramp, Eigen::Vector3f(0.0f, 0.0f, 0.35f + gz),
                        0.35 + gz, 1.0 + 0.1 * step);
  }

  float z = 0.0f, var = 0.0f;
  bool is_raw = false;
  {
    std::shared_lock<std::shared_mutex> lock(grid.mutex());
    ASSERT_TRUE(grid.queryRawOrFilledWorld(0.21, 0.01, z, var, is_raw));
    EXPECT_GE(z, 0.28f);
    EXPECT_FALSE(grid.queryOverhangLogical(lx, ly, cl));
  }
}
