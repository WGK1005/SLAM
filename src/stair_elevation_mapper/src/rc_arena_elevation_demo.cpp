#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "stair_elevation_mapper/height_scan_sampler.hpp"
#include "stair_elevation_mapper/pose_ring_buffer.hpp"
#include "stair_elevation_mapper/rolling_elevation_grid.hpp"
#include "stair_elevation_mapper/slalom_pole_matcher.hpp"

using namespace stair_elevation_mapper;

namespace {

// Simulate dense LiDAR + 100Q depth observations over RC 2027 obstacles.
void generateFloorObservations(double x0, double x1, double y0, double y1,
                               double step, float var,
                               std::vector<PointObservation>& obs,
                               std::mt19937& rng) {
  std::normal_distribution<float> noise(0.0f, 0.002f);
  for (double x = x0; x <= x1; x += step) {
    for (double y = y0; y <= y1; y += step) {
      obs.push_back(PointObservation{static_cast<float>(x),
                                     static_cast<float>(y), noise(rng), var, 2});
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out_prefix =
      (argc > 1) ? argv[1] : "/tmp/rc_2027_demo";

  std::mt19937 rng(42);
  std::normal_distribution<float> noise(0.0f, 0.002f);

  // ===========================================================================
  // Part A: Slalom Zone (6 poles phi 10cm x H 10cm @ 900mm L-shape) + Drift Recovery
  // ===========================================================================
  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.enable_ray_cleanup = false;
  gcfg.spike_max_support_neighbors = 0;
  gcfg.enable_hole_fill = true;
  gcfg.hole_fill_min_neighbors = 3;
  gcfg.hole_fill_iterations = 4;
  gcfg.enable_overhang_detection = true;

  RollingElevationGrid slalom_grid(gcfg);
  const Eigen::Vector2d true_robot_slalom(12.25, 1.35);

  // Inject odom drift: robot odom believes pose is drifted by (-0.08, +0.06, -4 deg)
  // so map-frame observations in odom coordinates appear shifted by (+0.08, -0.06, +4 deg)
  const double drift_dx = 0.08;
  const double drift_dy = -0.06;
  const double drift_dyaw = 4.0 * M_PI / 180.0;
  Eigen::Isometry2d T_odom_map = Eigen::Isometry2d::Identity();
  T_odom_map.linear() = Eigen::Rotation2Dd(drift_dyaw).toRotationMatrix();
  T_odom_map.translation() = Eigen::Vector2d(drift_dx, drift_dy);

  const auto true_poles = PoleMatcherConfig::defaultRc2027SlalomPoles();
  std::vector<PointObservation> slalom_obs;

  // Floor in odom frame around robot
  const Eigen::Vector2d odom_robot = T_odom_map * true_robot_slalom;
  slalom_grid.recenter(odom_robot.x(), odom_robot.y());

  for (double x = 9.80; x <= 13.60; x += 0.02) {
    for (double y = 0.50; y <= 3.30; y += 0.02) {
      bool on_pole = false;
      for (const auto& tp : true_poles) {
        if ((Eigen::Vector2d(x, y) - tp).norm() <= 0.05) {
          on_pole = true;
          break;
        }
      }
      const Eigen::Vector2d p_odom = T_odom_map * Eigen::Vector2d(x, y);
      if (on_pole) {
        // Pole top + side points
        slalom_obs.push_back(PointObservation{
            static_cast<float>(p_odom.x()), static_cast<float>(p_odom.y()),
            0.10f + noise(rng), 0.0001f, 2});
        slalom_obs.push_back(PointObservation{
            static_cast<float>(p_odom.x()), static_cast<float>(p_odom.y()),
            0.07f + noise(rng), 0.0001f, 2});
      } else {
        slalom_obs.push_back(PointObservation{
            static_cast<float>(p_odom.x()), static_cast<float>(p_odom.y()),
            noise(rng), 0.0002f, 2});
      }
    }
  }
  slalom_grid.integrateFrame(
      slalom_obs,
      Eigen::Vector3f(static_cast<float>(odom_robot.x()),
                      static_cast<float>(odom_robot.y()), 0.35f),
      0.35, 1.0);

  GridSnapshot slalom_snap;
  slalom_grid.snapshot(slalom_snap);
  auto det_poles = SlalomPoleMatcher::detectPoles(slalom_snap, PoleDetectorConfig{});
  PoleMatcherConfig mcfg;
  mcfg.max_pos_drift = 1.50;  // large global T translation allowed (rotation around origin)
  auto match = SlalomPoleMatcher::matchToTemplate(det_poles, mcfg);

  const Eigen::Vector2d recovered_robot = match.T_map_odom * odom_robot;
  const double res_pos_err = (recovered_robot - true_robot_slalom).norm();
  const double recovered_yaw_err_deg =
      std::abs(match.dyaw + drift_dyaw) * 180.0 / M_PI;

  std::cout << "[Slalom] Detected poles: " << det_poles.size()
            << ", Matched: " << match.matched_poles
            << ", Match RMSE: " << match.rmse_m * 1000.0 << " mm"
            << ", Recovered robot pos err: " << res_pos_err * 1000.0 << " mm"
            << ", yaw err: " << recovered_yaw_err_deg << " deg\n";

  // Sample 17x11 in corrected map frame using patch_max (radius=2 -> 10cm seamless)
  RollingElevationGrid slalom_true_grid(gcfg);
  slalom_true_grid.recenter(true_robot_slalom.x(), true_robot_slalom.y());
  std::vector<PointObservation> true_slalom_obs;
  for (double x = 10.00; x <= 13.50; x += 0.02) {
    for (double y = 0.50; y <= 3.10; y += 0.02) {
      float z = noise(rng);
      for (const auto& tp : true_poles) {
        if ((Eigen::Vector2d(x, y) - tp).norm() <= 0.05) {
          z = 0.10f + noise(rng);
          break;
        }
      }
      true_slalom_obs.push_back(PointObservation{
          static_cast<float>(x), static_cast<float>(y), z, 0.0001f, 2});
    }
  }
  slalom_true_grid.integrateFrame(
      true_slalom_obs,
      Eigen::Vector3f(static_cast<float>(true_robot_slalom.x()),
                      static_cast<float>(true_robot_slalom.y()), 0.35f),
      0.35, 1.0);

  SamplerConfig scfg;
  scfg.sample_mode = "patch_max";
  scfg.patch_radius_cells = 2;
  scfg.sign_convention = "map_minus_base";
  StampedPose p_slalom;
  p_slalom.position = Eigen::Vector3d(true_robot_slalom.x(), true_robot_slalom.y(), 0.35);
  HeightScanResult slalom_scan;
  HeightScanSampler::sample(slalom_true_grid, p_slalom, scfg, slalom_scan);

  // ===========================================================================
  // Part B: 29cm Height-Limit Frame (Overhang) + 8cm High Wall + 20cm Plum Piles
  // ===========================================================================
  RollingElevationGrid obs_grid(gcfg);
  obs_grid.recenter(8.46, 1.15);
  std::vector<PointObservation> frame_obs;
  generateFloorObservations(6.80, 10.20, -0.30, 2.60, 0.02, 0.0002f, frame_obs, rng);

  // Height-limit frame centered at (8.46, 1.15):
  // inner width=0.80, length=0.80, inner height=0.29, tube=0.04
  const double fcx = 8.46, fcy = 1.15, in_w = 0.80, in_l = 0.80, in_h = 0.29, tube = 0.04;
  // 4 solid corner posts (0 -> 0.33m)
  for (int sx : {-1, 1}) {
    for (int sy : {-1, 1}) {
      const double px = fcx + sx * (in_l / 2.0 - tube / 2.0);
      const double py = fcy + sy * (in_w / 2.0 + tube / 2.0);
      for (double x = px - tube / 2.0; x <= px + tube / 2.0; x += 0.015) {
        for (double y = py - tube / 2.0; y <= py + tube / 2.0; y += 0.015) {
          for (double z = 0.02; z <= in_h + tube; z += 0.03) {
            frame_obs.push_back(PointObservation{
                static_cast<float>(x), static_cast<float>(y),
                static_cast<float>(z), 0.0001f, 2});
          }
        }
      }
    }
  }
  // 3 overhead crossbars (z in [0.29, 0.33], open air underneath!)
  for (double xo : {-in_l / 2.0 + tube / 2.0, 0.0, in_l / 2.0 - tube / 2.0}) {
    const double cx = fcx + xo;
    for (double x = cx - tube / 2.0; x <= cx + tube / 2.0; x += 0.015) {
      for (double y = fcy - in_w / 2.0; y <= fcy + in_w / 2.0; y += 0.015) {
        frame_obs.push_back(PointObservation{
            static_cast<float>(x), static_cast<float>(y),
            static_cast<float>(in_h), 0.0001f, 2});
        frame_obs.push_back(PointObservation{
            static_cast<float>(x), static_cast<float>(y),
            static_cast<float>(in_h + tube), 0.0001f, 2});
      }
    }
  }
  // Also place an 8cm-thick, 30cm-tall solid high wall nearby at (9.35, 1.15) to show contrast!
  for (double x = 9.31; x <= 9.39; x += 0.015) {
    for (double y = 0.75; y <= 1.55; y += 0.02) {
      for (double z = 0.02; z <= 0.30; z += 0.03) {
        frame_obs.push_back(PointObservation{
            static_cast<float>(x), static_cast<float>(y),
            static_cast<float>(z), 0.0001f, 2});
      }
    }
  }

  obs_grid.integrateFrame(frame_obs, Eigen::Vector3f(8.46f, 1.15f, 0.35f), 0.35, 1.0);
  GridSnapshot obs_snap;
  obs_grid.snapshot(obs_snap);

  StampedPose p_frame;
  p_frame.position = Eigen::Vector3d(8.46, 1.15, 0.35);
  HeightScanResult frame_scan;
  HeightScanSampler::sample(obs_grid, p_frame, scfg, frame_scan);

  std::cout << "[Height-Limit Frame] overhang_detected="
            << (frame_scan.overhang_detected ? "TRUE" : "FALSE")
            << ", min_overhang_clearance=" << frame_scan.min_overhang_clearance
            << " m\n";

  // Export CSVs for plotting
  {
    std::ofstream f(out_prefix + "_slalom_grid.csv");
    f << "wx,wy,elevation,validity\n";
    const double x0 = slalom_snap.center_x - 0.5 * slalom_snap.nx * slalom_snap.resolution + 0.5 * slalom_snap.resolution;
    const double y0 = slalom_snap.center_y - 0.5 * slalom_snap.ny * slalom_snap.resolution + 0.5 * slalom_snap.resolution;
    for (int ly = 0; ly < slalom_snap.ny; ++ly) {
      for (int lx = 0; lx < slalom_snap.nx; ++lx) {
        const std::size_t i = static_cast<std::size_t>(ly) * slalom_snap.nx + lx;
        if (slalom_snap.validity[i] > 0) {
          f << (x0 + lx * slalom_snap.resolution) << ","
            << (y0 + ly * slalom_snap.resolution) << ","
            << slalom_snap.elevation[i] << ","
            << static_cast<int>(slalom_snap.validity[i]) << "\n";
        }
      }
    }
  }
  {
    std::ofstream f(out_prefix + "_slalom_poles.csv");
    f << "kind,x,y\n";
    for (const auto& tp : true_poles) {
      f << "true," << tp.x() << "," << tp.y() << "\n";
    }
    for (const auto& dp : det_poles) {
      f << "detected_odom," << dp.x << "," << dp.y << "\n";
      const Eigen::Vector2d cp = match.T_map_odom * Eigen::Vector2d(dp.x, dp.y);
      f << "corrected_map," << cp.x() << "," << cp.y() << "\n";
    }
  }
  {
    std::ofstream f(out_prefix + "_frame_grid.csv");
    f << "wx,wy,elevation,overhang_clearance\n";
    const double x0 = obs_snap.center_x - 0.5 * obs_snap.nx * obs_snap.resolution + 0.5 * obs_snap.resolution;
    const double y0 = obs_snap.center_y - 0.5 * obs_snap.ny * obs_snap.resolution + 0.5 * obs_snap.resolution;
    for (int ly = 0; ly < obs_snap.ny; ++ly) {
      for (int lx = 0; lx < obs_snap.nx; ++lx) {
        const std::size_t i = static_cast<std::size_t>(ly) * obs_snap.nx + lx;
        if (obs_snap.validity[i] > 0) {
          f << (x0 + lx * obs_snap.resolution) << ","
            << (y0 + ly * obs_snap.resolution) << ","
            << obs_snap.elevation[i] << ","
            << obs_snap.overhang_clearance[i] << "\n";
        }
      }
    }
  }
  {
    std::ofstream f(out_prefix + "_scans.csv");
    f << "scene,ix,iy,wx,wy,rel_h\n";
    for (int ix = 0; ix < 17; ++ix) {
      for (int iy = 0; iy < 11; ++iy) {
        const int idx = ix * 11 + iy;
        f << "slalom," << ix << "," << iy << "," << slalom_scan.world_x[idx] << ","
          << slalom_scan.world_y[idx] << "," << slalom_scan.heights[idx] << "\n";
        f << "frame," << ix << "," << iy << "," << frame_scan.world_x[idx] << ","
          << frame_scan.world_y[idx] << "," << frame_scan.heights[idx] << "\n";
      }
    }
  }
  return 0;
}
