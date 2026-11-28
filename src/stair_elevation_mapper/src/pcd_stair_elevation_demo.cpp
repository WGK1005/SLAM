#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "stair_elevation_mapper/height_scan_sampler.hpp"
#include "stair_elevation_mapper/pose_ring_buffer.hpp"
#include "stair_elevation_mapper/rolling_elevation_grid.hpp"

using namespace stair_elevation_mapper;

namespace {

bool loadBinaryXYZRGBPcd(const std::string& path,
                          std::vector<Eigen::Vector3f>& out_pts) {
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs.is_open()) {
    std::cerr << "Failed to open PCD: " << path << "\n";
    return false;
  }

  std::size_t num_points = 0;
  std::size_t num_fields = 0;
  bool is_binary = false;
  std::string line;
  while (std::getline(ifs, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    std::istringstream iss(line);
    std::string key;
    iss >> key;
    if (key == "FIELDS") {
      std::string f;
      while (iss >> f) {
        ++num_fields;
      }
    } else if (key == "POINTS") {
      iss >> num_points;
    } else if (key == "DATA") {
      std::string mode;
      iss >> mode;
      is_binary = (mode == "binary");
      break;
    }
  }

  if (!is_binary || num_points == 0 || num_fields < 3) {
    std::cerr << "Unsupported PCD header (binary=" << is_binary
              << ", points=" << num_points << ", fields=" << num_fields << ")\n";
    return false;
  }

  std::vector<float> buf(num_points * num_fields);
  ifs.read(reinterpret_cast<char*>(buf.data()),
           static_cast<std::streamsize>(buf.size() * sizeof(float)));
  if (!ifs) {
    std::cerr << "Failed to read full binary PCD payload.\n";
    return false;
  }

  out_pts.clear();
  out_pts.reserve(num_points);
  for (std::size_t i = 0; i < num_points; ++i) {
    const float x = buf[i * num_fields + 0];
    const float y = buf[i * num_fields + 1];
    const float z = buf[i * num_fields + 2];
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      out_pts.emplace_back(x, y, z);
    }
  }
  return true;
}

double estimateFloorZ(const std::vector<Eigen::Vector3f>& pts, double rx,
                      double ry, double z_prev) {
  std::vector<float> zs;
  zs.reserve(512);
  for (const auto& p : pts) {
    if (std::abs(p.x() - rx) < 0.15 && std::abs(p.y() - ry) < 0.25 &&
        p.z() < z_prev + 0.50) {
      zs.push_back(p.z());
    }
  }
  if (zs.empty()) {
    return z_prev;
  }
  std::sort(zs.begin(), zs.end());
  const std::size_t idx =
      static_cast<std::size_t>(std::floor(0.15 * (zs.size() - 1)));
  return static_cast<double>(zs[idx]);
}

}  // namespace

int main(int argc, char** argv) {
  const std::string pcd_path =
      (argc > 1) ? argv[1]
                 : "/home/wgk/maps/outdoor_1122_1949/all_clean_15mm.pcd";
  const std::string out_prefix =
      (argc > 2) ? argv[2] : "/tmp/mid70_stair_out";

  std::vector<Eigen::Vector3f> pts;
  if (!loadBinaryXYZRGBPcd(pcd_path, pts)) {
    return 1;
  }
  std::cout << "Loaded " << pts.size() << " points from " << pcd_path << "\n";

  GridConfig gcfg;
  gcfg.length_x = 4.0;
  gcfg.length_y = 4.0;
  gcfg.resolution = 0.02;
  gcfg.min_rel_z = -1.20f;
  gcfg.max_rel_z = 0.65f;
  gcfg.intra_cell_percentile = 0.75f;
  gcfg.enable_ray_cleanup = false;  // Pre-merged clean map
  gcfg.enable_spike_filter = true;
  gcfg.enable_hole_fill = true;
  RollingElevationGrid grid(gcfg);

  SamplerConfig scfg;
  scfg.sample_mode = "patch_percentile";
  scfg.patch_radius_cells = 1;
  scfg.patch_percentile = 0.75f;
  scfg.sign_convention = "map_minus_base";
  scfg.clip_min = -1.5f;
  scfg.clip_max = 1.5f;

  // Stitched 2cm map across full first stair flight: x in [1.5, 6.8], y in [-1.7, 0.2]
  const double st_x0 = 1.50, st_x1 = 6.80;
  const double st_y0 = -1.70, st_y1 = 0.20;
  const double st_res = 0.02;
  const int st_nx = static_cast<int>(std::round((st_x1 - st_x0) / st_res));
  const int st_ny = static_cast<int>(std::round((st_y1 - st_y0) / st_res));
  std::vector<float> stitched_z(st_nx * st_ny,
                                std::numeric_limits<float>::quiet_NaN());
  std::vector<uint8_t> stitched_val(st_nx * st_ny, 0);

  std::ofstream poses_ofs(out_prefix + "_poses.csv");
  poses_ofs << "step,x,y,base_z,z_floor,pitch_deg,valid_ratio\n";

  std::ofstream scans_ofs(out_prefix + "_scans.csv");
  scans_ofs << "snapshot,robot_x,robot_y,base_z,ix,iy,wx,wy,world_z,rel_h,validity\n";

  double z_floor = -0.26;
  const double ry = -0.82;
  double integrate_ms_sum = 0.0;
  double sample_ms_sum = 0.0;
  int total_nans = 0;

  std::vector<PointObservation> obs;
  obs.reserve(60000);
  GridSnapshot snap;

  constexpr int kSteps = 85;  // x = 1.80 -> 6.00 (0.05m step)
  for (int step = 0; step < kSteps; ++step) {
    const double rx = 1.80 + step * 0.05;
    z_floor = estimateFloorZ(pts, rx, ry, z_floor);
    const double base_z = z_floor + 0.42;
    const double pitch = (rx >= 3.05) ? (-26.0 * M_PI / 180.0) : 0.0;

    grid.recenter(rx, ry);
    obs.clear();
    for (const auto& p : pts) {
      const float dx = p.x() - static_cast<float>(rx);
      const float dy = p.y() - static_cast<float>(ry);
      if (dx * dx + dy * dy <= 9.0f) {  // 3.0m sensor range
        obs.push_back(PointObservation{p.x(), p.y(), p.z(), 0.0004f, 1});
      }
    }

    const auto t0 = std::chrono::steady_clock::now();
    grid.integrateFrame(obs, Eigen::Vector3f(rx, ry, base_z), base_z,
                        1.0 + 0.1 * step);
    const auto t1 = std::chrono::steady_clock::now();

    StampedPose pose;
    pose.stamp_sec = 1.0 + 0.1 * step;
    pose.position = Eigen::Vector3d(rx, ry, base_z);
    pose.orientation =
        Eigen::Quaterniond(Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));

    HeightScanResult res;
    HeightScanSampler::sample(grid, pose, scfg, res);
    const auto t2 = std::chrono::steady_clock::now();

    integrate_ms_sum +=
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    sample_ms_sum +=
        std::chrono::duration<double, std::milli>(t2 - t1).count();

    for (float h : res.heights) {
      if (!std::isfinite(h)) {
        ++total_nans;
      }
    }

    poses_ofs << step << "," << rx << "," << ry << "," << base_z << ","
              << z_floor << "," << (pitch * 180.0 / M_PI) << ","
              << res.valid_ratio << "\n";

    // Merge current 2cm snapshot into stitched full-flight map.
    grid.snapshot(snap);
    const double gx0 = snap.center_x - 0.5 * snap.nx * snap.resolution +
                       0.5 * snap.resolution;
    const double gy0 = snap.center_y - 0.5 * snap.ny * snap.resolution +
                       0.5 * snap.resolution;
    for (int ly = 0; ly < snap.ny; ++ly) {
      const double wy = gy0 + ly * snap.resolution;
      const int sy = static_cast<int>(std::floor((wy - st_y0) / st_res));
      if (sy < 0 || sy >= st_ny) {
        continue;
      }
      for (int lx = 0; lx < snap.nx; ++lx) {
        const std::size_t sidx = static_cast<std::size_t>(ly) * snap.nx + lx;
        if (snap.validity[sidx] == 0 || !std::isfinite(snap.elevation[sidx])) {
          continue;
        }
        const double wx = gx0 + lx * snap.resolution;
        const int sx = static_cast<int>(std::floor((wx - st_x0) / st_res));
        if (sx < 0 || sx >= st_nx) {
          continue;
        }
        const std::size_t dst = static_cast<std::size_t>(sy) * st_nx + sx;
        if (snap.validity[sidx] >= stitched_val[dst]) {
          stitched_z[dst] = snap.elevation[sidx];
          stitched_val[dst] = snap.validity[sidx];
        }
      }
    }

    std::string snap_name;
    if (step == 24) {
      snap_name = "entry";
    } else if (step == 56) {
      snap_name = "mid_climb";
    } else if (step == 80) {
      snap_name = "upper_climb";
    }
    if (!snap_name.empty()) {
      for (int ix = 0; ix < 17; ++ix) {
        for (int iy = 0; iy < 11; ++iy) {
          const int idx = ix * 11 + iy;
          scans_ofs << snap_name << "," << rx << "," << ry << "," << base_z
                    << "," << ix << "," << iy << "," << res.world_x[idx] << ","
                    << res.world_y[idx] << "," << res.world_z[idx] << ","
                    << res.heights[idx] << ","
                    << static_cast<int>(res.validity[idx]) << "\n";
        }
      }
      std::cout << "[Snapshot " << snap_name << "] x=" << rx
                << " base_z=" << base_z
                << " valid_ratio=" << (res.valid_ratio * 100.0f) << "%\n";
    }
  }

  std::ofstream grid_ofs(out_prefix + "_full_grid.csv");
  grid_ofs << "wx,wy,elevation,validity\n";
  std::ofstream prof_ofs(out_prefix + "_profile.csv");
  prof_ofs << "wx,elevation,validity\n";
  const int center_sy = static_cast<int>(std::floor((ry - st_y0) / st_res));

  for (int sy = 0; sy < st_ny; ++sy) {
    const double wy = st_y0 + (sy + 0.5) * st_res;
    for (int sx = 0; sx < st_nx; ++sx) {
      const std::size_t idx = static_cast<std::size_t>(sy) * st_nx + sx;
      if (stitched_val[idx] == 0) {
        continue;
      }
      const double wx = st_x0 + (sx + 0.5) * st_res;
      grid_ofs << wx << "," << wy << "," << stitched_z[idx] << ","
               << static_cast<int>(stitched_val[idx]) << "\n";
      if (sy == center_sy) {
        prof_ofs << wx << "," << stitched_z[idx] << ","
                 << static_cast<int>(stitched_val[idx]) << "\n";
      }
    }
  }

  std::cout << "Done! avg integrate: " << (integrate_ms_sum / kSteps)
            << " ms, avg 17x11 sample: " << (sample_ms_sum / kSteps)
            << " ms, total NaNs: " << total_nans << "\n";
  return 0;
}
