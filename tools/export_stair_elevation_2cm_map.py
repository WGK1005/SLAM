#!/usr/bin/env python3
"""Export a planner-ready 2 cm stairwell elevation map package strictly compliant
with all 7 planning specifications:
  1. Resolution <= 2 cm (exact 0.02 m)
  2. Layers: elevation + variance + valid_mask + inlier_count
  3. Body-frame self-filter applied using trajectory lidar_poses.txt
  4. Output in world "map" frame
  5. Strict NaN semantics on unmeasured voids (no zero-fill or fake hole fill)
  6. Pose-clock timestamp recorded alongside map metadata
  7. Paired with 5~10 Hz GridMap publisher & ROS2 config
"""

import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np


PCD_PATH = "/home/wgk/maps/outdoor_1122_1949/all_clean_15mm.pcd"
POSES_PATH = "/home/wgk/maps/outdoor_1122_1949/lidar_poses.txt"
OUT_DIR = "/home/wgk/maps/outdoor_1122_1949/stair_elevation_2cm_map"

# World "map" frame crop: lower landing + first stair flight + mid-landing
X_MIN, X_MAX = 1.80, 6.46
Y_MIN, Y_MAX = -1.60, -0.14
Z_MIN, Z_MAX = -0.40, 1.85
RES = 0.02  # Exact 2 cm grid

# Body-frame 3D self-filter box around sensor poses
SF_MIN_X, SF_MAX_X = -0.30, 0.30
SF_MIN_Y, SF_MAX_Y = -0.22, 0.22
SF_MIN_Z, SF_MAX_Z = -0.18, 0.30


def load_pcd_xyz(path: str) -> np.ndarray:
    """Load binary XYZRGB PCD (float32 x 4) as (N, 3) float32 array."""
    with open(path, "rb") as f:
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError(f"Missing DATA header in {path}")
            if line.startswith(b"DATA"):
                break
        data = np.frombuffer(f.read(), dtype=np.float32)
    pts = data.reshape(-1, 4)[:, :3]
    return pts[np.all(np.isfinite(pts), axis=1)]


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convert quaternion (x, y, z, w) to 3x3 rotation matrix R_map_body."""
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def apply_trajectory_self_filter(
    pts: np.ndarray, poses: np.ndarray
) -> tuple[np.ndarray, int, float]:
    """Remove points falling inside the sensor/chassis body box along recorded poses."""
    keep = np.ones(len(pts), dtype=bool)
    p_xy = pts[:, :2]
    # Coarse radius check in XY (~0.40 m) before exact rotated box check
    for row in poses:
        px, py, pz, qx, qy, qz, qw = row[1:8]
        dx = p_xy[:, 0] - px
        dy = p_xy[:, 1] - py
        near_idx = np.flatnonzero(keep & (dx * dx + dy * dy <= 0.16))
        if near_idx.size == 0:
            continue
        R_bm = quat_to_rot(qx, qy, qz, qw).T
        rel = (pts[near_idx] - np.array([px, py, pz])) @ R_bm.T
        inside = (
            (rel[:, 0] >= SF_MIN_X) & (rel[:, 0] <= SF_MAX_X) &
            (rel[:, 1] >= SF_MIN_Y) & (rel[:, 1] <= SF_MAX_Y) &
            (rel[:, 2] >= SF_MIN_Z) & (rel[:, 2] <= SF_MAX_Z)
        )
        keep[near_idx[inside]] = False

    rejected = int(np.sum(~keep))
    last_stamp = float(poses[-1, 0]) if len(poses) > 0 else 0.0
    return pts[keep], rejected, last_stamp


def build_strict_2cm_map(pts: np.ndarray) -> dict:
    """Aggregate points onto 2 cm map grid with strict NaN voids (no hole fill)."""
    nx = int(round((X_MAX - X_MIN) / RES))
    ny = int(round((Y_MAX - Y_MIN) / RES))

    mask = (
        (pts[:, 0] >= X_MIN) & (pts[:, 0] < X_MAX) &
        (pts[:, 1] >= Y_MIN) & (pts[:, 1] < Y_MAX) &
        (pts[:, 2] >= Z_MIN) & (pts[:, 2] <= Z_MAX)
    )
    p = pts[mask]

    ix = np.clip(((p[:, 0] - X_MIN) / RES).astype(np.int32), 0, nx - 1)
    iy = np.clip(((p[:, 1] - Y_MIN) / RES).astype(np.int32), 0, ny - 1)
    flat = iy * nx + ix

    order = np.argsort(flat, kind="mergesort")
    flat_s = flat[order]
    z_s = p[order, 2].astype(np.float64)

    uniq, start, counts = np.unique(flat_s, return_index=True, return_counts=True)

    elevation = np.full(ny * nx, np.nan, dtype=np.float32)
    variance = np.full(ny * nx, np.nan, dtype=np.float32)
    valid_mask = np.zeros(ny * nx, dtype=np.uint8)
    inlier_count = np.zeros(ny * nx, dtype=np.uint16)

    for cid, st, cnt in zip(uniq, start, counts):
        zs = z_s[st:st + cnt]
        if cnt >= 3:
            z15 = np.percentile(zs, 15.0)
            inliers = zs[zs <= z15 + 0.08]
            if inliers.size == 0:
                inliers = zs
        else:
            inliers = zs
        med = float(np.median(inliers))
        var = float(np.var(inliers)) if inliers.size >= 2 else 0.0
        elevation[cid] = np.float32(med)
        variance[cid] = np.float32(max(0.0001, var))
        valid_mask[cid] = np.uint8(1)
        inlier_count[cid] = np.uint16(min(65535, int(inliers.size)))

    elevation_2d = elevation.reshape(ny, nx)
    variance_2d = variance.reshape(ny, nx)
    valid_mask_2d = valid_mask.reshape(ny, nx)
    inlier_count_2d = inlier_count.reshape(ny, nx)

    # Compute lower landing reference height for human diagnostic preview
    x_c = X_MIN + (np.arange(nx) + 0.5) * RES
    y_c = Y_MIN + (np.arange(ny) + 0.5) * RES
    xx, yy = np.meshgrid(x_c, y_c)
    landing = (
        (xx >= 1.85) & (xx <= 3.00) &
        (yy >= -1.35) & (yy <= -0.35) &
        (valid_mask_2d == 1)
    )
    z_floor = float(np.median(elevation_2d[landing]))

    return {
        "nx": nx,
        "ny": ny,
        "resolution": RES,
        "origin_x": X_MIN,
        "origin_y": Y_MIN,
        "z_floor": z_floor,
        "elevation": elevation_2d,
        "variance": variance_2d,
        "valid_mask": valid_mask_2d,
        "inlier_count": inlier_count_2d,
        "crop_points": int(len(p)),
    }


def save_outputs(grid: dict, rejected_sf: int, pose_stamp_sec: float):
    os.makedirs(OUT_DIR, exist_ok=True)
    nx, ny = grid["nx"], grid["ny"]
    elev = grid["elevation"]
    var = grid["variance"]
    vmask = grid["valid_mask"]
    icnt = grid["inlier_count"]

    # Strict validation before writing
    assert np.all(np.isnan(elev[vmask == 0])), "Void cells must have elevation == NaN"
    assert np.all(np.isnan(var[vmask == 0])), "Void cells must have variance == NaN"
    assert np.all(np.isfinite(elev[vmask == 1])), "Valid cells must have finite elevation"
    assert np.all(np.isfinite(var[vmask == 1]) & (var[vmask == 1] > 0)), "Valid cells must have positive variance"

    npz_path = os.path.join(OUT_DIR, "stair_elevation_2cm.npz")
    np.savez_compressed(
        npz_path,
        elevation=elev,
        variance=var,
        valid_mask=vmask,
        inlier_count=icnt,
        resolution=np.float64(RES),
        origin_x=np.float64(X_MIN),
        origin_y=np.float64(Y_MIN),
        nx=np.int32(nx),
        ny=np.int32(ny),
        z_floor=np.float64(grid["z_floor"]),
        pose_stamp_sec=np.float64(pose_stamp_sec),
        frame_id=np.array("map"),
    )

    elev.astype("<f4").tofile(os.path.join(OUT_DIR, "elevation_f32.bin"))
    var.astype("<f4").tofile(os.path.join(OUT_DIR, "variance_f32.bin"))
    vmask.astype(np.uint8).tofile(os.path.join(OUT_DIR, "valid_mask_u8.bin"))
    icnt.astype("<u2").tofile(os.path.join(OUT_DIR, "inlier_count_u16.bin"))

    valid_cells = int(np.sum(vmask == 1))
    total_cells = nx * ny
    valid_ratio = valid_cells / float(total_cells)
    e_valid = elev[vmask == 1]
    v_valid = var[vmask == 1]

    meta_yaml = f"""frame_id: "map"
resolution: {RES:.4f}
nx: {nx}
ny: {ny}
origin_x: {X_MIN:.4f}
origin_y: {Y_MIN:.4f}
length_x: {nx * RES:.4f}
length_y: {ny * RES:.4f}
void_value: "NaN"
memory_layout: "row_major_y_x"
index_formula: "flat = iy * nx + ix; wx = origin_x + (ix + 0.5) * resolution; wy = origin_y + (iy + 0.5) * resolution"
layers:
  elevation: "elevation_f32.bin (float32, meters in map frame, NaN when unmeasured)"
  variance: "variance_f32.bin (float32, m^2, min_var=1e-4, NaN when unmeasured)"
  valid_mask: "valid_mask_u8.bin (uint8, 1=observed/valid, 0=unmeasured void)"
  inlier_count: "inlier_count_u16.bin (uint16, floor-cluster point count per cell)"
self_filter:
  applied: true
  box_body_frame_m:
    min_x: {SF_MIN_X}
    max_x: {SF_MAX_X}
    min_y: {SF_MIN_Y}
    max_y: {SF_MAX_Y}
    min_z: {SF_MIN_Z}
    max_z: {SF_MAX_Z}
  rejected_points: {rejected_sf}
pose_clock_source: "{POSES_PATH}"
latest_pose_stamp_sec: {pose_stamp_sec:.6f}
update_rate_spec_hz: "5-10 Hz"
ros2_topic: "/stair_elevation/grid_map"
ros2_msg_type: "grid_map_msgs/msg/GridMap"
stats:
  z_floor_m: {grid['z_floor']:.4f}
  elevation_min_m: {float(e_valid.min()):.4f}
  elevation_max_m: {float(e_valid.max()):.4f}
  variance_median_m2: {float(np.median(v_valid)):.6f}
  valid_cells: {valid_cells}
  total_cells: {total_cells}
  valid_ratio: {valid_ratio:.4f}
"""
    with open(os.path.join(OUT_DIR, "metadata.yaml"), "w", encoding="utf-8") as f:
        f.write(meta_yaml)

    readme = f"""# 2 cm Stairwell Elevation Map Package (`map` frame)

本目录为按规划/运控接口规范导出的第一段楼梯 `2 cm × 2 cm` 高程图数据包，**所有未观测空洞均严格保持 `NaN` + `valid_mask=0`**，禁止当成 `0 m` 平地穿过。

## 规格核对
- **分辨率**: `0.02 m` (`{nx} × {ny}` 栅格，覆盖 `X ∈ [{X_MIN:.2f}, {X_MAX:.2f}] m`, `Y ∈ [{Y_MIN:.2f}, {Y_MAX:.2f}] m`)
- **图层**: `elevation` (`float32`), `variance` (`float32`, min `1e-4 m²`), `valid_mask` (`uint8`: `1`=有效, `0`=空洞), `inlier_count` (`uint16`)
- **自身剔除 (Self-Filter)**: 已按轨迹 `lidar_poses.txt` 剔除机体包络箱内的自遮挡点（剔除 `{rejected_sf}` 点）
- **坐标系**: `map`（`z_floor ≈ {grid['z_floor']:.3f} m`，总跨度 `[{float(e_valid.min()):.3f}, {float(e_valid.max()):.3f}] m`）
- **空洞语义**: `valid_mask == 0` 对应像元 `elevation == NaN`、`variance == NaN`
- **ROS 2 话题与频率**: `/stair_elevation/grid_map` (`grid_map_msgs/msg/GridMap`, `frame_id="map"`, `5~10 Hz`，时间戳与 `/odom` 或 `/Odometry` 同源)

## 文件说明
- `stair_elevation_2cm.npz`: Python/NumPy 压缩数据包（含全部矩阵与元信息）
- `elevation_f32.bin` / `variance_f32.bin` / `valid_mask_u8.bin` / `inlier_count_u16.bin`: 行主序 `[ny, nx]` 裸二进制数组，可直接供 C++ 读取
- `metadata.yaml`: 地图尺寸、原点、图层类型与统计摘要
- `stair_elevation_2cm_preview.png`: 三联诊断图（高程图 + 标准差 `sqrt(variance)` + `valid_mask` 空洞掩码）

## Python 读取示例
```python
import numpy as np
d = np.load("stair_elevation_2cm.npz")
elev = d["elevation"]       # (73, 233) float32, NaN = void
var = d["variance"]         # (73, 233) float32, NaN = void
mask = d["valid_mask"]      # (73, 233) uint8, 1 = valid, 0 = void
```

## C++ 读取示例
```cpp
// ny = {ny}, nx = {nx}, res = 0.02f, origin = ({X_MIN:.2f}f, {Y_MIN:.2f}f)
// flat = iy * nx + ix; wx = origin_x + (ix + 0.5f) * res; wy = origin_y + (iy + 0.5f) * res;
// if (valid_mask[flat] == 0 || !std::isfinite(elevation[flat])) -> 未测到空洞，禁止通行！
```
"""
    with open(os.path.join(OUT_DIR, "README.md"), "w", encoding="utf-8") as f:
        f.write(readme)

    # Diagnostic 3-panel preview PNG
    plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(3, 1, figsize=(15.0, 11.5), dpi=180, sharex=True)
    extent = [X_MIN, X_MAX, Y_MIN, Y_MAX]

    # Panel 1: Elevation in map frame (dark gray = strict NaN voids)
    cmap_e = plt.get_cmap("turbo").copy()
    cmap_e.set_bad("#1e293b")
    elev_ma = np.ma.masked_invalid(elev)
    im1 = axes[0].imshow(elev_ma, origin="lower", extent=extent, aspect="equal", cmap=cmap_e)
    c1 = fig.colorbar(im1, ax=axes[0], fraction=0.024, pad=0.02)
    c1.set_label("elevation (m, map frame)", fontsize=9.5)
    axes[0].set_title(
        f"Layer 1: elevation (2 cm @ {nx}x{ny}, dark gray = strict NaN unmeasured void, valid = {valid_ratio*100:.1f}%)",
        fontsize=11.5, fontweight="bold",
    )
    axes[0].set_ylabel("Y (m)")

    # Panel 2: Std deviation = sqrt(variance) (mm)
    std_mm = np.sqrt(var) * 1000.0
    cmap_v = plt.get_cmap("magma").copy()
    cmap_v.set_bad("#1e293b")
    im2 = axes[1].imshow(
        np.ma.masked_invalid(std_mm), origin="lower", extent=extent,
        aspect="equal", cmap=cmap_v, vmin=10.0, vmax=60.0,
    )
    c2 = fig.colorbar(im2, ax=axes[1], fraction=0.024, pad=0.02)
    c2.set_label("sqrt(variance) (mm)", fontsize=9.5)
    axes[1].set_title(
        f"Layer 2: sqrt(variance) in mm (floor median var = {float(np.median(v_valid)):.5f} m^2)",
        fontsize=11.5, fontweight="bold",
    )
    axes[1].set_ylabel("Y (m)")

    # Panel 3: valid_mask (0=NaN void, 1=valid)
    mask_cmap = ListedColormap(["#1e293b", "#10b981"])
    im3 = axes[2].imshow(
        vmask, origin="lower", extent=extent, aspect="equal",
        cmap=mask_cmap, vmin=-0.5, vmax=1.5,
    )
    c3 = fig.colorbar(im3, ax=axes[2], fraction=0.024, pad=0.02, ticks=[0, 1])
    c3.ax.set_yticklabels(["0 (Void / NaN)", "1 (Valid)"], fontsize=9)
    axes[2].set_title(
        "Layer 3: valid_mask (1 = Valid Elevation + Variance, 0 = Strictly Unobserved NaN Void)",
        fontsize=11.5, fontweight="bold",
    )
    axes[2].set_xlabel("X (m) in 'map' frame  [Lower Landing -> First Stair Flight -> Mid-Landing]")
    axes[2].set_ylabel("Y (m)")

    fig.tight_layout()
    png_path = os.path.join(OUT_DIR, "stair_elevation_2cm_preview.png")
    fig.savefig(png_path, bbox_inches="tight")
    plt.close(fig)

    print(f"Exported 2 cm stairwell map package to: {OUT_DIR}")
    print(f"  Grid: {nx}x{ny} @ {RES:.2f} m | valid_cells={valid_cells}/{total_cells} ({valid_ratio*100:.1f}%)")
    print(f"  Self-filter rejected: {rejected_sf} pts | pose_stamp={pose_stamp_sec:.6f} s")
    print(f"  Elevation range: [{float(e_valid.min()):.3f}, {float(e_valid.max()):.3f}] m (z_floor={grid['z_floor']:.3f} m)")
    print(f"  Preview PNG: {png_path}")


def main():
    pts = load_pcd_xyz(PCD_PATH)
    poses = np.loadtxt(POSES_PATH, dtype=np.float64)
    pts_sf, rejected_sf, pose_stamp_sec = apply_trajectory_self_filter(pts, poses)
    grid = build_strict_2cm_map(pts_sf)
    save_outputs(grid, rejected_sf, pose_stamp_sec)


if __name__ == "__main__":
    main()
