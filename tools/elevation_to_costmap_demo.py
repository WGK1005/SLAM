#!/usr/bin/env python3
"""
Convert a real 2cm stairwell elevation map (elevation + variance + valid_mask)
into a planner-ready costmap (step_height, slope, roughness, occupancy, ESDF,
traversability) and run my_nav-style potential-field A* for visual inspection.
"""

import heapq
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import binary_closing, binary_opening, distance_transform_edt, maximum_filter, minimum_filter


NPZ_PATH = Path("/home/wgk/maps/outdoor_1122_1949/stair_elevation_2cm_map/stair_elevation_2cm.npz")
OUT_PNG = Path("/home/wgk/my_nav_ws/tools/stair_elevation_to_costmap.png")


def compute_terrain_features(elev: np.ndarray, valid: np.ndarray, res: float, win_radius: int = 2):
    """Compute local step height, plane-fit slope (deg), and roughness (m) in a (2r+1)x(2r+1) window."""
    ny, nx = elev.shape
    size = 2 * win_radius + 1

    # 1. Step height: local max - min over valid cells in window
    z_for_max = np.where(valid, elev, -np.inf)
    z_for_min = np.where(valid, elev, np.inf)
    local_max = maximum_filter(z_for_max, size=size, mode="nearest")
    local_min = minimum_filter(z_for_min, size=size, mode="nearest")
    step_h = np.where(valid & np.isfinite(local_max) & np.isfinite(local_min), local_max - local_min, np.nan)

    # 2. Local plane fit for slope & roughness (RMS residual)
    slope_deg = np.full((ny, nx), np.nan, dtype=np.float32)
    roughness = np.full((ny, nx), np.nan, dtype=np.float32)

    offsets = np.arange(-win_radius, win_radius + 1, dtype=np.float32) * res
    ox_grid, oy_grid = np.meshgrid(offsets, offsets)  # shape (size, size)

    for iy in range(ny):
        y0 = max(0, iy - win_radius)
        y1 = min(ny, iy + win_radius + 1)
        for ix in range(nx):
            if not valid[iy, ix]:
                continue
            x0 = max(0, ix - win_radius)
            x1 = min(nx, ix + win_radius + 1)

            sub_v = valid[y0:y1, x0:x1]
            if int(np.count_nonzero(sub_v)) < 5:
                continue

            sub_z = elev[y0:y1, x0:x1][sub_v]
            sub_x = ox_grid[(y0 - (iy - win_radius)):(y1 - (iy - win_radius)),
                            (x0 - (ix - win_radius)):(x1 - (ix - win_radius))][sub_v]
            sub_y = oy_grid[(y0 - (iy - win_radius)):(y1 - (iy - win_radius)),
                            (x0 - (ix - win_radius)):(x1 - (ix - win_radius))][sub_v]

            A = np.column_stack((sub_x, sub_y, np.ones_like(sub_x)))
            coef, _, _, _ = np.linalg.lstsq(A, sub_z, rcond=None)
            a, b, c = coef
            # Plane z = a*x + b*y + c => normal = (-a, -b, 1) / sqrt(a^2 + b^2 + 1)
            nz = 1.0 / math.sqrt(float(a * a + b * b + 1.0))
            slope_deg[iy, ix] = math.degrees(math.acos(max(-1.0, min(1.0, nz))))
            pred = a * sub_x + b * sub_y + c
            roughness[iy, ix] = float(np.sqrt(np.mean((sub_z - pred) ** 2)))

    return step_h.astype(np.float32), slope_deg, roughness


def build_costmap(
    step_h: np.ndarray,
    slope_deg: np.ndarray,
    macro_slope_deg: np.ndarray,
    roughness: np.ndarray,
    variance: np.ndarray,
    valid: np.ndarray,
    res: float,
    max_step_m: float,
    max_slope_deg: float,
    use_macro_slope: bool = False,
):
    """Split terrain features into hard occupancy (0/100), exact ESDF (m), and soft traversability (>=0)."""
    # 1. Distinguish true unknown voids (> 6cm) from tiny 1-2 cell (2-4cm) LiDAR pinholes
    raw_void = ~valid
    # Opening removes tiny 1-2 cell pinholes; keeps genuine large unmeasured voids
    large_void = binary_opening(raw_void, structure=np.ones((3, 3), dtype=bool))
    pinhole = raw_void & (~large_void)

    slope_check = macro_slope_deg if use_macro_slope else slope_deg

    # 2. Hard obstacles: large unmeasured voids OR excessive step OR excessive slope
    # Note: for pinholes, do NOT mark as hard obstacle; give them soft penalty instead
    hard_occ = large_void | (
        valid & (
            (np.nan_to_num(step_h, nan=0.0) > max_step_m)
            | (np.nan_to_num(slope_check, nan=0.0) > max_slope_deg)
        )
    )
    # Remove isolated 1-pixel noise spikes in hard_occ for cleaner ESDF, keep walls & large voids
    hard_occ = binary_closing(hard_occ, structure=np.ones((2, 2), dtype=bool))
    # Treat top/bottom stairwell map edges as hard side boundaries
    hard_occ[0, :] = True
    hard_occ[-1, :] = True

    # 3. Exact Euclidean Signed Distance Field (distance to nearest occupied cell in meters)
    esdf = distance_transform_edt(~hard_occ) * res

    # 4. Soft traversability cost (mirrors my_nav::GridMap::traversability_)
    std_z = np.sqrt(np.clip(np.nan_to_num(variance, nan=0.01), 0.0, 1.0))
    step_norm = np.clip(np.nan_to_num(step_h, nan=0.0) / max_step_m, 0.0, 1.0)
    slope_norm = np.clip(np.nan_to_num(slope_check, nan=0.0) / max_slope_deg, 0.0, 1.0)
    rough_norm = np.clip(np.nan_to_num(roughness, nan=0.0) / 0.05, 0.0, 1.0)
    var_norm = np.clip(std_z / 0.05, 0.0, 1.0)

    trav = (
        1.2 * step_norm
        + 1.0 * slope_norm
        + 0.8 * rough_norm
        + 0.5 * var_norm
        + np.where(pinhole, 1.5, 0.0)  # pinholes get soft penalty, not hard wall
    ).astype(np.float32)
    trav[hard_occ] = np.nan

    return hard_occ, esdf.astype(np.float32), trav


def plan_astar_my_nav(
    esdf: np.ndarray,
    trav: np.ndarray,
    res: float,
    start_ij: tuple[int, int],
    goal_ij: tuple[int, int],
    robot_radius: float = 0.22,
    pf_weight: float = 0.65,
    pf_offset: float = 0.08,
    pf_cutoff: float = 0.80,
    trav_weight: float = 1.0,
):
    """8-connected potential-field + traversability A* matching my_nav/src/astar_planner.cpp."""
    ny, nx = esdf.shape
    sy, sx = start_ij
    gy, gx = goal_ij

    if esdf[sy, sx] < robot_radius or esdf[gy, gx] < robot_radius:
        return []

    dirs = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)),
    ]

    g_score = np.full((ny, nx), np.inf, dtype=np.float64)
    parent = np.full((ny, nx, 2), -1, dtype=np.int32)
    closed = np.zeros((ny, nx), dtype=bool)

    g_score[sy, sx] = 0.0
    pq = [(0.0, sy, sx)]

    while pq:
        _, cy, cx = heapq.heappop(pq)
        if closed[cy, cx]:
            continue
        closed[cy, cx] = True
        if cy == gy and cx == gx:
            break

        cur_g = g_score[cy, cx]
        for dx, dy, scale in dirs:
            nx_i, ny_i = cx + dx, cy + dy
            if not (0 <= nx_i < nx and 0 <= ny_i < ny):
                continue
            if closed[ny_i, nx_i]:
                continue
            d_val = float(esdf[ny_i, nx_i])
            if d_val < robot_radius:
                continue
            if dx != 0 and dy != 0:
                if esdf[cy, nx_i] < robot_radius or esdf[ny_i, cx] < robot_radius:
                    continue

            pf_cost = 0.0
            if d_val < pf_cutoff:
                clearance = max(0.01, d_val - robot_radius)
                pf_cost = pf_weight / (pf_offset + clearance)

            t_val = float(trav[ny_i, nx_i]) if np.isfinite(trav[ny_i, nx_i]) else 5.0
            step_dist = scale * res
            cand_g = cur_g + step_dist * (1.0 + pf_cost + trav_weight * t_val)

            if cand_g < g_score[ny_i, nx_i]:
                g_score[ny_i, nx_i] = cand_g
                parent[ny_i, nx_i] = (cy, cx)
                ddx = abs(gx - nx_i)
                ddy = abs(gy - ny_i)
                h = ((max(ddx, ddy) - min(ddx, ddy)) + math.sqrt(2.0) * min(ddx, ddy)) * res
                heapq.heappush(pq, (cand_g + h, ny_i, nx_i))

    if not np.isfinite(g_score[gy, gx]):
        return []

    path = []
    cy, cx = gy, gx
    while cy != -1 and cx != -1:
        path.append((cy, cx))
        py, px = parent[cy, cx]
        cy, cx = int(py), int(px)
    path.reverse()
    return path


def main():
    d = np.load(NPZ_PATH)
    elev = d["elevation"].astype(np.float32)
    var = d["variance"].astype(np.float32)
    valid = d["valid_mask"].astype(bool) & np.isfinite(elev)
    res = float(d["resolution"])
    ox = float(d["origin_x"])
    oy = float(d["origin_y"])
    ny, nx = elev.shape

    extent = [ox, ox + nx * res, oy, oy + ny * res]

    step_h, slope_deg, roughness = compute_terrain_features(elev, valid, res, win_radius=2)
    # Body-scale (~34cm window) macro slope for quadruped stair climbing
    _, macro_slope_deg, _ = compute_terrain_features(elev, valid, res, win_radius=8)

    # Mode A: Stair-climbable mode (Go2 can climb ~17cm risers; walls/large voids are hard obstacles)
    occ_stair, esdf_stair, trav_stair = build_costmap(
        step_h, slope_deg, macro_slope_deg, roughness, var, valid, res,
        max_step_m=0.24, max_slope_deg=42.0, use_macro_slope=True,
    )

    # Mode B: Flat-ground-only mode (step > 8cm is hard obstacle -> first stair riser blocks path)
    occ_flat, esdf_flat, trav_flat = build_costmap(
        step_h, slope_deg, macro_slope_deg, roughness, var, valid, res,
        max_step_m=0.08, max_slope_deg=22.0, use_macro_slope=False,
    )

    # Pick start on bottom landing and goal on upper stair/landing with good ESDF clearance
    # Find valid high-ESDF cell near left (x ~ 2.1m) and right (x ~ 5.9m)
    def pick_best_cell(x_target_m):
        ix = int(round((x_target_m - ox) / res))
        ix = max(5, min(nx - 6, ix))
        col = esdf_stair[:, ix]
        iy = int(np.argmax(col))
        return (iy, ix)

    start_ij = pick_best_cell(2.15)
    goal_ij = pick_best_cell(5.35)
    robot_radius = 0.22

    path_stair = plan_astar_my_nav(esdf_stair, trav_stair, res, start_ij, goal_ij, robot_radius=robot_radius)
    path_flat = plan_astar_my_nav(esdf_flat, trav_flat, res, start_ij, goal_ij, robot_radius=robot_radius)

    print(f"Map: {nx}x{ny} @ {res*100:.0f}cm, valid={valid.mean()*100:.1f}%")
    print(f"Start ij={start_ij} (esdf={esdf_stair[start_ij]:.2f}m), Goal ij={goal_ij} (esdf={esdf_stair[goal_ij]:.2f}m)")
    print(f"Mode A (Stair-climbable, max_step=0.22m): occ={occ_stair.mean()*100:.1f}%, A* pts={len(path_stair)}")
    print(f"Mode B (Flat-only,       max_step=0.08m): occ={occ_flat.mean()*100:.1f}%, A* pts={len(path_flat)}")

    # Render 3x2 comparison figure
    fig, axes = plt.subplots(3, 2, figsize=(15, 11.5), dpi=160, constrained_layout=True)
    fig.suptitle(
        "Real 2cm Stairwell Elevation Map  ->  Planner-Ready Costmap (my_nav Pipeline)",
        fontsize=15,
        fontweight="bold",
    )

    def set_bg_void(ax):
        ax.set_facecolor("#2b2b2b")
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")

    # 1. Raw Elevation
    ax = axes[0, 0]
    set_bg_void(ax)
    im = ax.imshow(elev, origin="lower", extent=extent, cmap="turbo", interpolation="nearest")
    ax.set_title("1. Input: 2cm Elevation Map (dark gray = NaN void)")
    fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02, label="z (m)")

    # 2. Local Step Height (10cm window)
    ax = axes[0, 1]
    set_bg_void(ax)
    im = ax.imshow(np.clip(step_h, 0.0, 0.35), origin="lower", extent=extent, cmap="inferno", interpolation="nearest")
    ax.set_title("2. Feature A: Local Step Height (10cm window max-min)")
    fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02, label="step (m)")

    # 3. Local Slope (plane fit)
    ax = axes[1, 0]
    set_bg_void(ax)
    im = ax.imshow(np.clip(slope_deg, 0.0, 60.0), origin="lower", extent=extent, cmap="plasma", interpolation="nearest")
    ax.set_title("3. Feature B: Local Slope (plane-fit normal angle)")
    fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02, label="slope (deg)")

    # 4. Mode B (Flat-only) Hard Occupancy: stairs become walls!
    ax = axes[1, 1]
    set_bg_void(ax)
    vis_flat = np.where(occ_flat, 1.0, 0.0)
    ax.imshow(vis_flat, origin="lower", extent=extent, cmap="gray_r", vmin=0, vmax=1, interpolation="nearest")
    ax.set_title(f"4. Flat-Only Mode (max_step=8cm): Stairs Blocked (A* pts={len(path_flat)})")

    # 5. Mode A (Stair-climbable) ESDF + robot_radius contour
    ax = axes[2, 0]
    set_bg_void(ax)
    esdf_vis = np.where(occ_stair, np.nan, esdf_stair)
    im = ax.imshow(esdf_vis, origin="lower", extent=extent, cmap="viridis", vmin=0.0, vmax=0.70, interpolation="nearest")
    xs = ox + (np.arange(nx) + 0.5) * res
    ys = oy + (np.arange(ny) + 0.5) * res
    ax.contour(xs, ys, esdf_stair, levels=[robot_radius], colors=["#ff3333"], linewidths=1.5)
    ax.set_title(f"5. Stair Mode ESDF + Red Collision Boundary (r={robot_radius:.2f}m)")
    fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02, label="ESDF (m)")

    # 6. Final Combined Costmap (traversability + PF) + A* Path
    ax = axes[2, 1]
    set_bg_void(ax)
    pf_map = np.where(
        occ_stair | (esdf_stair < robot_radius),
        np.nan,
        np.where(esdf_stair < 0.80, 0.65 / (0.08 + np.maximum(0.01, esdf_stair - robot_radius)), 0.0),
    )
    total_cost = np.where(np.isfinite(pf_map) & np.isfinite(trav_stair), pf_map + trav_stair, np.nan)
    im = ax.imshow(np.clip(total_cost, 0.0, 6.0), origin="lower", extent=extent, cmap="RdYlGn_r", vmin=0.0, vmax=5.0, interpolation="nearest")
    if path_stair:
        px = [ox + (c + 0.5) * res for _, c in path_stair]
        py = [oy + (r + 0.5) * res for r, _ in path_stair]
        ax.plot(px, py, color="#00e5ff", linewidth=2.4, label=f"my_nav A* ({len(path_stair)} pts)")
        ax.scatter([px[0]], [py[0]], color="#00ff00", s=55, edgecolor="black", zorder=5, label="Start")
        ax.scatter([px[-1]], [py[-1]], color="#ff00ff", s=65, marker="*", edgecolor="black", zorder=5, label="Goal")
        ax.legend(loc="lower right", fontsize=9, framealpha=0.85)
    ax.set_title("6. Final Costmap (PF + Traversability) & A* Path (dark = blocked)")
    fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02, label="cost")

    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT_PNG)
    plt.close(fig)
    print(f"Saved: {OUT_PNG}")


if __name__ == "__main__":
    main()
