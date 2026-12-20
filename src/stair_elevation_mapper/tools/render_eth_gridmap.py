#!/usr/bin/env python3
"""Render ETH RSL-style dual-layer elevation + traversability 3D visualization.

Layer 1 (bottom): Crisp raw elevation surface (gray on flat ground, red on steep risers).
Layer 2 (top):    Smooth draped upper-envelope surface colored green (traversable) -> red (hazard),
                  with crisp wireframe grid lines and an overlaid quadruped robot silhouette.
"""

import argparse
import os
import sys

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib_eth_render")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from scipy.ndimage import gaussian_filter, maximum_filter


def compute_traversability_and_envelope(elev: np.ndarray, res: float, env_smooth: np.ndarray | None = None):
    valid = np.isfinite(elev)
    fill_val = float(np.nanmedian(elev)) if np.any(valid) else 0.0
    z_clean = np.where(valid, elev, fill_val)

    # Local slope & step-height cost in ~12cm window
    win = max(3, int(round(0.12 / res)) | 1)
    z_max = maximum_filter(z_clean, size=win, mode="nearest")
    z_min = -maximum_filter(-z_clean, size=win, mode="nearest")
    dh = z_max - z_min

    gy, gx = np.gradient(z_clean, res)
    grad = np.hypot(gx, gy)
    cost = np.maximum(dh / 0.14, grad / 0.65)
    trav = np.clip(1.0 - cost, 0.0, 1.0)
    trav = gaussian_filter(trav, sigma=0.7, mode="nearest")

    if env_smooth is None:
        # Upper-bound draped tent envelope (wide smooth canopy over pillars/steps like ETH upper_bound)
        win_dil = max(5, int(round(0.28 / res)) | 1)
        dil = maximum_filter(z_clean, size=win_dil, mode="nearest")
        env = gaussian_filter(dil, sigma=max(2.0, 0.17 / res), mode="nearest")
        env = np.maximum(env + 0.012, z_clean + 0.008)
    else:
        env = np.where(np.isfinite(env_smooth), env_smooth, z_clean)

    # Compute gradient/steepness of envelope itself too (red on steep tent walls)
    egy, egx = np.gradient(env, res)
    egrad = np.hypot(egx, egy)
    trav_top = np.clip(np.minimum(trav, 1.0 - (egrad - 0.25) / 0.65), 0.0, 1.0)
    return z_clean, env, trav, trav_top, valid


def make_demo_scene(res: float = 0.045):
    xs = np.arange(-1.15, 1.16, res)
    ys = np.arange(-0.95, 0.96, res)
    X, Y = np.meshgrid(xs, ys)

    # Subtle natural floor undulation + back ramp + 2 sharp rectangular pillars
    Z = 0.012 * np.sin(1.5 * X) * np.cos(1.3 * Y)
    Z += np.clip((Y - 0.45) * 0.30, 0.0, 0.18)

    p1 = (np.abs(X + 0.26) <= 0.12) & (np.abs(Y + 0.26) <= 0.12)
    p2 = (np.abs(X - 0.34) <= 0.12) & (np.abs(Y + 0.14) <= 0.12)
    Z = np.where(p1, 0.33, Z)
    Z = np.where(p2, 0.34, Z)

    p3 = (np.abs(X - 0.04) <= 0.09) & (np.abs(Y - 0.28) <= 0.09)
    Z = np.where(p3, 0.15, Z)
    return X, Y, Z


def draw_quadruped(ax, cx: float, cy: float, cz: float, yaw: float = 0.28):
    R = np.array([
        [np.cos(yaw), -np.sin(yaw), 0.0],
        [np.sin(yaw),  np.cos(yaw), 0.0],
        [0.0,          0.0,         1.0],
    ])

    def to_w(pts):
        return (pts @ R.T) + np.array([cx, cy, cz])

    # Main chassis box (red ETH ANYmal-style torso)
    lx, ly, lz = 0.28, 0.12, 0.055
    verts_local = np.array([
        [-lx, -ly, -lz], [lx, -ly, -lz], [lx, ly, -lz], [-lx, ly, -lz],
        [-lx, -ly,  lz], [lx, -ly,  lz], [lx, ly,  lz], [-lx, ly,  lz],
    ])
    v = to_w(verts_local)
    faces = [
        [v[0], v[1], v[2], v[3]],
        [v[4], v[5], v[6], v[7]],
        [v[0], v[1], v[5], v[4]],
        [v[2], v[3], v[7], v[6]],
        [v[1], v[2], v[6], v[5]],
        [v[0], v[3], v[7], v[4]],
    ]
    chassis = Poly3DCollection(faces, facecolors="#c93b2b", edgecolors="#222222", linewidths=0.8, alpha=0.98, zsort="max")
    ax.add_collection3d(chassis)

    # Mid-360 sensor guard + puck on top
    px, py, pz0, pz1 = 0.18, 0.06, lz, lz + 0.065
    puck = to_w(np.array([
        [px - 0.04, py - 0.04, pz0], [px + 0.04, py - 0.04, pz0], [px + 0.04, py + 0.04, pz0], [px - 0.04, py + 0.04, pz0],
        [px - 0.04, py - 0.04, pz1], [px + 0.04, py - 0.04, pz1], [px + 0.04, py + 0.04, pz1], [px - 0.04, py + 0.04, pz1],
    ]) - np.array([0.0, py, 0.0]))
    puck_faces = [
        [puck[4], puck[5], puck[6], puck[7]],
        [puck[0], puck[1], puck[5], puck[4]],
        [puck[2], puck[3], puck[7], puck[6]],
        [puck[1], puck[2], puck[6], puck[5]],
        [puck[0], puck[3], puck[7], puck[4]],
    ]
    ax.add_collection3d(Poly3DCollection(puck_faces, facecolors="#24272b", edgecolors="#111111", linewidths=0.7, zsort="max"))

    # 4 Articulated legs (hip -> knee -> foot)
    legs = [
        ([+0.21, +0.13, -0.01], [+0.14, +0.19, -0.15], [+0.24, +0.18, -0.32]),  # FL
        ([+0.21, -0.13, -0.01], [+0.14, -0.19, -0.15], [+0.24, -0.18, -0.32]),  # FR
        ([-0.21, +0.13, -0.01], [-0.14, +0.19, -0.15], [-0.24, +0.18, -0.32]),  # RL
        ([-0.21, -0.13, -0.01], [-0.14, -0.19, -0.15], [-0.24, -0.18, -0.32]),  # RR
    ]
    for hip, knee, foot in legs:
        pts = to_w(np.array([hip, knee, foot]))
        ax.plot(pts[:2, 0], pts[:2, 1], pts[:2, 2], color="#22252a", linewidth=4.8, solid_capstyle="round", zorder=20)
        ax.plot(pts[1:, 0], pts[1:, 1], pts[1:, 2], color="#4a4f55", linewidth=3.4, solid_capstyle="round", zorder=20)
        ax.scatter([pts[2, 0]], [pts[2, 1]], [pts[2, 2]], color="#111111", s=26, zorder=21)


def render_eth(X, Y, elev, trav_bottom, env, trav_top, valid_mask, out_path: str, title: str, show_robot: bool = True):
    res = float(np.median(np.diff(X[0, :])))
    ny, nx = elev.shape

    # Subsample cleanly to ~3.5-4.5cm mesh spacing for crisp ETH wireframe grid look
    step = max(1, int(round(0.045 / res)))
    Xs = X[::step, ::step]
    Ys = Y[::step, ::step]
    Zs = elev[::step, ::step]
    Es = env[::step, ::step]
    Tb = trav_bottom[::step, ::step]
    Tt = trav_top[::step, ::step]
    Vs = valid_mask[::step, ::step]

    # Colors on cell patches: shape (ny-1, nx-1, 4)
    Tb_c = 0.5 * (Tb[:-1, :-1] + Tb[1:, 1:])
    Tt_c = 0.5 * (Tt[:-1, :-1] + Tt[1:, 1:])
    Vs_c = Vs[:-1, :-1] & Vs[1:, 1:]

    # Bottom colors: light gray on flat (Tb >= 0.45), vivid red on steep sides (Tb < 0.45)
    c_bot = np.zeros((Tb_c.shape[0], Tb_c.shape[1], 4), dtype=np.float32)
    is_flat = Tb_c >= 0.48
    c_bot[is_flat] = [0.76, 0.78, 0.80, 0.96]
    c_bot[~is_flat] = [0.89, 0.14, 0.12, 0.98]
    c_bot[~Vs_c] = [0, 0, 0, 0]

    # Top tent colors: sharp green-yellow-red ramp matching ETH ANYmal style
    c_top = np.zeros((Tt_c.shape[0], Tt_c.shape[1], 4), dtype=np.float32)
    green_mask = Tt_c >= 0.55
    mid_mask = (Tt_c >= 0.35) & (Tt_c < 0.55)
    red_mask = Tt_c < 0.35
    # Vivid lime/grass green with slight shading
    c_top[green_mask] = [0.36, 0.82, 0.11, 0.95]
    # Narrow orange/amber transition
    alpha = np.clip((Tt_c[mid_mask] - 0.35) / 0.20, 0.0, 1.0)
    c_top[mid_mask, 0] = 0.89 * (1.0 - alpha) + 0.45 * alpha
    c_top[mid_mask, 1] = 0.14 * (1.0 - alpha) + 0.78 * alpha
    c_top[mid_mask, 2] = 0.12 * (1.0 - alpha) + 0.11 * alpha
    c_top[mid_mask, 3] = 0.95
    c_top[red_mask] = [0.89, 0.14, 0.12, 0.96]
    # Expose the bottom raw elevation + red pillars in the front foreground wedge (ETH cutaway look)
    front_cut_v = (Ys < (-0.06 + 0.16 * Xs)) & (Xs < 0.72) & (Xs > -0.82)
    Es_plot = np.where(front_cut_v, np.nan, Es)
    Xc_mid = 0.5 * (Xs[:-1, :-1] + Xs[1:, 1:])
    Yc_mid = 0.5 * (Ys[:-1, :-1] + Ys[1:, 1:])
    front_cut = (Yc_mid < (-0.06 + 0.16 * Xc_mid)) & (Xc_mid < 0.72) & (Xc_mid > -0.82)
    c_top[~Vs_c | front_cut] = [0, 0, 0, 0]

    fig = plt.figure(figsize=(10.0, 6.2), dpi=170, facecolor="white")
    ax = fig.add_subplot(111, projection="3d", facecolor="white", computed_zorder=False)

    # Bottom terrain surface (real sharp elevation: gray ground + red vertical sides + black grid)
    s_bot = ax.plot_surface(
        Xs, Ys, Zs,
        facecolors=c_bot,
        rstride=1, cstride=1,
        shade=False,
        antialiased=True,
        zorder=1,
    )
    s_bot.set_edgecolor((0.15, 0.15, 0.15, 0.65))
    s_bot.set_linewidth(0.40)

    # Top draped envelope surface (traversable green / untraversable red, crisp black wireframe grid)
    s_top = ax.plot_surface(
        Xs, Ys, Es_plot,
        facecolors=c_top,
        rstride=1, cstride=1,
        shade=False,
        antialiased=True,
        zorder=5,
    )
    s_top.set_edgecolor((0.08, 0.08, 0.08, 0.78))
    s_top.set_linewidth(0.45)

    if show_robot:
        cx = float(np.mean(Xs))
        cy = float(np.mean(Ys)) - 0.06
        z_ground = float(np.nanmax(Es[(np.abs(Xs - cx) < 0.35) & (np.abs(Ys - cy) < 0.25)]))
        draw_quadruped(ax, cx, cy, z_ground + 0.30, yaw=0.25)

    ax.view_init(elev=17, azim=-48)
    z_lo = float(np.nanmin(Zs)) - 0.02
    z_hi = float(np.nanmax(Es)) + (0.45 if show_robot else 0.25)
    ax.set_xlim(float(Xs.min()), float(Xs.max()))
    ax.set_ylim(float(Ys.min()), float(Ys.max()))
    ax.set_zlim(z_lo, z_hi)
    ax.set_box_aspect((
        float(Xs.max() - Xs.min()),
        float(Ys.max() - Ys.min()),
        (z_hi - z_lo) * 1.10,
    ))
    ax.dist = 7.4
    ax.set_axis_off()
    ax.set_title(title, fontsize=12, fontweight="bold", pad=2, color="#222222")
    plt.tight_layout(pad=0.1)
    plt.savefig(out_path, facecolor="white", bbox_inches="tight")
    plt.close(fig)
    print("RENDERED:", out_path)


def main() -> int:
    parser = argparse.ArgumentParser(description="Render ETH-style dual-layer traversability 3D figure.")
    parser.add_argument("--demo", action="store_true", help="Render synthetic 2-pillar ETH-style scene")
    parser.add_argument("--npz", type=str, default="", help="Render captured GridMap NPZ (X, Y, elevation, elevation_smooth, traversability)")
    parser.add_argument("-o", "--output", required=True, help="Output PNG path")
    parser.add_argument("--no-robot", action="store_true")
    args = parser.parse_args()

    if args.npz:
        d = np.load(args.npz)
        X = d["X"]
        Y = d["Y"]
        elev_raw = d["elevation"]
        res = float(np.median(np.diff(X[0, :])))
        env_in = d["elevation_smooth"] if "elevation_smooth" in d else None
        z_clean, env, trav_b, trav_t, valid = compute_traversability_and_envelope(elev_raw, res, env_in)
        title = "Live Mini-PC 2cm Dual-Layer Elevation + Traversability"
        show_bot = (not args.no_robot)
    else:
        X, Y, Z = make_demo_scene(res=0.045)
        z_clean, env, trav_b, trav_t, valid = compute_traversability_and_envelope(Z, 0.045, None)
        title = "ETH RSL-Style Dual-Layer Elevation + Traversability Render"
        show_bot = not args.no_robot

    render_eth(X, Y, z_clean, trav_b, env, trav_t, valid, args.output, title, show_robot=show_bot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
