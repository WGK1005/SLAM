#!/usr/bin/env python3
"""Render ETH RSL / ANYmal-style 3D gridded elevation meshes for ONLY the first
stair flight from the Mid-70 stairwell PCD.
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LightSource
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np


PCD_PATH = "/home/wgk/maps/outdoor_1122_1949/all_clean_15mm.pcd"
OUT_RSL_PNG = "/home/wgk/maps/outdoor_1122_1949/stair_flight1_3d_mesh_rsl.png"
OUT_FOOTHOLD_PNG = "/home/wgk/maps/outdoor_1122_1949/stair_flight1_3d_elevation_foothold.png"

# Crop strictly to lower landing + first stair flight + mid-landing edge.
# Excludes upper return flight (y > 0.05) and side walls/rails.
X_MIN, X_MAX = 2.20, 6.35
Y_MIN, Y_MAX = -1.40, -0.30
Z_MIN, Z_MAX = -0.40, 1.85

FINE_RES = 0.02
GRID_RES = 0.05
SKIRT_Z = -0.18


def load_pcd_xyz(path: str) -> np.ndarray:
    """Load binary XYZRGB PCD (float32 x 4 per point) as (N, 3) float32 array."""
    with open(path, "rb") as f:
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError(f"Missing DATA header in {path}")
            if line.startswith(b"DATA"):
                break
        data = np.frombuffer(f.read(), dtype=np.float32)
    return data.reshape(-1, 4)[:, :3]


def build_2cm_floor_dem(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build edge-preserving 2 cm floor DEM using 15th percentile per cell."""
    mask = (
        (pts[:, 0] >= X_MIN) & (pts[:, 0] < X_MAX) &
        (pts[:, 1] >= Y_MIN) & (pts[:, 1] < Y_MAX) &
        (pts[:, 2] >= Z_MIN) & (pts[:, 2] <= Z_MAX)
    )
    p = pts[mask]

    nx = int(round((X_MAX - X_MIN) / FINE_RES))
    ny = int(round((Y_MAX - Y_MIN) / FINE_RES))

    ix = np.clip(((p[:, 0] - X_MIN) / FINE_RES).astype(np.int32), 0, nx - 1)
    iy = np.clip(((p[:, 1] - Y_MIN) / FINE_RES).astype(np.int32), 0, ny - 1)
    flat = iy * nx + ix

    order = np.argsort(flat, kind="mergesort")
    flat_s = flat[order]
    z_s = p[order, 2]

    uniq, start, counts = np.unique(flat_s, return_index=True, return_counts=True)
    dem = np.full(ny * nx, np.nan, dtype=np.float64)
    for cell_id, st, cnt in zip(uniq, start, counts):
        if cnt >= 2:
            dem[cell_id] = np.percentile(z_s[st:st + cnt], 15)
        else:
            dem[cell_id] = z_s[st]
    dem = dem.reshape(ny, nx)

    # 2-pass edge-preserving 3x3 median fill (preserve sharp step risers)
    for _ in range(2):
        filled = dem.copy()
        for r in range(1, ny - 1):
            for c in range(1, nx - 1):
                if np.isfinite(dem[r, c]):
                    continue
                patch = dem[r - 1:r + 2, c - 1:c + 2]
                vals = patch[np.isfinite(patch)]
                if vals.size >= 4 and (vals.max() - vals.min()) <= 0.12:
                    filled[r, c] = np.median(vals)
        dem = filled

    x_centers = X_MIN + (np.arange(nx) + 0.5) * FINE_RES
    y_centers = Y_MIN + (np.arange(ny) + 0.5) * FINE_RES
    return dem, x_centers, y_centers


def build_watertight_5cm_grid(
    dem_2cm: np.ndarray, x_2cm: np.ndarray, y_2cm: np.ndarray
) -> dict:
    """Aggregate to 5 cm grid, fill any isolated holes, and pad boundary skirt."""
    nx = int(round((X_MAX - X_MIN) / GRID_RES))
    ny = int(round((Y_MAX - Y_MIN) / GRID_RES))
    x_edges = np.linspace(X_MIN, X_MAX, nx + 1)
    y_edges = np.linspace(Y_MIN, Y_MAX, ny + 1)
    x_c = 0.5 * (x_edges[:-1] + x_edges[1:])
    y_c = 0.5 * (y_edges[:-1] + y_edges[1:])

    xx2, yy2 = np.meshgrid(x_2cm, y_2cm)
    landing_mask = (
        (xx2 >= 2.20) & (xx2 <= 3.00) &
        (yy2 >= -1.35) & (yy2 <= -0.35) &
        np.isfinite(dem_2cm)
    )
    z_floor = float(np.median(dem_2cm[landing_mask]))
    h_2cm = dem_2cm - z_floor

    h_5cm = np.full((ny, nx), np.nan, dtype=np.float64)
    cell_span = np.full((ny, nx), np.nan, dtype=np.float64)
    for r in range(ny):
        ym = (y_2cm >= y_edges[r]) & (y_2cm < y_edges[r + 1] + 1e-9)
        for c in range(nx):
            xm = (x_2cm >= x_edges[c]) & (x_2cm < x_edges[c + 1] + 1e-9)
            sub = h_2cm[np.ix_(ym, xm)]
            vals = sub[np.isfinite(sub)]
            if vals.size > 0:
                h_5cm[r, c] = np.median(vals)
                cell_span[r, c] = vals.max() - vals.min()

    # Clamp obvious outliers before hole filling
    h_5cm[(h_5cm < -0.10) | (h_5cm > 1.75)] = np.nan

    # Iterative 3x3 median fill so mesh is 100% watertight
    h_filled = h_5cm.copy()
    for _ in range(8):
        if np.all(np.isfinite(h_filled)):
            break
        nxt = h_filled.copy()
        for r in range(ny):
            r0, r1 = max(0, r - 1), min(ny, r + 2)
            for c in range(nx):
                if np.isfinite(h_filled[r, c]):
                    continue
                c0, c1 = max(0, c - 1), min(nx, c + 2)
                vals = h_filled[r0:r1, c0:c1]
                vals = vals[np.isfinite(vals)]
                if vals.size >= 2:
                    nxt[r, c] = np.median(vals)
        h_filled = nxt

    # Nearest valid neighbor fallback if anything still NaN
    if not np.all(np.isfinite(h_filled)):
        valid_rc = np.argwhere(np.isfinite(h_filled))
        for r, c in np.argwhere(~np.isfinite(h_filled)):
            d2 = np.sum((valid_rc - np.array([r, c])) ** 2, axis=1)
            nr, nc = valid_rc[int(np.argmin(d2))]
            h_filled[r, c] = h_filled[nr, nc]

    nans_left = int(np.sum(~np.isfinite(h_filled)))

    # Local 3x3 span for foothold safety detection
    neigh_span = np.zeros((ny, nx), dtype=np.float64)
    for r in range(ny):
        r0, r1 = max(0, r - 1), min(ny, r + 2)
        for c in range(nx):
            c0, c1 = max(0, c - 1), min(nx, c + 2)
            raw_s = cell_span[r, c] if np.isfinite(cell_span[r, c]) else 0.0
            neigh_span[r, c] = max(raw_s, float(h_filled[r0:r1, c0:c1].max() - h_filled[r0:r1, c0:c1].min()))

    # Pad 1-ring vertical boundary skirt dropping to SKIRT_Z
    eps = 0.002
    x_pad = np.concatenate([[x_c[0] - eps], x_c, [x_c[-1] + eps]])
    y_pad = np.concatenate([[y_c[0] - eps], y_c, [y_c[-1] + eps]])
    xx_pad, yy_pad = np.meshgrid(x_pad, y_pad)
    zz_pad = np.pad(h_filled, pad_width=1, mode="constant", constant_values=SKIRT_Z)

    return {
        "nx": nx,
        "ny": ny,
        "x_c": x_c,
        "y_c": y_c,
        "z_floor": z_floor,
        "h": h_filled,
        "neigh_span": neigh_span,
        "nans_left": nans_left,
        "xx_pad": xx_pad,
        "yy_pad": yy_pad,
        "zz_pad": zz_pad,
    }


def compute_face_normals(xx: np.ndarray, yy: np.ndarray, zz: np.ndarray) -> np.ndarray:
    """Compute upward unit normal vectors (ny-1, nx-1, 3) for every mesh quad."""
    p00 = np.stack([xx[:-1, :-1], yy[:-1, :-1], zz[:-1, :-1]], axis=-1)
    p10 = np.stack([xx[1:, :-1], yy[1:, :-1], zz[1:, :-1]], axis=-1)
    p01 = np.stack([xx[:-1, 1:], yy[:-1, 1:], zz[:-1, 1:]], axis=-1)
    p11 = np.stack([xx[1:, 1:], yy[1:, 1:], zz[1:, 1:]], axis=-1)

    # Diagonal cross product yields stable quad normal
    d1 = p11 - p00
    d2 = p10 - p01
    n = np.cross(d2, d1)
    norm = np.linalg.norm(n, axis=-1, keepdims=True)
    norm = np.where(norm < 1e-12, 1.0, norm)
    n = n / norm
    # Ensure consistent upward orientation on nearly flat surfaces
    flip = n[..., 2] < -1e-6
    n[flip] = -n[flip]
    return n


def build_rsl_facecolors(grid: dict) -> np.ndarray:
    """Build ETH RSL / ANYmal periwinkle-blue shaded RGBA facecolors."""
    xx, yy, zz = grid["xx_pad"], grid["yy_pad"], grid["zz_pad"]
    ny_f, nx_f = zz.shape[0] - 1, zz.shape[1] - 1

    normals = compute_face_normals(xx, yy, zz)
    ls = LightSource(azdeg=315, altdeg=42)
    az = np.deg2rad(315.0)
    alt = np.deg2rad(42.0)
    light_dir = np.array([
        np.cos(alt) * np.sin(az),
        np.cos(alt) * np.cos(az),
        np.sin(alt),
    ])
    # Check ls exists (used for intensity reference)
    _ = ls

    diffuse = np.clip(np.abs(np.sum(normals * light_dir, axis=-1)), 0.0, 1.0)
    shade = 0.58 + 0.42 * diffuse

    base = np.zeros((ny_f, nx_f, 3), dtype=np.float64)
    base[:, :] = np.array([0.48, 0.69, 0.98])

    # Identify 1-ring boundary skirt quads
    is_skirt = np.zeros((ny_f, nx_f), dtype=bool)
    is_skirt[0, :] = True
    is_skirt[-1, :] = True
    is_skirt[:, 0] = True
    is_skirt[:, -1] = True
    base[is_skirt] = np.array([0.38, 0.57, 0.88])

    rgb = np.clip(base * shade[..., None], 0.0, 1.0)
    rgba = np.ones((ny_f, nx_f, 4), dtype=np.float64)
    rgba[..., :3] = rgb
    return rgba


def build_height_facecolors(grid: dict) -> np.ndarray:
    """Build turbo height-colored shaded RGBA facecolors with slate skirt."""
    xx, yy, zz = grid["xx_pad"], grid["yy_pad"], grid["zz_pad"]
    ny_f, nx_f = zz.shape[0] - 1, zz.shape[1] - 1

    z_face = 0.25 * (zz[:-1, :-1] + zz[1:, :-1] + zz[:-1, 1:] + zz[1:, 1:])
    normals = compute_face_normals(xx, yy, zz)
    az = np.deg2rad(315.0)
    alt = np.deg2rad(45.0)
    light_dir = np.array([
        np.cos(alt) * np.sin(az),
        np.cos(alt) * np.cos(az),
        np.sin(alt),
    ])
    diffuse = np.clip(np.abs(np.sum(normals * light_dir, axis=-1)), 0.0, 1.0)
    shade = 0.68 + 0.32 * diffuse

    cmap = plt.get_cmap("turbo")
    t = np.clip((z_face - 0.0) / 1.70, 0.0, 1.0)
    rgba = cmap(t)

    is_skirt = np.zeros((ny_f, nx_f), dtype=bool)
    is_skirt[0, :] = True
    is_skirt[-1, :] = True
    is_skirt[:, 0] = True
    is_skirt[:, -1] = True
    rgba[is_skirt, :3] = np.array([0.20, 0.25, 0.33])  # slate #334155
    rgba[..., :3] = np.clip(rgba[..., :3] * shade[..., None], 0.0, 1.0)
    rgba[..., 3] = 1.0
    return rgba


def plan_footholds_3d(grid: dict) -> list[dict]:
    """Find safe tread plateaus along centerline and place staggered Go2 footholds."""
    x_c, y_c = grid["x_c"], grid["y_c"]
    h, span = grid["h"], grid["neigh_span"]
    safe = span <= 0.045

    band = (y_c >= -1.05) & (y_c <= -0.65)
    col_h = np.median(h[band, :], axis=0)
    col_safe = np.sum(safe[band, :], axis=0) >= 3

    plateaus = []
    seg = []
    for c in range(len(x_c)):
        if col_safe[c]:
            if not seg or abs(col_h[c] - np.median(col_h[seg])) <= 0.04:
                seg.append(c)
            else:
                plateaus.append(seg)
                seg = [c]
        elif seg:
            plateaus.append(seg)
            seg = []
    if seg:
        plateaus.append(seg)

    merged = []
    for s in plateaus:
        if len(s) < 2:
            continue
        sh = float(np.median(col_h[s]))
        if merged and abs(sh - merged[-1]["h"]) < 0.05 and (s[0] - merged[-1]["cols"][-1]) <= 3:
            cols = merged[-1]["cols"] + s
            merged[-1] = {"cols": cols, "h": float(np.median(col_h[cols]))}
        else:
            merged.append({"cols": s, "h": sh})

    r_left = int(np.argmin(np.abs(y_c - (-0.68))))
    r_right = int(np.argmin(np.abs(y_c - (-0.98))))

    footsteps = []
    for idx, p in enumerate(merged):
        cols = p["cols"]
        lc = [c for c in cols if safe[r_left, c]]
        rc = [c for c in cols if safe[r_right, c]]
        if not lc or not rc:
            continue
        if p["h"] < 0.05:
            c_rear = lc[min(len(lc) - 1, 2)]
            c_front = lc[max(0, len(lc) - 3)]
            footsteps.append({"leg": "RL", "x": float(x_c[c_rear]), "y": float(y_c[r_left]), "z": float(h[r_left, c_rear])})
            footsteps.append({"leg": "RR", "x": float(x_c[c_rear]), "y": float(y_c[r_right]), "z": float(h[r_right, c_rear])})
            if abs(c_front - c_rear) >= 4:
                footsteps.append({"leg": "FL", "x": float(x_c[c_front]), "y": float(y_c[r_left]), "z": float(h[r_left, c_front])})
                footsteps.append({"leg": "FR", "x": float(x_c[c_front]), "y": float(y_c[r_right]), "z": float(h[r_right, c_front])})
        else:
            cl = lc[len(lc) // 2]
            cr = rc[len(rc) // 2]
            footsteps.append({"leg": "FL" if idx % 2 == 1 else "RL", "x": float(x_c[cl]), "y": float(y_c[r_left]), "z": float(h[r_left, cl])})
            footsteps.append({"leg": "FR" if idx % 2 == 1 else "RR", "x": float(x_c[cr]), "y": float(y_c[r_right]), "z": float(h[r_right, cr])})

    return footsteps


def style_3d_axes(ax, elev: float, azim: float, z_max: float = 1.78):
    """Apply crisp 1:1:1 aspect ratio and minimal clean pane styling."""
    x_span = X_MAX - X_MIN
    y_span = Y_MAX - Y_MIN
    z_span = z_max - SKIRT_Z

    ax.set_xlim(X_MIN, X_MAX)
    ax.set_ylim(Y_MIN, Y_MAX)
    ax.set_zlim(SKIRT_Z, z_max)
    ax.set_box_aspect([x_span, y_span, z_span])
    ax.view_init(elev=elev, azim=azim)

    ax.set_facecolor("#ffffff")
    for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
        pane.fill = True
        pane.set_facecolor((0.97, 0.98, 0.99, 1.0))
        pane.set_edgecolor((0.82, 0.86, 0.91, 1.0))
    ax.grid(True, linestyle=":", linewidth=0.5, color="#cbd5e1")
    ax.set_yticks([-1.3, -0.85, -0.4])
    ax.set_xlabel("X (m)", labelpad=10, fontsize=10)
    ax.set_ylabel("Y (m)", labelpad=10, fontsize=10)
    ax.set_zlabel("Elevation H (m)", labelpad=8, fontsize=10)


def render_rsl_mesh(grid: dict):
    """Render Figure 1: ETH RSL / ANYmal style 3D blue wireframe elevation mesh."""
    fc = build_rsl_facecolors(grid)
    xx, yy, zz = grid["xx_pad"], grid["yy_pad"], grid["zz_pad"]

    fig = plt.figure(figsize=(15.5, 11.2), dpi=200, facecolor="#ffffff")
    fig.suptitle(
        f"First Stair Flight — 3D Gridded Elevation Mesh (ETH RSL Style, {grid['nx']}x{grid['ny']} @ 5 cm, z_floor={grid['z_floor']:.3f} m)",
        fontsize=13.5,
        fontweight="bold",
        y=0.97,
        color="#0f172a",
    )

    ax1 = fig.add_subplot(2, 1, 1, projection="3d", computed_zorder=False)
    surf1 = ax1.plot_surface(
        xx, yy, zz,
        facecolors=fc,
        rstride=1, cstride=1,
        linewidth=0.55,
        antialiased=True,
        shade=False,
        zorder=1,
    )
    surf1.set_edgecolor("#0f2347")
    surf1.set_linewidth(0.55)
    style_3d_axes(ax1, elev=30, azim=-48)
    ax1.set_title("Panel A: Isometric 3D Oblique View (elev=30°, azim=-48°)", fontsize=11.5, fontweight="bold", pad=4)

    ax2 = fig.add_subplot(2, 1, 2, projection="3d", computed_zorder=False)
    surf2 = ax2.plot_surface(
        xx, yy, zz,
        facecolors=fc,
        rstride=1, cstride=1,
        linewidth=0.55,
        antialiased=True,
        shade=False,
        zorder=1,
    )
    surf2.set_edgecolor("#0f2347")
    surf2.set_linewidth(0.55)
    style_3d_axes(ax2, elev=16, azim=-68)
    ax2.set_title("Panel B: Low-Angle Side-Oblique Profile (elev=16°, azim=-68°)", fontsize=11.5, fontweight="bold", pad=4)

    fig.subplots_adjust(left=0.02, right=0.98, top=0.92, bottom=0.04, hspace=0.14)
    fig.savefig(OUT_RSL_PNG, bbox_inches="tight", facecolor="#ffffff")
    plt.close(fig)


def render_height_foothold_3d(grid: dict, footsteps: list[dict]):
    """Render Figure 2: Height-colored 3D mesh with planned Go2 footholds."""
    fc = build_height_facecolors(grid)
    xx, yy, zz = grid["xx_pad"], grid["yy_pad"], grid["zz_pad"]

    fig = plt.figure(figsize=(14.5, 8.2), dpi=200, facecolor="#ffffff")
    ax = fig.add_subplot(1, 1, 1, projection="3d", computed_zorder=False)

    surf = ax.plot_surface(
        xx, yy, zz,
        facecolors=fc,
        rstride=1, cstride=1,
        linewidth=0.45,
        antialiased=True,
        shade=False,
        zorder=1,
    )
    surf.set_edgecolor("#111827")
    surf.set_linewidth(0.45)

    # Overlay planned footholds slightly above tread mesh
    left_pts = [f for f in footsteps if f["leg"].endswith("L")]
    right_pts = [f for f in footsteps if f["leg"].endswith("R")]
    if left_pts:
        ax.scatter(
            [p["x"] for p in left_pts],
            [p["y"] for p in left_pts],
            [p["z"] + 0.020 for p in left_pts],
            c="#2563eb", edgecolors="#ffffff", s=78, linewidths=1.3, depthshade=False, zorder=10,
        )
    if right_pts:
        ax.scatter(
            [p["x"] for p in right_pts],
            [p["y"] for p in right_pts],
            [p["z"] + 0.020 for p in right_pts],
            c="#ec4899", edgecolors="#ffffff", s=78, linewidths=1.3, depthshade=False, zorder=10,
        )

    style_3d_axes(ax, elev=32, azim=-50)
    ax.set_title(
        f"First Stair Flight — 3D Height-Colored Grid & Planned Go2 Footholds ({len(footsteps)} steps, 5 cm mesh)",
        fontsize=13,
        fontweight="bold",
        pad=10,
    )

    # Colorbar via ScalarMappable matching height range [0, 1.70]
    sm = plt.cm.ScalarMappable(cmap=plt.get_cmap("turbo"), norm=plt.Normalize(vmin=0.0, vmax=1.70))
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=ax, shrink=0.68, pad=0.06, aspect=24)
    cbar.set_label("Relative Elevation H = Z - Z_floor (m)", fontsize=10.5)

    handles = [
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#2563eb", markeredgecolor="#ffffff", markersize=9, label="Planned FL / RL Foothold"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#ec4899", markeredgecolor="#ffffff", markersize=9, label="Planned FR / RR Foothold"),
        Patch(facecolor="#334155", edgecolor="#111827", label="Vertical Boundary Skirt"),
    ]
    ax.legend(handles=handles, loc="upper left", fontsize=9.5, frameon=True, facecolor="#ffffff", edgecolor="#cbd5e1")

    fig.tight_layout()
    fig.savefig(OUT_FOOTHOLD_PNG, bbox_inches="tight", facecolor="#ffffff")
    plt.close(fig)


def main():
    plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    pts = load_pcd_xyz(PCD_PATH)
    dem_2cm, x_2cm, y_2cm = build_2cm_floor_dem(pts)
    grid = build_watertight_5cm_grid(dem_2cm, x_2cm, y_2cm)
    footsteps = plan_footholds_3d(grid)

    render_rsl_mesh(grid)
    render_height_foothold_3d(grid, footsteps)

    print(f"Loaded {len(pts)} points from {PCD_PATH}")
    print(f"Watertight 5 cm grid: {grid['nx']}x{grid['ny']}, nans_left={grid['nans_left']}, z_floor={grid['z_floor']:.3f} m")
    print(f"Elevation range inside crop: [{grid['h'].min():.3f}, {grid['h'].max():.3f}] m")
    print(f"Placed {len(footsteps)} 3D Go2 footholds")
    print(f"Saved: {OUT_RSL_PNG}")
    print(f"Saved: {OUT_FOOTHOLD_PNG}")


if __name__ == "__main__":
    main()
