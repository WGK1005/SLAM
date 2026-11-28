#!/usr/bin/env python3
"""Generate a self-contained single-file HTML5 3D animation demo showing the
moving 187-point (17x11) /locomotion/height_scan elevation map climbing the
first stair flight from the Mid-70 stairwell PCD under a fixed 3D camera.
"""

import json
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from render_stair_3d_mesh import (
    PCD_PATH,
    X_MAX,
    X_MIN,
    Y_MAX,
    Y_MIN,
    GRID_RES,
    build_2cm_floor_dem,
    build_watertight_5cm_grid,
    load_pcd_xyz,
)

OUT_HTML = os.path.join(SCRIPT_DIR, "stair_187_height_scan_demo.html")

HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>187点高程图楼梯动态更新（固定视角 3D）</title>
  <style>
    :root {
      --bg: #f8fafc;
      --card: #ffffff;
      --border: #e2e8f0;
      --text: #0f172a;
      --muted: #64748b;
      --accent: #2563eb;
      --accent-soft: #eff6ff;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 16px;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    .page {
      max-width: 1380px;
      margin: 0 auto;
      display: flex;
      flex-direction: column;
      gap: 12px;
    }
    .header {
      display: flex;
      justify-content: space-between;
      align-items: baseline;
      flex-wrap: wrap;
      gap: 8px;
      padding: 2px 4px;
    }
    .header h1 {
      margin: 0;
      font-size: 18px;
      font-weight: 700;
      letter-spacing: -0.01em;
    }
    .header .sub {
      font-size: 12.5px;
      color: var(--muted);
    }
    .main-grid {
      display: grid;
      grid-template-columns: minmax(0, 1.85fr) minmax(300px, 0.95fr);
      gap: 12px;
      align-items: stretch;
    }
    @media (max-width: 980px) {
      .main-grid {
        grid-template-columns: 1fr;
      }
    }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 12px;
      box-shadow: 0 1px 2px rgba(15, 23, 42, 0.04);
      display: flex;
      flex-direction: column;
    }
    .card-title {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 8px;
      font-size: 13.5px;
      font-weight: 600;
    }
    .badge {
      font-size: 11.5px;
      font-weight: 600;
      color: var(--accent);
      background: var(--accent-soft);
      padding: 2px 8px;
      border-radius: 999px;
    }
    .canvas-wrap-3d {
      position: relative;
      width: 100%;
      height: 520px;
      border-radius: 8px;
      overflow: hidden;
      background: #ffffff;
      border: 1px solid #f1f5f9;
    }
    .view-hint {
      position: absolute;
      top: 8px;
      left: 10px;
      font-size: 11px;
      color: #475569;
      background: rgba(255, 255, 255, 0.88);
      border: 1px solid #e2e8f0;
      border-radius: 6px;
      padding: 3px 8px;
      pointer-events: none;
      user-select: none;
    }
    #canvas3d {
      cursor: grab;
      touch-action: none;
    }
    #canvas3d:active {
      cursor: grabbing;
    }
    .canvas-wrap-2d {
      position: relative;
      width: 100%;
      height: 290px;
      border-radius: 8px;
      overflow: hidden;
      background: #ffffff;
      border: 1px solid #f1f5f9;
    }
    canvas {
      display: block;
      width: 100%;
      height: 100%;
    }
    .stats-grid {
      display: grid;
      grid-template-columns: repeat(2, 1fr);
      gap: 8px;
      margin-top: 10px;
    }
    .stat-box {
      background: #f8fafc;
      border: 1px solid #e2e8f0;
      border-radius: 7px;
      padding: 7px 10px;
    }
    .stat-label {
      font-size: 11px;
      color: var(--muted);
    }
    .stat-value {
      font-size: 14px;
      font-weight: 700;
      font-variant-numeric: tabular-nums;
      margin-top: 2px;
    }
    .note-row {
      margin-top: 10px;
      font-size: 11.8px;
      color: var(--muted);
      line-height: 1.5;
    }
    .controls {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 10px 14px;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 12px;
      box-shadow: 0 1px 2px rgba(15, 23, 42, 0.04);
    }
    .btn {
      border: 1px solid #cbd5e1;
      background: #ffffff;
      color: var(--text);
      border-radius: 7px;
      padding: 6px 12px;
      font-size: 12.5px;
      font-weight: 600;
      cursor: pointer;
      transition: background 0.15s, border-color 0.15s;
    }
    .btn:hover { background: #f1f5f9; }
    .btn-primary {
      background: var(--accent);
      color: #ffffff;
      border-color: var(--accent);
    }
    .btn-primary:hover { background: #1d4ed8; }
    .slider-group {
      flex: 1 1 240px;
      display: flex;
      align-items: center;
      gap: 8px;
      font-size: 12.5px;
    }
    .slider-group input[type="range"] {
      flex: 1;
      accent-color: var(--accent);
      cursor: pointer;
    }
    .ctrl-item {
      display: flex;
      align-items: center;
      gap: 6px;
      font-size: 12.5px;
      color: var(--text);
    }
    select {
      border: 1px solid #cbd5e1;
      border-radius: 6px;
      padding: 4px 8px;
      font-size: 12.5px;
      background: #ffffff;
      color: var(--text);
    }
    label.check {
      display: flex;
      align-items: center;
      gap: 5px;
      font-size: 12.5px;
      cursor: pointer;
      user-select: none;
    }
  </style>
</head>
<body>
  <div class="page">
    <div class="header">
      <h1>第一段楼梯 187 点高程图动态更新（可拖拽 3D 视角 · 固定世界坐标系）</h1>
      <div class="sub">实测点云第一段楼梯 · 17×11 (1.6 m × 1.0 m, 10 cm 间距) · 固定世界坐标系</div>
    </div>

    <div class="main-grid">
      <div class="card">
        <div class="card-title">
          <span>可旋转 3D 局部高程网格（ETH RSL 风格）</span>
          <span class="badge" id="badge-step">x_base = 3.00 m | 10°, -84°</span>
        </div>
        <div class="canvas-wrap-3d">
          <canvas id="canvas3d"></canvas>
          <div class="view-hint">左键拖拽旋转 · 滚轮缩放 · 双击复位视角</div>
        </div>
      </div>

      <div class="card">
        <div class="card-title">
          <span>/locomotion/height_scan 实时矩阵 (17×11 = 187 点)</span>
          <span class="badge">100% 有效</span>
        </div>
        <div class="canvas-wrap-2d">
          <canvas id="canvas2d"></canvas>
        </div>
        <div class="stats-grid">
          <div class="stat-box">
            <div class="stat-label">中心位置 x_base / y_base</div>
            <div class="stat-value" id="stat-pos">3.00 m, -0.85 m</div>
          </div>
          <div class="stat-box">
            <div class="stat-label">估计机身高度 base_z (相对地面)</div>
            <div class="stat-value" id="stat-basez">+0.320 m</div>
          </div>
          <div class="stat-box">
            <div class="stat-label">187点局部高程 [min, max]</div>
            <div class="stat-value" id="stat-range">+0.00 ~ +0.30 m</div>
          </div>
          <div class="stat-box">
            <div class="stat-label">最大相邻采样台阶落差 ΔH</div>
            <div class="stat-value" id="stat-step">0.15 m</div>
          </div>
        </div>
        <div class="note-row">
          世界坐标系（<code>X / Y / Z</code>）固定在空间中；左侧支持鼠标拖拽 360° 旋转与滚轮缩放观察 <strong>17×11（187 个采样点）</strong> 3D 网格块在楼梯上的实时高程更新。右侧同步显示实时 <code>10 cm × 10 cm</code> 矩阵。
        </div>
      </div>
    </div>

    <div class="controls">
      <button class="btn btn-primary" id="btn-play">暂停</button>
      <button class="btn" id="btn-reset">重置</button>

      <div class="slider-group">
        <span>位置</span>
        <input type="range" id="slider-x" min="0" max="1000" value="0" />
      </div>

      <div class="ctrl-item">
        <span>速度</span>
        <select id="sel-speed">
          <option value="0.3">0.3×</option>
          <option value="0.6" selected>0.6×</option>
          <option value="1.0">1.0×</option>
          <option value="1.6">1.6×</option>
        </select>
      </div>

      <div class="ctrl-item">
        <span>视角</span>
        <select id="sel-view">
          <option value="side" selected>侧面微斜 (10°, -84°)</option>
          <option value="profile">纯侧面 (4°, -89°)</option>
          <option value="oblique">侧上方 (22°, -72°)</option>
        </select>
      </div>

      <div class="ctrl-item">
        <span>配色</span>
        <select id="sel-color">
          <option value="rsl" selected>RSL 蓝网格</option>
          <option value="turbo">高度色谱 (Turbo)</option>
        </select>
      </div>

      <div class="ctrl-item">
        <span>循环</span>
        <select id="sel-loop">
          <option value="pingpong" selected>往返爬楼</option>
          <option value="loop">单向循环</option>
        </select>
      </div>

      <label class="check">
        <input type="checkbox" id="chk-ref" checked />
        显示楼梯参考线
      </label>
    </div>
  </div>

  <script>
    const STAIR_DATA = __STAIR_DATA_JSON__;

    // 187-point /locomotion/height_scan pattern:
    // X: 17 points [-0.80 .. +0.80] step 0.10
    // Y: 11 points [-0.50 .. +0.50] step 0.10
    const NX_SCAN = 17;
    const NY_SCAN = 11;
    const DX_SCAN = 0.10;
    const DY_SCAN = 0.10;

    // Robot trajectory strictly inside first stair flight corridor
    const X_TRAJ_MIN = 3.00;
    const X_TRAJ_MAX = 5.55;
    const Y_BASE = -0.85;

    // Fixed camera parameters (ETH RSL side-oblique 3D angle by default, locked)
    const VIEW_PRESETS = {
      side: [10.0, -84.0],
      profile: [4.0, -89.0],
      oblique: [22.0, -72.0]
    };
    const WORLD_CENTER = {
      x: 0.5 * (STAIR_DATA.x_min + STAIR_DATA.x_max),
      y: 0.5 * (STAIR_DATA.y_min + STAIR_DATA.y_max),
      z: 0.78
    };

    let CAM_W = { x: 0, y: 0, z: 0 };
    let CAM_U = { x: 1, y: 0, z: 0 };
    let CAM_V = { x: 0, y: 0, z: 1 };

    function setCameraView(elevDeg, azimDeg) {
      const el = Math.PI * elevDeg / 180.0;
      const az = Math.PI * azimDeg / 180.0;
      // Camera viewing direction (from scene center toward camera)
      CAM_W = {
        x: Math.cos(el) * Math.cos(az),
        y: Math.cos(el) * Math.sin(az),
        z: Math.sin(el)
      };
      // Screen right axis = normalize([0,0,1] x CAM_W) = [-sin(az), cos(az), 0]
      CAM_U = {
        x: -Math.sin(az),
        y: Math.cos(az),
        z: 0.0
      };
      // Screen up axis = CAM_W x CAM_U
      CAM_V = {
        x: CAM_W.y * CAM_U.z - CAM_W.z * CAM_U.y,
        y: CAM_W.z * CAM_U.x - CAM_W.x * CAM_U.z,
        z: CAM_W.x * CAM_U.y - CAM_W.y * CAM_U.x
      };
    }

    setCameraView(10.0, -84.0);

    // Light direction for RSL-style facet shading
    const L_AZ = Math.PI * 315.0 / 180.0;
    const L_EL = Math.PI * 44.0 / 180.0;
    const LIGHT_DIR = {
      x: Math.cos(L_EL) * Math.sin(L_AZ),
      y: Math.cos(L_EL) * Math.cos(L_AZ),
      z: Math.sin(L_EL)
    };

    // Bilinear sampling from embedded 5 cm grid
    function sampleStairH(wx, wy) {
      const fx = (wx - STAIR_DATA.x0) / STAIR_DATA.dx;
      const fy = (wy - STAIR_DATA.y0) / STAIR_DATA.dy;
      const c0 = Math.max(0, Math.min(STAIR_DATA.nx - 2, Math.floor(fx)));
      const r0 = Math.max(0, Math.min(STAIR_DATA.ny - 2, Math.floor(fy)));
      const tx = Math.max(0, Math.min(1, fx - c0));
      const ty = Math.max(0, Math.min(1, fy - r0));

      const h = STAIR_DATA.h;
      const v00 = h[r0][c0];
      const v10 = h[r0][c0 + 1];
      const v01 = h[r0 + 1][c0];
      const v11 = h[r0 + 1][c0 + 1];
      return (1 - tx) * (1 - ty) * v00 +
             tx * (1 - ty) * v10 +
             (1 - tx) * ty * v01 +
             tx * ty * v11;
    }

    function turboRGB(t) {
      const x = Math.max(0, Math.min(1, t));
      // Compact smooth Turbo-like LUT stops
      const stops = [
        [0.00, [48, 18, 59]],
        [0.15, [68, 84, 196]],
        [0.32, [40, 168, 236]],
        [0.50, [67, 224, 128]],
        [0.68, [202, 228, 54]],
        [0.84, [251, 133, 35]],
        [1.00, [154, 15, 19]]
      ];
      for (let i = 0; i < stops.length - 1; i++) {
        const [t0, c0] = stops[i];
        const [t1, c1] = stops[i + 1];
        if (x <= t1) {
          const u = (x - t0) / (t1 - t0);
          return [
            Math.round(c0[0] + u * (c1[0] - c0[0])),
            Math.round(c0[1] + u * (c1[1] - c0[1])),
            Math.round(c0[2] + u * (c1[2] - c0[2]))
          ];
        }
      }
      return [154, 15, 19];
    }

    function projectPoint(p, scale, cx2d, cy2d) {
      const rx = p.x - WORLD_CENTER.x;
      const ry = p.y - WORLD_CENTER.y;
      const rz = p.z - WORLD_CENTER.z;
      const sx = rx * CAM_U.x + ry * CAM_U.y + rz * CAM_U.z;
      const sy = rx * CAM_V.x + ry * CAM_V.y + rz * CAM_V.z;
      const depth = rx * CAM_W.x + ry * CAM_W.y + rz * CAM_W.z;
      return {
        x: cx2d + sx * scale,
        y: cy2d - sy * scale,
        depth
      };
    }

    function quadShade(p0, p1, p2, p3) {
      const d1x = p2.x - p0.x, d1y = p2.y - p0.y, d1z = p2.z - p0.z;
      const d2x = p1.x - p3.x, d2y = p1.y - p3.y, d2z = p1.z - p3.z;
      let nx = d2y * d1z - d2z * d1y;
      let ny = d2z * d1x - d2x * d1z;
      let nz = d2x * d1y - d2y * d1x;
      const len = Math.hypot(nx, ny, nz) || 1.0;
      nx /= len; ny /= len; nz /= len;
      const dot = Math.abs(nx * LIGHT_DIR.x + ny * LIGHT_DIR.y + nz * LIGHT_DIR.z);
      return 0.58 + 0.42 * Math.min(1.0, dot);
    }

    // Build 187-point grid at current x_base
    function sample187Grid(xBase) {
      const pts = [];
      let minH = Infinity;
      let maxH = -Infinity;
      let maxStep = 0.0;
      let sumCenter = 0.0;
      let cntCenter = 0;

      for (let r = 0; r < NY_SCAN; r++) {
        const dy = (r - 5) * DY_SCAN;
        const row = [];
        for (let c = 0; c < NX_SCAN; c++) {
          const dx = (c - 8) * DX_SCAN;
          const wx = xBase + dx;
          const wy = Y_BASE + dy;
          const h = sampleStairH(wx, wy);
          row.push({ x: wx, y: wy, z: h, dx, dy });
          if (h < minH) minH = h;
          if (h > maxH) maxH = h;
          if (Math.abs(dx) <= 0.15 && Math.abs(dy) <= 0.15) {
            sumCenter += h;
            cntCenter++;
          }
        }
        pts.push(row);
      }

      for (let r = 0; r < NY_SCAN; r++) {
        for (let c = 0; c < NX_SCAN; c++) {
          if (c + 1 < NX_SCAN) {
            maxStep = Math.max(maxStep, Math.abs(pts[r][c + 1].z - pts[r][c].z));
          }
          if (r + 1 < NY_SCAN) {
            maxStep = Math.max(maxStep, Math.abs(pts[r + 1][c].z - pts[r][c].z));
          }
        }
      }

      const hCenterSmooth = sumCenter / Math.max(1, cntCenter);
      return {
        pts,
        minH,
        maxH,
        maxStep,
        hCenter: pts[5][8].z,
        baseZ: hCenterSmooth + 0.32
      };
    }

    function drawArrow3D(ctx, pStart, pEnd, color, label, scale, cx2d, cy2d) {
      const a = projectPoint(pStart, scale, cx2d, cy2d);
      const b = projectPoint(pEnd, scale, cx2d, cy2d);
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const len = Math.hypot(dx, dy);
      ctx.strokeStyle = color;
      ctx.fillStyle = color;
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
      if (len > 8) {
        const ux = dx / len, uy = dy / len;
        const px = -uy, py = ux;
        const head = 8.0, wing = 3.8;
        ctx.beginPath();
        ctx.moveTo(b.x, b.y);
        ctx.lineTo(b.x - ux * head + px * wing, b.y - uy * head + py * wing);
        ctx.lineTo(b.x - ux * head - px * wing, b.y - uy * head - py * wing);
        ctx.closePath();
        ctx.fill();
        if (label) {
          ctx.font = "bold 11.5px sans-serif";
          ctx.textAlign = "center";
          ctx.fillText(label, b.x + ux * 14, b.y + uy * 14 + 4);
        }
      }
    }

    // Draw fixed world coordinate system (strictly anchored in world space) and optional ghost staircase
    function drawFixedEnvironment(ctx, scale, cx2d, cy2d, showGhost) {
      const x0 = STAIR_DATA.x_min, x1 = STAIR_DATA.x_max;
      const y0 = STAIR_DATA.y_min, y1 = STAIR_DATA.y_max;
      const z0 = -0.18, z1 = 1.75;

      // Choose the farther back walls dynamically so 360-deg rotation stays unobstructed
      const yWall = CAM_W.y < 0 ? y1 : y0;
      const xWall = CAM_W.x > 0 ? x0 : x1;

      ctx.save();

      // Fixed floor slab at z = -0.18 m
      const floorQuad = [
        { x: x0, y: y0, z: z0 }, { x: x1, y: y0, z: z0 },
        { x: x1, y: y1, z: z0 }, { x: x0, y: y1, z: z0 }
      ].map(p => projectPoint(p, scale, cx2d, cy2d));
      ctx.fillStyle = "rgba(241, 245, 249, 0.65)";
      ctx.beginPath();
      ctx.moveTo(floorQuad[0].x, floorQuad[0].y);
      for (let i = 1; i < 4; i++) ctx.lineTo(floorQuad[i].x, floorQuad[i].y);
      ctx.closePath();
      ctx.fill();

      // Fixed back walls frames
      const backXWall = [
        { x: x0, y: yWall, z: z0 }, { x: x1, y: yWall, z: z0 },
        { x: x1, y: yWall, z: z1 }, { x: x0, y: yWall, z: z1 }
      ].map(p => projectPoint(p, scale, cx2d, cy2d));
      const backYWall = [
        { x: xWall, y: y0, z: z0 }, { x: xWall, y: y1, z: z0 },
        { x: xWall, y: y1, z: z1 }, { x: xWall, y: y0, z: z1 }
      ].map(p => projectPoint(p, scale, cx2d, cy2d));

      ctx.strokeStyle = "#cbd5e1";
      ctx.lineWidth = 1.0;
      for (const wall of [floorQuad, backXWall, backYWall]) {
        ctx.beginPath();
        ctx.moveTo(wall[0].x, wall[0].y);
        for (let i = 1; i < 4; i++) ctx.lineTo(wall[i].x, wall[i].y);
        ctx.closePath();
        ctx.stroke();
      }

      // Floor & wall grid lines (fixed world coordinates)
      ctx.strokeStyle = "#e2e8f0";
      ctx.lineWidth = 0.8;
      for (let xt = 2.5; xt <= 6.01; xt += 0.5) {
        const pF0 = projectPoint({ x: xt, y: y0, z: z0 }, scale, cx2d, cy2d);
        const pF1 = projectPoint({ x: xt, y: y1, z: z0 }, scale, cx2d, cy2d);
        const pW0 = projectPoint({ x: xt, y: yWall, z: z0 }, scale, cx2d, cy2d);
        const pW1 = projectPoint({ x: xt, y: yWall, z: z1 }, scale, cx2d, cy2d);
        ctx.beginPath();
        ctx.moveTo(pF0.x, pF0.y); ctx.lineTo(pF1.x, pF1.y);
        ctx.moveTo(pW0.x, pW0.y); ctx.lineTo(pW1.x, pW1.y);
        ctx.stroke();
      }
      for (const yt of [y0, -0.85, y1]) {
        const pF0 = projectPoint({ x: x0, y: yt, z: z0 }, scale, cx2d, cy2d);
        const pF1 = projectPoint({ x: x1, y: yt, z: z0 }, scale, cx2d, cy2d);
        const pW0 = projectPoint({ x: xWall, y: yt, z: z0 }, scale, cx2d, cy2d);
        const pW1 = projectPoint({ x: xWall, y: yt, z: z1 }, scale, cx2d, cy2d);
        ctx.beginPath();
        ctx.moveTo(pF0.x, pF0.y); ctx.lineTo(pF1.x, pF1.y);
        ctx.moveTo(pW0.x, pW0.y); ctx.lineTo(pW1.x, pW1.y);
        ctx.stroke();
      }
      for (let zt = 0.0; zt <= 1.61; zt += 0.4) {
        const pX0 = projectPoint({ x: x0, y: yWall, z: zt }, scale, cx2d, cy2d);
        const pX1 = projectPoint({ x: x1, y: yWall, z: zt }, scale, cx2d, cy2d);
        const pY0 = projectPoint({ x: xWall, y: y0, z: zt }, scale, cx2d, cy2d);
        const pY1 = projectPoint({ x: xWall, y: y1, z: zt }, scale, cx2d, cy2d);
        ctx.beginPath();
        ctx.moveTo(pX0.x, pX0.y); ctx.lineTo(pX1.x, pX1.y);
        ctx.moveTo(pY0.x, pY0.y); ctx.lineTo(pY1.x, pY1.y);
        ctx.stroke();
      }

      // Fixed RGB world coordinate axes anchored at (x0, y0, z0)
      drawArrow3D(ctx, { x: x0, y: y0, z: z0 }, { x: x1 + 0.12, y: y0, z: z0 }, "#dc2626", "X (m)", scale, cx2d, cy2d);
      drawArrow3D(ctx, { x: x0, y: y0, z: z0 }, { x: x0, y: y1 + 0.10, z: z0 }, "#16a34a", "Y (m)", scale, cx2d, cy2d);
      drawArrow3D(ctx, { x: x0, y: y0, z: z0 }, { x: x0, y: y0, z: z1 + 0.08 }, "#2563eb", "Z / H (m)", scale, cx2d, cy2d);

      // Fixed axis tick labels
      ctx.font = "10.5px sans-serif";
      ctx.fillStyle = "#64748b";
      ctx.textAlign = "center";
      for (let xt = 2.5; xt <= 6.01; xt += 0.5) {
        const p = projectPoint({ x: xt, y: y0, z: z0 }, scale, cx2d, cy2d);
        ctx.fillText(xt.toFixed(1), p.x, p.y + 13);
      }
      for (const yt of [-1.4, -0.85, -0.3]) {
        const p = projectPoint({ x: x0, y: yt, z: z0 }, scale, cx2d, cy2d);
        ctx.fillText(yt.toFixed(2), p.x - 16, p.y + 4);
      }
      ctx.textAlign = "right";
      for (let zt = 0.0; zt <= 1.61; zt += 0.4) {
        const p = projectPoint({ x: x0, y: y0, z: zt }, scale, cx2d, cy2d);
        ctx.fillText("+" + zt.toFixed(1), p.x - 6, p.y + 3.5);
      }

      // Faint ghost wireframe of the static staircase (only for spatial reference)
      if (showGhost) {
        ctx.strokeStyle = "rgba(148, 163, 184, 0.28)";
        ctx.lineWidth = 0.85;
        const h = STAIR_DATA.h;
        for (let r = 0; r < STAIR_DATA.ny; r += 2) {
          ctx.beginPath();
          for (let c = 0; c < STAIR_DATA.nx; c++) {
            const wx = STAIR_DATA.x0 + c * STAIR_DATA.dx;
            const wy = STAIR_DATA.y0 + r * STAIR_DATA.dy;
            const p = projectPoint({ x: wx, y: wy, z: h[r][c] }, scale, cx2d, cy2d);
            if (c === 0) ctx.moveTo(p.x, p.y);
            else ctx.lineTo(p.x, p.y);
          }
          ctx.stroke();
        }
        for (let c = 0; c < STAIR_DATA.nx; c += 2) {
          ctx.beginPath();
          for (let r = 0; r < STAIR_DATA.ny; r++) {
            const wx = STAIR_DATA.x0 + c * STAIR_DATA.dx;
            const wy = STAIR_DATA.y0 + r * STAIR_DATA.dy;
            const p = projectPoint({ x: wx, y: wy, z: h[r][c] }, scale, cx2d, cy2d);
            if (r === 0) ctx.moveTo(p.x, p.y);
            else ctx.lineTo(p.x, p.y);
          }
          ctx.stroke();
        }
      }
      ctx.restore();
    }

    function drawActive187Mesh(ctx, scale, cx2d, cy2d, scan, colorMode) {
      const pts = scan.pts;
      const skirtBottom = Math.max(-0.18, scan.minH - 0.34);
      const faces = [];

      function pushQuad(p0, p1, p2, p3, isSkirt) {
        const q0 = projectPoint(p0, scale, cx2d, cy2d);
        const q1 = projectPoint(p1, scale, cx2d, cy2d);
        const q2 = projectPoint(p2, scale, cx2d, cy2d);
        const q3 = projectPoint(p3, scale, cx2d, cy2d);
        const depth = 0.25 * (q0.depth + q1.depth + q2.depth + q3.depth);
        const zAvg = 0.25 * (p0.z + p1.z + p2.z + p3.z);
        const shade = quadShade(p0, p1, p2, p3);

        let r, g, b;
        if (colorMode === "rsl") {
          const baseR = isSkirt ? 96 : 122;
          const baseG = isSkirt ? 144 : 176;
          const baseB = isSkirt ? 224 : 250;
          r = Math.min(255, Math.round(baseR * shade));
          g = Math.min(255, Math.round(baseG * shade));
          b = Math.min(255, Math.round(baseB * shade));
        } else {
          if (isSkirt) {
            r = Math.round(51 * shade);
            g = Math.round(65 * shade);
            b = Math.round(85 * shade);
          } else {
            const rgb = turboRGB(zAvg / 1.68);
            const k = 0.68 + 0.32 * ((shade - 0.58) / 0.42);
            r = Math.min(255, Math.round(rgb[0] * k));
            g = Math.min(255, Math.round(rgb[1] * k));
            b = Math.min(255, Math.round(rgb[2] * k));
          }
        }
        faces.push({
          pts2d: [q0, q1, q2, q3],
          depth,
          fill: `rgb(${r},${g},${b})`,
          stroke: colorMode === "rsl" ? "#0f2347" : "#111827"
        });
      }

      // 16 x 10 surface quads
      for (let r = 0; r < NY_SCAN - 1; r++) {
        for (let c = 0; c < NX_SCAN - 1; c++) {
          pushQuad(pts[r][c], pts[r][c + 1], pts[r + 1][c + 1], pts[r + 1][c], false);
        }
      }

      // 4 perimeter vertical skirts (RSL slab look)
      for (let c = 0; c < NX_SCAN - 1; c++) {
        // Front edge (r = 0)
        const a = pts[0][c], b = pts[0][c + 1];
        pushQuad(a, b, { x: b.x, y: b.y, z: skirtBottom }, { x: a.x, y: a.y, z: skirtBottom }, true);
        // Back edge (r = NY_SCAN - 1)
        const c1 = pts[NY_SCAN - 1][c], d1 = pts[NY_SCAN - 1][c + 1];
        pushQuad(c1, d1, { x: d1.x, y: d1.y, z: skirtBottom }, { x: c1.x, y: c1.y, z: skirtBottom }, true);
      }
      for (let r = 0; r < NY_SCAN - 1; r++) {
        // Left edge (c = 0)
        const a = pts[r][0], b = pts[r + 1][0];
        pushQuad(a, b, { x: b.x, y: b.y, z: skirtBottom }, { x: a.x, y: a.y, z: skirtBottom }, true);
        // Right edge (c = NX_SCAN - 1)
        const c1 = pts[r][NX_SCAN - 1], d1 = pts[r + 1][NX_SCAN - 1];
        pushQuad(c1, d1, { x: d1.x, y: d1.y, z: skirtBottom }, { x: c1.x, y: c1.y, z: skirtBottom }, true);
      }

      // Painter's algorithm: farthest first
      faces.sort((f1, f2) => f1.depth - f2.depth);

      ctx.save();
      ctx.lineWidth = 0.85;
      ctx.lineJoin = "round";
      for (const f of faces) {
        ctx.beginPath();
        ctx.moveTo(f.pts2d[0].x, f.pts2d[0].y);
        ctx.lineTo(f.pts2d[1].x, f.pts2d[1].y);
        ctx.lineTo(f.pts2d[2].x, f.pts2d[2].y);
        ctx.lineTo(f.pts2d[3].x, f.pts2d[3].y);
        ctx.closePath();
        ctx.fillStyle = f.fill;
        ctx.fill();
        ctx.strokeStyle = f.stroke;
        ctx.stroke();
      }

      // Draw all 187 sample points cleanly on top of the active grid
      const samplePts = [];
      for (let r = 0; r < NY_SCAN; r++) {
        for (let c = 0; c < NX_SCAN; c++) {
          const p3 = pts[r][c];
          const q = projectPoint(p3, scale, cx2d, cy2d);
          samplePts.push({ q, isCenter: (r === 5 && c === 8) });
        }
      }
      samplePts.sort((a, b) => a.q.depth - b.q.depth);

      for (const sp of samplePts) {
        ctx.beginPath();
        ctx.arc(sp.q.x, sp.q.y, sp.isCenter ? 4.2 : 2.1, 0, Math.PI * 2);
        ctx.fillStyle = sp.isCenter ? "#ef4444" : (colorMode === "rsl" ? "#eff6ff" : "#ffffff");
        ctx.fill();
        ctx.lineWidth = sp.isCenter ? 1.4 : 0.8;
        ctx.strokeStyle = sp.isCenter ? "#ffffff" : "#0f172a";
        ctx.stroke();
      }

      // Minimal robot base marker (just a plumb stem + base_z center indicator)
      const pGround = projectPoint(pts[5][8], scale, cx2d, cy2d);
      const pBase = projectPoint({ x: pts[5][8].x, y: pts[5][8].y, z: scan.baseZ }, scale, cx2d, cy2d);
      ctx.strokeStyle = "#ef4444";
      ctx.lineWidth = 1.6;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(pGround.x, pGround.y);
      ctx.lineTo(pBase.x, pBase.y);
      ctx.stroke();
      ctx.setLineDash([]);

      // Subtle robot chassis bar along X (+/-0.24 m) so orientation & base height are unmistakable
      const pRear = projectPoint({ x: pts[5][8].x - 0.24, y: Y_BASE, z: scan.baseZ }, scale, cx2d, cy2d);
      const pFront = projectPoint({ x: pts[5][8].x + 0.24, y: Y_BASE, z: scan.baseZ }, scale, cx2d, cy2d);
      ctx.strokeStyle = "#dc2626";
      ctx.lineWidth = 4.0;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(pRear.x, pRear.y);
      ctx.lineTo(pFront.x, pFront.y);
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(pBase.x, pBase.y, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = "#ffffff";
      ctx.fill();
      ctx.lineWidth = 2.0;
      ctx.strokeStyle = "#dc2626";
      ctx.stroke();

      ctx.font = "bold 11.5px sans-serif";
      ctx.fillStyle = "#dc2626";
      ctx.textAlign = "center";
      ctx.fillText("base (17×11中心)", pBase.x, pBase.y - 10);
      ctx.restore();
    }

    // Draw synchronous 2D 17x11 height-scan matrix on right panel
    function draw2DMatrix(canvas2d, scan) {
      const dpr = window.devicePixelRatio || 1;
      const w = canvas2d.clientWidth;
      const h = canvas2d.clientHeight;
      if (canvas2d.width !== Math.round(w * dpr) || canvas2d.height !== Math.round(h * dpr)) {
        canvas2d.width = Math.round(w * dpr);
        canvas2d.height = Math.round(h * dpr);
      }
      const ctx = canvas2d.getContext("2d");
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      const padL = 44, padR = 54, padT = 22, padB = 34;
      const gridW = w - padL - padR;
      const gridH = h - padT - padB;
      const cell = Math.min(gridW / NX_SCAN, gridH / NY_SCAN);
      const ox = padL + 0.5 * (gridW - cell * NX_SCAN);
      const oy = padT + 0.5 * (gridH - cell * NY_SCAN);

      // Local height normalization within [minH - 0.02, maxH + 0.02] or fixed [0, 1.68]
      for (let r = 0; r < NY_SCAN; r++) {
        // r=0 is y=-0.50 (bottom), r=10 is y=+0.50 (top)
        const drawR = NY_SCAN - 1 - r;
        for (let c = 0; c < NX_SCAN; c++) {
          const val = scan.pts[r][c].z;
          const rgb = turboRGB(val / 1.68);
          ctx.fillStyle = `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;
          const x = ox + c * cell;
          const y = oy + drawR * cell;
          ctx.fillRect(x, y, cell, cell);
          ctx.strokeStyle = "rgba(15, 23, 42, 0.35)";
          ctx.lineWidth = 0.7;
          ctx.strokeRect(x, y, cell, cell);
        }
      }

      // Center marker (0,0)
      const cxCell = ox + 8 * cell + cell * 0.5;
      const cyCell = oy + 5 * cell + cell * 0.5;
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 2.0;
      ctx.strokeRect(ox + 8 * cell, oy + 5 * cell, cell, cell);
      ctx.beginPath();
      ctx.arc(cxCell, cyCell, 3.0, 0, Math.PI * 2);
      ctx.fillStyle = "#ef4444";
      ctx.fill();

      // Axis ticks
      ctx.fillStyle = "#475569";
      ctx.font = "10.5px sans-serif";
      ctx.textAlign = "center";
      for (const idx of [0, 4, 8, 12, 16]) {
        const dx = (idx - 8) * DX_SCAN;
        ctx.fillText((dx >= 0 ? "+" : "") + dx.toFixed(1), ox + (idx + 0.5) * cell, oy + NY_SCAN * cell + 14);
      }
      ctx.fillText("ΔX (m) [后 -> 前]", ox + 0.5 * NX_SCAN * cell, oy + NY_SCAN * cell + 28);

      ctx.textAlign = "right";
      for (const rIdx of [0, 5, 10]) {
        const dy = (rIdx - 5) * DY_SCAN;
        const drawR = NY_SCAN - 1 - rIdx;
        ctx.fillText((dy >= 0 ? "+" : "") + dy.toFixed(1), ox - 5, oy + (drawR + 0.5) * cell + 3.5);
      }

      // Colorbar on right
      const barX = ox + NX_SCAN * cell + 12;
      const barW = 10;
      const barH = NY_SCAN * cell;
      for (let py = 0; py < barH; py++) {
        const t = 1.0 - py / Math.max(1, barH - 1);
        const rgb = turboRGB(t);
        ctx.fillStyle = `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;
        ctx.fillRect(barX, oy + py, barW, 1.5);
      }
      ctx.strokeStyle = "#94a3b8";
      ctx.strokeRect(barX, oy, barW, barH);
      ctx.textAlign = "left";
      ctx.fillStyle = "#475569";
      ctx.fillText("1.7m", barX + 14, oy + 8);
      ctx.fillText("0.8m", barX + 14, oy + 0.5 * barH + 3);
      ctx.fillText("0.0m", barX + 14, oy + barH);
    }

    // Main animation state
    const canvas3d = document.getElementById("canvas3d");
    const canvas2d = document.getElementById("canvas2d");
    const btnPlay = document.getElementById("btn-play");
    const btnReset = document.getElementById("btn-reset");
    const sliderX = document.getElementById("slider-x");
    const selSpeed = document.getElementById("sel-speed");
    const selView = document.getElementById("sel-view");
    const selColor = document.getElementById("sel-color");
    const selLoop = document.getElementById("sel-loop");
    const chkRef = document.getElementById("chk-ref");

    let playing = true;
    let progress = 0.0; // 0 .. 1 along [X_TRAJ_MIN, X_TRAJ_MAX]
    let dir = 1;
    let lastTs = null;

    let camElev = 10.0;
    let camAzim = -84.0;
    let camZoom = 1.0;

    function applyPresetView() {
      const preset = VIEW_PRESETS[selView.value] || VIEW_PRESETS.side;
      camElev = preset[0];
      camAzim = preset[1];
      camZoom = 1.0;
      setCameraView(camElev, camAzim);
    }

    function renderFrame() {
      const xBase = X_TRAJ_MIN + progress * (X_TRAJ_MAX - X_TRAJ_MIN);
      const scan = sample187Grid(xBase);

      // Update 3D canvas
      const dpr = window.devicePixelRatio || 1;
      const w = canvas3d.clientWidth;
      const h = canvas3d.clientHeight;
      if (canvas3d.width !== Math.round(w * dpr) || canvas3d.height !== Math.round(h * dpr)) {
        canvas3d.width = Math.round(w * dpr);
        canvas3d.height = Math.round(h * dpr);
      }
      const ctx = canvas3d.getContext("2d");
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      // Fit scale with interactive zoom while keeping fixed world origin
      const scale = Math.min((w - 80) / 4.55, (h - 70) / 2.30) * camZoom;
      const cx2d = w * 0.49;
      const cy2d = h * 0.54;

      drawFixedEnvironment(ctx, scale, cx2d, cy2d, chkRef.checked);
      drawActive187Mesh(ctx, scale, cx2d, cy2d, scan, selColor.value);

      // Update 2D matrix & readouts
      draw2DMatrix(canvas2d, scan);
      document.getElementById("badge-step").textContent =
        `x_base = ${xBase.toFixed(2)} m | ${camElev.toFixed(0)}°, ${camAzim.toFixed(0)}°`;
      document.getElementById("stat-pos").textContent = `${xBase.toFixed(2)} m, ${Y_BASE.toFixed(2)} m`;
      document.getElementById("stat-basez").textContent = `+${scan.baseZ.toFixed(3)} m`;
      document.getElementById("stat-range").textContent = `+${scan.minH.toFixed(2)} ~ +${scan.maxH.toFixed(2)} m`;
      document.getElementById("stat-step").textContent = `${scan.maxStep.toFixed(2)} m`;
      sliderX.value = Math.round(progress * 1000);
    }

    function tick(ts) {
      if (lastTs === null) lastTs = ts;
      const dt = Math.min(0.05, (ts - lastTs) / 1000.0);
      lastTs = ts;

      if (playing) {
        const speed = parseFloat(selSpeed.value);
        // Full climb duration ~ 7.5 s at 1.0x speed
        const dp = (dt * speed) / 7.5;
        if (selLoop.value === "pingpong") {
          progress += dir * dp;
          if (progress >= 1.0) { progress = 1.0; dir = -1; }
          else if (progress <= 0.0) { progress = 0.0; dir = 1; }
        } else {
          progress += dp;
          if (progress > 1.0) progress -= 1.0;
        }
      }
      renderFrame();
      requestAnimationFrame(tick);
    }

    btnPlay.addEventListener("click", () => {
      playing = !playing;
      btnPlay.textContent = playing ? "暂停" : "播放";
    });
    btnReset.addEventListener("click", () => {
      progress = 0.0;
      dir = 1;
      renderFrame();
    });
    sliderX.addEventListener("input", () => {
      progress = parseInt(sliderX.value, 10) / 1000.0;
      renderFrame();
    });
    // Interactive 3D camera orbit + wheel zoom on left canvas
    let dragging = false;
    let lastPtrX = 0;
    let lastPtrY = 0;

    function normDeg(deg) {
      let d = ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
      return d;
    }

    canvas3d.addEventListener("mousedown", (e) => {
      if (e.button !== 0) return;
      dragging = true;
      lastPtrX = e.clientX;
      lastPtrY = e.clientY;
    });
    window.addEventListener("mousemove", (e) => {
      if (!dragging) return;
      const dx = e.clientX - lastPtrX;
      const dy = e.clientY - lastPtrY;
      lastPtrX = e.clientX;
      lastPtrY = e.clientY;
      camAzim = normDeg(camAzim - dx * 0.45);
      camElev = Math.max(2.0, Math.min(85.0, camElev + dy * 0.35));
      setCameraView(camElev, camAzim);
      renderFrame();
    });
    window.addEventListener("mouseup", () => {
      dragging = false;
    });

    canvas3d.addEventListener("touchstart", (e) => {
      if (e.touches.length !== 1) return;
      dragging = true;
      lastPtrX = e.touches[0].clientX;
      lastPtrY = e.touches[0].clientY;
    }, { passive: true });
    canvas3d.addEventListener("touchmove", (e) => {
      if (!dragging || e.touches.length !== 1) return;
      e.preventDefault();
      const dx = e.touches[0].clientX - lastPtrX;
      const dy = e.touches[0].clientY - lastPtrY;
      lastPtrX = e.touches[0].clientX;
      lastPtrY = e.touches[0].clientY;
      camAzim = normDeg(camAzim - dx * 0.45);
      camElev = Math.max(2.0, Math.min(85.0, camElev + dy * 0.35));
      setCameraView(camElev, camAzim);
      renderFrame();
    }, { passive: false });
    window.addEventListener("touchend", () => {
      dragging = false;
    });

    canvas3d.addEventListener("wheel", (e) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.08 : 0.92;
      camZoom = Math.max(0.65, Math.min(2.2, camZoom * factor));
      renderFrame();
    }, { passive: false });

    canvas3d.addEventListener("dblclick", () => {
      applyPresetView();
      renderFrame();
    });

    selView.addEventListener("change", () => {
      applyPresetView();
      renderFrame();
    });
    selColor.addEventListener("change", renderFrame);
    chkRef.addEventListener("change", renderFrame);
    window.addEventListener("resize", renderFrame);

    requestAnimationFrame(tick);
  </script>
</body>
</html>
"""


def main():
    pts = load_pcd_xyz(PCD_PATH)
    dem_2cm, x_2cm, y_2cm = build_2cm_floor_dem(pts)
    grid = build_watertight_5cm_grid(dem_2cm, x_2cm, y_2cm)

    payload = {
        "x_min": float(X_MIN),
        "x_max": float(X_MAX),
        "y_min": float(Y_MIN),
        "y_max": float(Y_MAX),
        "dx": float(GRID_RES),
        "dy": float(GRID_RES),
        "x0": float(grid["x_c"][0]),
        "y0": float(grid["y_c"][0]),
        "nx": int(grid["nx"]),
        "ny": int(grid["ny"]),
        "z_floor": round(float(grid["z_floor"]), 4),
        "h": [[round(float(v), 3) for v in row] for row in grid["h"]],
    }

    data_json = json.dumps(payload, separators=(",", ":"))
    html_out = HTML_TEMPLATE.replace("__STAIR_DATA_JSON__", data_json)

    with open(OUT_HTML, "w", encoding="utf-8") as f:
        f.write(html_out)

    print(f"Embedded grid: {payload['nx']}x{payload['ny']} ({GRID_RES*100:.0f} cm), z_floor={payload['z_floor']} m")
    print(f"HTML size: {len(html_out)} bytes")
    print(f"Saved: {OUT_HTML}")


if __name__ == "__main__":
    main()
