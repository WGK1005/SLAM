# 2 cm Edge-Preserving & Overhang-Aware 2.5D Elevation Mapping (`stair_elevation_mapper`)

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![Platform](https://img.shields.io/badge/Platform-Onboard%20CPU%20(No%20GPU%20Required)-orange)](#)
[![Resolution](https://img.shields.io/badge/Grid-2cm%20O(1)%20Ring%20Buffer-green)](#)

> 隶属仓库 [`WGK1005/SLAM`](https://github.com/WGK1005/SLAM) 的 **`elevation`** 分支（3D 激光惯导建图与重定位主线请见 [`main`](https://github.com/WGK1005/SLAM/tree/main) 分支）。

面向足式机器人楼梯攀爬与复杂越障（如 ROBOCON 2027 29 cm 限高横杆、台阶、砖木坑与梅花桩）的**机载 CPU 实时 2.5D 高程建图系统**。融合 **Livox Mid-360** 激光点云与 **Intel RealSense D455 / Berxel 100Q** 纯深度流，在无独立 GPU 条件下以 **`2 cm` 精细分辨率**实现低延迟滚动建图、无色彩两级抗飞点、低矮悬空净空建模、严格 `NaN` 空洞语义导出及 **50 Hz 187 点 RL 步态高度采样**。

---

## 🏗️ 系统数据流

```mermaid
flowchart LR
    Lidar["Livox Mid-360 点云<br/>(FAST-LIO2 里程计对齐)"] --> Node["stair_elevation_node"]
    Depth["D455 / 100Q 纯深度流<br/>depth_projector (无色彩飞点腐蚀)"] --> Node
    Pose["PoseRingBuffer<br/>时间戳插值位姿对齐"] --> Node
    Node --> Grid["RollingElevationGrid (2cm O(1) 环形缓冲)<br/>自身滤除 + 主备双状态抗飞点 + 2D DDA 射线清理 + 双层悬空净空"]
    Grid --> PlanOut["/stair_elevation/grid_map (5~10 Hz)<br/>严格 NaN + valid_mask=0 空洞语义 → 规划器"]
    Grid --> RLOut["HeightScanSampler (50 Hz, shared_mutex)<br/>17×11 = 187 点零 NaN 高度矩阵 → 足式 RL 运控"]
```

---

## ✨ 核心技术亮点

- **`O(1)` 二维环形缓冲与稳态零堆分配**：`4 m × 4 m @ 2 cm`（`200 × 200` 格）随机器人无拷贝滚动，预分配复用 scratch 缓冲，Ryzen 7 5800H 机载 CPU 实测单帧激光融合均值 **`2.01 ms`**、深度融合 **`2.37 ms`**，187 点采样 **`0.017 ms`**。
- **异构双源近场补盲**：Mid-360 负责中远场高精度几何骨架，D455 / 100Q 关闭 RGB 仅开纯深度流填补机身脚下盲区，显著提升楼梯近场覆盖率并降低 USB/CPU 负载。
- **无色彩两级抗飞点与保边补洞**：前端距离自适应四邻域深度跳变腐蚀 + 栅格端主—备双状态（`z` / `cand_z`）多帧确认，抑制台阶直角边沿飞点；后处理结合立面跨度阈值保护执行保边中值补洞。
- **低矮悬空净空双层表征**：在定长 `Cell` 内同时维护底层地面高程 `z` 与顶层悬空高程 `overhang_z`，精准区分 `29 cm` 可匍匐限高横杆与实心墙体。
- **严格空洞契约与下游双出口**：面向规划的 `GridMap` 与 `.npz`/`.bin` 导出包严格保持未观测区域为 `NaN` + `valid_mask=0`（严禁填 `0 m` 误导踩空）；同时提供 50 Hz 187 点步态高度采样接口。

---

## 📂 目录结构

```text
elevation_ws/
├── README.md                                  # 项目总览（本文件）
├── ros_env.sh                                 # 环境隔离加载脚本
├── replay_stairs_03_fine.sh                   # 楼梯精细高程图离线回放脚本
├── replay_mid70_stairs_1122.sh                # Mid-70 楼梯数据回放脚本
├── src/
│   ├── stair_elevation_msgs/                  # 自定义高度扫描与状态消息
│   └── stair_elevation_mapper/
│       ├── config/                            # Mid-360 + D455 / 100Q / 纯激光 / RC2027 配置文件
│       ├── include/stair_elevation_mapper/    # RollingElevationGrid, DepthProjector, HeightScanSampler 等
│       ├── src/                               # C++17 核心算法、ROS 2 节点与离线演示
│       ├── test/                              # test_stair_elevation_core 核心单测
│       └── tools/                             # GridMap 渲染辅助脚本
└── tools/
    ├── export_stair_elevation_2cm_map.py      # 导出 2cm .npz / 裸 .bin 与三联诊断图
    ├── publish_stair_elevation_gridmap.py     # 发布离线 2cm 高程图至 ROS 2
    ├── render_stair_3d_mesh.py                # 3D 地形网格渲染
    └── build_height_scan_demo_html.py         # 187 点高度采样交互式 HTML 可视化
```

---

## 🚀 快速开始

```bash
# 1) 加载纯净 ROS 2 Humble 环境并编译
source ~/elevation_ws/ros_env.sh
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-select stair_elevation_msgs stair_elevation_mapper
source install/setup.bash

# 2) 运行核心算法单元测试
colcon test --packages-select stair_elevation_mapper --event-handlers console_direct+

# 3) 离线回放楼梯数据并导出 2cm 高程包
bash ~/elevation_ws/replay_stairs_03_fine.sh
python3 ~/elevation_ws/tools/export_stair_elevation_2cm_map.py
```

> 配套实机 Mid-360 + RealSense D455 一键启动与 360° 解锁脚本请见 [`mid360_d455`](https://github.com/WGK1005/SLAM/tree/mid360_d455) 分支；下游 2.5D 高程代价地图与规划器请见 [`my_nav`](https://github.com/WGK1005/SLAM/tree/my_nav) 分支。
