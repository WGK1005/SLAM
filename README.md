# my_nav — 零 Nav2 自研地形感知规划与多关卡导航框架

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![Dependencies](https://img.shields.io/badge/Core-Pure%20C%2B%2B%20%2B%20Eigen3-green)](#)
[![Tests](https://img.shields.io/badge/CTest-4%2F4%20Passed-brightgreen)](#)

> 隶属仓库 [`WGK1005/SLAM`](https://github.com/WGK1005/SLAM) 的 **`my_nav`** 分支（3D 感知建图主线请见 [`main`](https://github.com/WGK1005/SLAM/tree/main) 分支，2 cm 局部高程建图请见 [`elevation`](https://github.com/WGK1005/SLAM/tree/elevation) 分支）。

面向四足与移动机器人的**零 Nav2 依赖纯 C++17 导航框架**。算法核心层完全脱离 ROS 2 与 Nav2（仅依赖 `Eigen3`），支持独立秒级编译与离线闭环回归测试；同时提供轻量 ROS 2 节点壳对接 `/stair_elevation/grid_map`（2.5D 高程图）、实时 3D 点云与里程计，覆盖从**高程可通行性分析（双尺度台阶不误杀）→ 精确有符号 ESDF → 势场 A\* → L-BFGS B-Spline 平滑 → MPPI / Pure Pursuit 跟踪 → 四级脱困状态机 → ROBOCON 2027 11 种关卡模式切换**的完整规划闭环。

---

## 📸 2.5D 高程图 → 可通行代价地图实测效果

![Stair Elevation to Costmap](tools/stair_elevation_to_costmap.png)

---

## 🏗️ 系统架构与数据流

```mermaid
flowchart LR
    Elev["2.5D 高程图 (/stair_elevation/grid_map)<br/>+ 实时 3D 点云 (ground_segmentor)"] --> Cost["ElevationCostmap<br/>双尺度窗口 + 台阶双聚类不误杀"]
    Cost --> ESDF["GridMap + O(W·H) 精确有符号 ESDF<br/>距离与梯度场"]
    ESDF --> Astar["A* 全局搜索 + Bresenham LOS 抽稀"]
    Astar --> BSpline["L-BFGS B-Spline 轨迹平滑优化"]
    BSpline --> Ctrl["MPPI / Pure Pursuit 局部跟踪<br/>(支持差速与全向底盘)"]
    Stages["StageManager (11 种地形/关卡配置)"] --> Cost
    Stages --> Ctrl
    Recov["RecoveryManager 四级脱困<br/>CLEAR → ESDF_ESCAPE → BACKTRACK → SPIN_RESCAN"] --> Ctrl
    Ctrl --> Cmd["/cmd_vel (速度与动力学限幅)"]
```

---

## ✨ 核心模块说明

| 模块 | 核心源码文件 | 功能与设计特点 |
| :--- | :--- | :--- |
| **高程可通行分析** | [`elevation_costmap.hpp`](src/my_nav/include/my_nav/elevation_costmap.hpp) / [`.cpp`](src/my_nav/src/elevation_costmap.cpp) | 去正毛刺 + 对侧支撑保边补洞；最小二乘局部平面拟合求坡度/粗糙度；**双尺度几何窗口（`0.08 m` 阶跃 + `0.28 m` 宏观坡度）+ 双聚类判据**防止把可爬楼梯误判为致命墙壁。 |
| **栅格与有符号 ESDF** | [`grid_map.hpp`](src/my_nav/include/my_nav/grid_map.hpp) / [`.cpp`](src/my_nav/src/grid_map.cpp) | 支持 2D/2.5D 地图融合与先验/局部覆盖，提供 $O(W\cdot H)$ 精确有符号 ESDF 距离与梯度查询。 |
| **点云地面分割** | [`ground_segmentor.hpp`](src/my_nav/include/my_nav/ground_segmentor.hpp) / [`.cpp`](src/my_nav/src/ground_segmentor.cpp) | 在线分离实时 3D 点云的地面与非地面障碍，注入局部动态代价层。 |
| **搜索与轨迹优化** | [`astar_planner.cpp`](src/my_nav/src/astar_planner.cpp) / [`bspline_optimizer.cpp`](src/my_nav/src/bspline_optimizer.cpp) | 势场引导 8 邻域 A\* + Bresenham 视线抽稀；基于有符号 ESDF 梯度的 L-BFGS B-Spline 平滑优化。 |
| **局部跟踪与控制** | [`mppi_controller.cpp`](src/my_nav/src/mppi_controller.cpp) / [`pure_pursuit.cpp`](src/my_nav/src/pure_pursuit.cpp) | 支持差速与全向底盘的 MPPI 采样控制与 Pure Pursuit 纯跟踪，支持楼梯/复杂地形自适应限速。 |
| **多关卡与多级脱困** | [`src/stages/`](src/my_nav/src/stages) / [`recovery_manager.cpp`](src/my_nav/src/recovery_manager.cpp) | 内置 11 种地形与竞赛关卡模式（平地/绕桩/楼梯斜坡/轮胎阵/砖木坑/梅花桩/独木桥/限高架/高墙/沟壑等）自动切换；内置四级脱困恢复状态机（含 ESDF 梯度撤离与独木桥防跌落回退）。 |
| **ROS 2 轻量节点壳** | [`nav_node.cpp`](src/my_nav/src/nav_node.cpp) / [`my_nav.launch.py`](src/my_nav/launch/my_nav.launch.py) | 自动检测 `grid_map_ros` 启用 `/stair_elevation/grid_map` 订阅，零 Nav2 依赖直接输出 `/cmd_vel`。 |

---

## 📂 目录结构

```text
my_nav_ws/
├── README.md                                  # 项目总览（本文件）
├── src/my_nav/
│   ├── CMakeLists.txt / package.xml           # 支持纯 C++ 独立构建 & ROS 2 colcon 双模式
│   ├── config/                                # my_nav.yaml & rc2027_go2.yaml 参数配置
│   ├── launch/my_nav.launch.py                # ROS 2 启动文件
│   ├── include/my_nav/ & src/                 # 核心库 (my_nav_core) 与 ROS 2 节点 (my_nav_node)
│   └── test/                                  # 4 套完整离线回归与闭环单测
└── tools/
    ├── elevation_to_costmap_demo.py           # 高程图转代价地图离线诊断与可视化
    ├── mock_go2_odom.py                       # 仿真联调里程计模拟节点
    ├── my_nav_pipeline_playground.html        # 全链路交互式原理演示页
    └── stair_elevation_to_costmap.png         # 楼梯高程→代价地图实测结果图
```

---

## 🚀 快速开始

### 1. 纯 C++ 独立编译与离线回归测试（零 ROS 2 依赖）
```bash
cmake -S src/my_nav -B build_standalone -DCMAKE_BUILD_TYPE=Release
cmake --build build_standalone -j
ctest --test-dir build_standalone --output-on-failure -V
```
4 套单测覆盖：`test_milestone1`（ESDF / A\* / B-Spline / MPPI / GroundSegmentor）、`test_elevation_nav`（含噪含洞楼梯不误杀与动态重规划）、`test_stage_modes`（11 种关卡自动切换与独木桥/绕桩约束）、`test_recovery`（ESDF 脱困与独木桥回退）。

### 2. ROS 2 Humble 编译与实机运行
```bash
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch my_nav my_nav.launch.py
```
