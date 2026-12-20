# my_nav（零 Nav2 自研规划与决策框架 — 里程碑 1）

## 目录与文件说明

- `include/my_nav/types.hpp`：公共基础数据结构（`Pose2D`、`Point2D`、`GridIndex`、`VelocityCmd`、`NavState`、`PlanResult`）。
- `include/my_nav/grid_map.hpp` / `src/grid_map.cpp`：2D/2.5D 栅格地图容器 + PGM 加载 + $O(W\cdot H)$ 精确 ESDF 距离场（预留 `traversability_` 供里程碑 2 注入高程图/滚动子图代价）。
- `include/my_nav/astar_planner.hpp` / `src/astar_planner.cpp`：势场引导 8 邻域 A* + Bresenham 视线（LOS）路径抽稀。
- `include/my_nav/pure_pursuit.hpp` / `src/pure_pursuit.cpp`：支持差速与全向底盘的 Pure Pursuit 路径跟踪器。
- `include/my_nav/nav_engine.hpp` / `src/nav_engine.cpp`：纯 C++ 导航核心引擎与最小状态机（`IDLE -> RUNNING -> REACHED / FAILED`）。
- `src/nav_node.cpp`：轻量 ROS 2 节点壳，订阅里程计与目标点，驱动 `NavEngine` 发布 `/cmd_vel`。
- `test/test_milestone1.cpp`：离线闭环仿真与核心算法单测。

## 编译与测试

### 1. 纯 C++ 离线编译与单测（不依赖 ROS 2）
```bash
cmake -S /home/wgk/my_nav_ws/src/my_nav -B /home/wgk/my_nav_ws/build_standalone -DCMAKE_BUILD_TYPE=Release
cmake --build /home/wgk/my_nav_ws/build_standalone -j
ctest --test-dir /home/wgk/my_nav_ws/build_standalone --output-on-failure -V
```

### 2. ROS 2 Humble 编译与运行
```bash
source /opt/ros/humble/setup.bash
cd /home/wgk/my_nav_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run my_nav my_nav_node --ros-args --params-file src/my_nav/config/my_nav.yaml
```
