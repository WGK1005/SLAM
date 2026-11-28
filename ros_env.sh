#!/usr/bin/env bash
# elevation_ws 环境加载脚本：隔离环境加载 ROS 2 Humble 与 elevation_mapping
# 清理 Windows /mnt/d 挂载路径对 ROS2/AMENT 搜索的严重阻塞（实测可造成 60s+ 假死卡顿）
unset PKG_CONFIG_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH AMENT_PREFIX_PATH \
      LD_LIBRARY_PATH PYTHONPATH DDSGEN AMENT_CURRENT_PREFIX

source /opt/ros/humble/setup.bash
source /home/wgk/fast_lio_ws/install/setup.bash
source /home/wgk/elevation_ws/install/setup.bash

echo "[elevation_ws] ROS 2 Humble 与高程建图工作区环境已加载（已隔离 /mnt/d 污染）"
echo "[elevation_ws] elevation_mapping 路径: $(ros2 pkg prefix elevation_mapping 2>/dev/null || echo '未找到')"
