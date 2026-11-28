#!/usr/bin/env bash
# ==============================================================================
#  Mid-70 楼梯间重建 (outdoor_1122_1949/all_clean_15mm.pcd) 2cm 高程图 + 17x11 子图回放
# ==============================================================================
set -e

unset PKG_CONFIG_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH AMENT_PREFIX_PATH \
      LD_LIBRARY_PATH PYTHONPATH DDSGEN AMENT_CURRENT_PREFIX

source /opt/ros/humble/setup.bash
source /home/wgk/elevation_ws/install/setup.bash

export DISPLAY="${DISPLAY:-:0}"

PCD_PATH="${1:-/home/wgk/maps/outdoor_1122_1949/all_clean_15mm.pcd}"

cleanup() {
    echo "正在停止所有节点..."
    kill $PID_PLAYER $PID_MAPPER $PID_RVIZ 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "======================================================================"
echo "  启动 Mid-70 楼梯间高程建图实时回放"
echo "  • 点云源: $PCD_PATH"
echo "  • 2cm 底图 + 50Hz 17x11 子图: stair_elevation_node"
echo "======================================================================"

python3 /home/wgk/elevation_ws/tools/pcd_stair_player.py "$PCD_PATH" &
PID_PLAYER=$!

ros2 launch stair_elevation_mapper stair_elevation.launch.py &
PID_MAPPER=$!

RVIZ_CFG="$(ros2 pkg prefix stair_elevation_mapper)/share/stair_elevation_mapper/rviz/stair_elevation.rviz"
rviz2 -d "$RVIZ_CFG" &
PID_RVIZ=$!

wait $PID_RVIZ
