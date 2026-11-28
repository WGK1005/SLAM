#!/usr/bin/env bash
# ==============================================================================
#  stairs_test_03 精细高程建图 + 17x11 运控滚动子图一键回放脚本
# ==============================================================================
set -e

unset PKG_CONFIG_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH AMENT_PREFIX_PATH \
      LD_LIBRARY_PATH PYTHONPATH DDSGEN AMENT_CURRENT_PREFIX

source /opt/ros/humble/setup.bash
source /home/wgk/fast_lio_ws/install/setup.bash
source /home/wgk/elevation_ws/install/setup.bash

export DISPLAY="${DISPLAY:-:0}"

echo "======================================================================"
echo "  启动 2cm 精细高程建图 + 50Hz 17x11 运控子图 (stairs_test_03)"
echo "  • FAST-LIO2:            /Odometry + /cloud_registered"
echo "  • stair_elevation_node: 2cm Ring-Buffer + /locomotion/height_scan"
echo "  • RViz2:                叠加显示 2cm 底图与 17x11 采样点阵"
echo "======================================================================"

cleanup() {
    echo "正在停止所有后台节点..."
    kill $PID_NORM $PID_FASTLIO $PID_MAPPER $PID_RVIZ 2>/dev/null || true
    pkill -f "ros2 bag play" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

python3 /home/wgk/fast_lio_ws/tools/timestamp_normalizer.py &
PID_NORM=$!

ros2 launch fast_lio mapping.launch.py config_file:=velodyne.yaml rviz:=false &
PID_FASTLIO=$!

ros2 launch stair_elevation_mapper stair_elevation.launch.py &
PID_MAPPER=$!

RVIZ_CFG="$(ros2 pkg prefix stair_elevation_mapper)/share/stair_elevation_mapper/rviz/stair_elevation.rviz"
rviz2 -d "$RVIZ_CFG" &
PID_RVIZ=$!

sleep 4

echo "▶️  开始回放数据包 /home/wgk/bags/stairs_test_03 ..."
ros2 bag play /home/wgk/bags/stairs_test_03 --rate 1.0

echo "✅ 回放结束！RViz 窗口保持打开供查看，按 Ctrl+C 退出。"
wait $PID_RVIZ
