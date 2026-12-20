cmake_minimum_required(VERSION 3.14)
project(my_nav)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

# 1. 纯 C++ 导航核心库（零 ROS 2 依赖，可独立编译与单元测试）
add_library(my_nav_core STATIC
  src/grid_map.cpp
  src/elevation_costmap.cpp
  src/astar_planner.cpp
  src/bspline_optimizer.cpp
  src/pure_pursuit.cpp
  src/mppi_controller.cpp
  src/ground_segmentor.cpp
  src/recovery_manager.cpp
  src/nav_engine.cpp
  src/stages/flat_and_slalom_mode.cpp
  src/stages/stair_and_slope_mode.cpp
  src/stages/rough_terrain_mode.cpp
  src/stages/narrow_beam_mode.cpp
  src/stages/special_action_mode.cpp
  src/stages/stage_manager.cpp
)
target_include_directories(my_nav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(my_nav_core Eigen3::Eigen)
target_compile_options(my_nav_core PRIVATE -Wall -Wextra)

# 2. 离线单元测试（C++ 标准库即可运行）
enable_testing()
add_executable(test_milestone1 test/test_milestone1.cpp)
target_link_libraries(test_milestone1 PRIVATE my_nav_core)
add_test(NAME test_milestone1 COMMAND test_milestone1)

add_executable(test_elevation_nav test/test_elevation_nav.cpp)
target_link_libraries(test_elevation_nav PRIVATE my_nav_core)
add_test(NAME test_elevation_nav COMMAND test_elevation_nav)

add_executable(test_stage_modes test/test_stage_modes.cpp)
target_link_libraries(test_stage_modes PRIVATE my_nav_core)
add_test(NAME test_stage_modes COMMAND test_stage_modes)

add_executable(test_recovery test/test_recovery.cpp)
target_link_libraries(test_recovery PRIVATE my_nav_core)
add_test(NAME test_recovery COMMAND test_recovery)

# 3. 轻量 ROS 2 节点壳（检测到 ament_cmake 时自动编译，零 Nav2 依赖）
find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)

  find_package(grid_map_core QUIET)
  find_package(grid_map_ros QUIET)
  find_package(grid_map_msgs QUIET)

  add_executable(my_nav_node src/nav_node.cpp)
  set(MY_NAV_ROS_DEPS
    rclcpp
    std_msgs
    nav_msgs
    geometry_msgs
    sensor_msgs
    visualization_msgs
  )
  if(grid_map_core_FOUND AND grid_map_ros_FOUND AND grid_map_msgs_FOUND)
    # grid_map_core 的 CMake extras 会全局追加 Eigen 插件 -include 标志，为 my_nav_core 补上其依赖路径
    ament_target_dependencies(my_nav_core grid_map_core)
    target_compile_definitions(my_nav_node PRIVATE MY_NAV_HAS_GRID_MAP=1)
    list(APPEND MY_NAV_ROS_DEPS grid_map_core grid_map_ros grid_map_msgs)
    message(STATUS "my_nav_node: grid_map_ros found -> enabling /stair_elevation/grid_map subscription")
  else()
    message(STATUS "my_nav_node: grid_map_ros not found -> building without GridMap subscription")
  endif()

  ament_target_dependencies(my_nav_node ${MY_NAV_ROS_DEPS})
  target_link_libraries(my_nav_node my_nav_core)
  target_compile_options(my_nav_node PRIVATE -Wall -Wextra)

  install(TARGETS my_nav_core test_milestone1 test_elevation_nav test_stage_modes test_recovery
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(TARGETS my_nav_node
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/
    DESTINATION include
  )
  install(DIRECTORY config launch
    DESTINATION share/${PROJECT_NAME}
  )
  ament_package()
endif()
