cmake_minimum_required(VERSION 3.8)
project(stair_elevation_mapper)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(stair_elevation_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME}_core STATIC
  src/pose_ring_buffer.cpp
  src/rolling_elevation_grid.cpp
  src/depth_projector.cpp
  src/height_scan_sampler.cpp
  src/slalom_pole_matcher.cpp
)

target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}_core
  Eigen3::Eigen
  Threads::Threads
)

ament_target_dependencies(${PROJECT_NAME}_core
  grid_map_core
)

add_executable(stair_elevation_node
  src/stair_elevation_node.cpp
)

add_executable(pcd_stair_elevation_demo
  src/pcd_stair_elevation_demo.cpp
)

target_link_libraries(pcd_stair_elevation_demo
  ${PROJECT_NAME}_core
)

ament_target_dependencies(pcd_stair_elevation_demo
  grid_map_core
)

add_executable(rc_arena_elevation_demo
  src/rc_arena_elevation_demo.cpp
)

target_link_libraries(rc_arena_elevation_demo
  ${PROJECT_NAME}_core
)

ament_target_dependencies(rc_arena_elevation_demo
  grid_map_core
)

target_link_libraries(stair_elevation_node
  ${PROJECT_NAME}_core
)

ament_target_dependencies(stair_elevation_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  grid_map_core
  grid_map_ros
  grid_map_msgs
  stair_elevation_msgs
)

install(TARGETS
  ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
)

install(TARGETS
  stair_elevation_node
  pcd_stair_elevation_demo
  rc_arena_elevation_demo
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_stair_elevation_core
    test/test_stair_elevation_core.cpp
  )
  target_link_libraries(test_stair_elevation_core
    ${PROJECT_NAME}_core
  )
  ament_target_dependencies(test_stair_elevation_core
    grid_map_core
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_package()
