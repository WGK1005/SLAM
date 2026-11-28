import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('stair_elevation_mapper')
    default_cfg = os.path.join(pkg_share, 'config', 'quadruped_stairs_lidar_only.yaml')

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_cfg,
        description='Full path to parameter YAML file for stair_elevation_node'
    )

    node = Node(
        package='stair_elevation_mapper',
        executable='stair_elevation_node',
        name='stair_elevation_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
    )

    return LaunchDescription([
        config_arg,
        node,
    ])
