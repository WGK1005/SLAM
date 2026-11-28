import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('stair_elevation_mapper')
    default_cfg = os.path.join(pkg_share, 'config', 'rc_go2_2027.yaml')

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_cfg,
        description='Full path to RC 2027 parameter YAML file'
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
