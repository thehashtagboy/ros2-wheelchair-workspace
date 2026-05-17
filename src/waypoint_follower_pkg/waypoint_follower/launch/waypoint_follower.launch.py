from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    pkg_share = get_package_share_directory('waypoint_follower')

    default_follower_config = os.path.join(
        pkg_share,
        'config',
        'waypoint_follower.yaml'
    )

    default_planner_config = os.path.join(
        pkg_share,
        'config',
        'lightweight_planner.yaml'
    )

    follower_config_arg = DeclareLaunchArgument(
        'follower_config',
        default_value=default_follower_config,
        description='Path to waypoint follower YAML config file'
    )

    planner_config_arg = DeclareLaunchArgument(
        'planner_config',
        default_value=default_planner_config,
        description='Path to lightweight planner YAML config file'
    )

    waypoint_follower_node = Node(
        package='waypoint_follower',
        executable='waypoint_follower_node',
        name='waypoint_follower_node',
        output='screen',
        parameters=[
            LaunchConfiguration('follower_config')
        ],
    )

    lightweight_planner_node = Node(
        package='waypoint_follower',
        executable='lightweight_planner_node',
        name='lightweight_planner_node',
        output='screen',
        parameters=[
            LaunchConfiguration('planner_config')
        ],
    )

    return LaunchDescription([
        follower_config_arg,
        planner_config_arg,
        waypoint_follower_node,
        lightweight_planner_node,
    ])
