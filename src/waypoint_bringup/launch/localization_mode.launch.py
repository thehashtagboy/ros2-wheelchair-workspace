from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node


def generate_launch_description():
    default_slam_params = str(
        Path.home() / 'ros2_ws' / 'config' / 'slam_localization.yaml'
    )

    default_map_file = str(
        Path.home() / 'wheelchair_maps' / 'current_map'
    )

    slam_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=default_slam_params,
        description='SLAM Toolbox localization params file'
    )

    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value=default_map_file,
        description=(
            'Map base path without extension. '
            'Example: /home/user/wheelchair_maps/lobby'
        )
    )

    # Kept for compatibility with the current mode manager command.
    # This launch file no longer uses map_yaml because map_server is removed.
    # SLAM Toolbox localization uses map_file_name and loads:
    #   <map_file>.posegraph
    #   <map_file>.data
    map_yaml_arg = DeclareLaunchArgument(
        'map_yaml',
        default_value=PythonExpression([
            '"', LaunchConfiguration('map_file'), '.yaml"'
        ]),
        description='Unused compatibility argument. Localization uses map_file instead.'
    )

    slam_toolbox_localization_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            LaunchConfiguration('slam_params_file'),
            {
                'mode': 'localization',
                'map_file_name': LaunchConfiguration('map_file'),
                'use_sim_time': False
            }
        ]
    )

    return LaunchDescription([
        slam_params_arg,
        map_file_arg,
        map_yaml_arg,
        slam_toolbox_localization_node
    ])
