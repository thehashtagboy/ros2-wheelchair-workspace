from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    waypoint_bringup_dir = get_package_share_directory('waypoint_bringup')

    default_slam_params = str(
        Path.home() / 'ros2_ws' / 'config' / 'slam_toolbox_mapping.yaml'
    )

    slam_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=default_slam_params,
        description='SLAM Toolbox mapping params file'
    )

    map_saver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(waypoint_bringup_dir) / 'launch' / 'map_saver.launch.py')
        )
    )

    slam_toolbox_mapping_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            LaunchConfiguration('slam_params_file'),
            {
                'mode': 'mapping',
                'use_sim_time': False
            }
        ]
    )

    return LaunchDescription([
        slam_params_arg,
        map_saver_launch,
        slam_toolbox_mapping_node
    ])
