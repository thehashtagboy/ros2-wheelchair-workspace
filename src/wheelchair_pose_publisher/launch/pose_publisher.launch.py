from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    target_frame = LaunchConfiguration('target_frame')
    source_frame = LaunchConfiguration('source_frame')
    publish_topic = LaunchConfiguration('publish_topic')
    publish_rate = LaunchConfiguration('publish_rate')

    return LaunchDescription([
        DeclareLaunchArgument(
            'target_frame',
            default_value='map',
            description='Target/global frame'
        ),

        DeclareLaunchArgument(
            'source_frame',
            default_value='base_link',
            description='Wheelchair base frame'
        ),

        DeclareLaunchArgument(
            'publish_topic',
            default_value='/wheelchair_pose',
            description='PoseStamped topic for app'
        ),

        DeclareLaunchArgument(
            'publish_rate',
            default_value='5.0',
            description='Pose publish rate in Hz'
        ),

        Node(
            package='wheelchair_pose_publisher',
            executable='pose_publisher_node',
            name='wheelchair_pose_publisher',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'target_frame': target_frame,
                'source_frame': source_frame,
                'publish_topic': publish_topic,
                'publish_rate': publish_rate,
            }]
        ),
    ])
