"""LiDAR perception with debug topics, Foxglove bridge and optional rosbag playback.

    ros2 launch lidar_perception foxglove_replay.launch.py bag:=/path/to/bag

Accepts every argument of production_ready.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('lidar_perception')
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'production_ready.launch.py')))

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        parameters=[{
            'port': 8765,
            'address': '0.0.0.0',
            'tls': False,
            'topic_whitelist': ['/perception/.*', '/lidar_points', '/tf', '/tf_static'],
            'send_buffer_limit': 100000000,
            'use_compression': False,
            'min_qos_depth': 1,
        }],
    )

    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag')],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('bag'), "' != ''"])),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value='', description='Path of the rosbag to play'),
        # Declared before the include, so these values win over the production defaults.
        DeclareLaunchArgument('debug', default_value='true'),
        DeclareLaunchArgument('log_clusters', default_value='true'),
        perception,
        foxglove,
        play,
    ])
